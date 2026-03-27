// ============================================================
//  LimelightSubsystem.java
//  2026 FRC — Limelight 3G + YALL + YAGSL integration
//
//  Libraries:
//    YALL  — Yet Another Limelight Library  (vision)
//    YAGSL — Yet Another Generic Swerve Lib  (drivetrain)
//
//  Hardware:
//    Limelight 3G  |  REV SparkMax + NEO  |  CTRE Pigeon 2
//
//  Key YAGSL facts:
//    - YAGSL owns and manages SwerveDrivePoseEstimator internally.
//      You never instantiate or hold your own estimator reference.
//    - Inject vision via swerveDrive.addVisionMeasurement(pose, ts, stdDevs)
//      with std-devs passed inline — no separate setVisionMeasurementStdDevs call.
//    - swerveDrive.getPose()            → estimated robot pose
//    - swerveDrive.getOdometryHeading() → heading (trust this over getYaw())
//    - swerveDrive.getRobotVelocity()   → ChassisSpeeds including omega
//    - swerveDrive.driveFieldOriented() → built-in field-relative drive
//    - stopOdometryThread() should be called once when using vision to avoid
//      threading conflicts between YAGSL's odometry thread and vision updates.
// ============================================================

package frc.robot.subsystems;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.filter.LinearFilter;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import static edu.wpi.first.units.Units.DegreesPerSecond;

import swervelib.SwerveDrive;

import limelight.Limelight;
import limelight.networktables.LimelightPoseEstimator;
import limelight.networktables.LimelightPoseEstimator.EstimationMode;
import limelight.networktables.LimelightSettings.LEDMode;
import limelight.networktables.Orientation3d;
import limelight.networktables.PoseEstimate;

import java.util.List;
import java.util.Optional;

/**
 * LimelightSubsystem
 *
 * <p>Integrates YALL (Limelight vision) with YAGSL (swerve drive) for:
 * <ul>
 *   <li>MegaTag2 field localization fused into YAGSL's internal pose estimator</li>
 *   <li>MegaTag1 fallback with ambiguity + distance filtering</li>
 *   <li>Alliance-aware hub-center aiming using exact 2026 field coordinates</li>
 * </ul>
 *
 * <p><b>YAGSL integration notes:</b>
 * <ul>
 *   <li>YAGSL owns {@code SwerveDrivePoseEstimator} — you never create your own</li>
 *   <li>Call {@code swerveDrive.stopOdometryThread()} once during construction when
 *       using vision, so odometry and vision updates don't race on separate threads</li>
 *   <li>Vision is injected via
 *       {@code swerveDrive.addVisionMeasurement(pose, timestamp, stdDevMatrix)}</li>
 *   <li>Robot heading comes from {@code swerveDrive.getOdometryHeading()} —
 *       YAGSL docs say to trust this over {@code getYaw()}</li>
 *   <li>Angular velocity comes from {@code swerveDrive.getRobotVelocity().omegaRadiansPerSecond}</li>
 * </ul>
 *
 * <p><b>Usage in RobotContainer / SwerveSubsystem:</b>
 * <pre>{@code
 *   // In SwerveSubsystem constructor, expose the SwerveDrive object:
 *   public SwerveDrive getSwerveDrive() { return swerveDrive; }
 *
 *   // In RobotContainer:
 *   LimelightSubsystem m_limelight = new LimelightSubsystem(
 *       "limelight", m_swerve.getSwerveDrive()
 *   );
 *
 *   new JoystickButton(controller, Button.kRightBumper.value)
 *       .whileTrue(new AimAtHubCommand(
 *           m_swerve.getSwerveDrive(), m_limelight,
 *           () -> -controller.getLeftY() * DriveConstants.MAX_SPEED,
 *           () -> -controller.getLeftX() * DriveConstants.MAX_SPEED
 *       ));
 * }</pre>
 */
public class LimelightSubsystem extends SubsystemBase {

    // ----------------------------------------------------------------
    //  *** TUNE THESE FOR YOUR ROBOT ***
    // ----------------------------------------------------------------

    // Hub centers — 2026 official field dimension drawings (WPILib blue-origin, meters)
    // Blue hub X = 181.56 in × 0.0254 = 4.612 m  |  Y = 158.32 in × 0.0254 = 4.021 m
    // Red  hub X = (651.22 − 181.56) in × 0.0254 = 11.929 m  |  same Y
    private static final Translation2d BLUE_HUB_CENTER = new Translation2d(4.612, 4.021);
    private static final Translation2d RED_HUB_CENTER  = new Translation2d(11.929, 4.021);

    // AprilTag IDs on each alliance's hub — used to filter the Limelight
    private static final List<Integer> BLUE_HUB_TAG_IDS = List.of(18, 21, 24, 25, 26, 27);
    private static final List<Integer> RED_HUB_TAG_IDS  = List.of(2, 5, 8, 9, 10, 11);

    // Aiming PID — trapezoid-profiled, continuous-input
    private static final double AIM_kP               = 4.5;
    private static final double AIM_kI               = 0.0;
    private static final double AIM_kD               = 0.3;
    private static final double AIM_MAX_VEL_RAD_S    = Math.toRadians(360);
    private static final double AIM_MAX_ACCEL_RAD_S2 = Math.toRadians(540);
    private static final double AIM_TOLERANCE_RAD    = Math.toRadians(1.5);

    // Vision rejection thresholds
    private static final double MAX_AMBIGUITY_MT1     = 0.70;
    private static final double MAX_SINGLE_TAG_DIST_M = 3.5;
    private static final double MAX_GYRO_RATE_DEG_S   = 720.0;

    // Std-dev matrices passed inline to swerveDrive.addVisionMeasurement().
    // Rotation std-dev is huge — we trust YAGSL's IMU heading, not vision rotation.
    private static final double MT1_XY_STDDEV = 0.5;
    private static final double MT2_XY_STDDEV = 0.4;
    private static final double ROT_STDDEV    = 9_999_999.0;

    // ----------------------------------------------------------------
    //  Core references
    // ----------------------------------------------------------------

    /** YAGSL swerve drive — owns the pose estimator, IMU, and field-oriented drive. */
    private final SwerveDrive m_swerveDrive;

    /** YALL camera object (object-based API). */
    private final Limelight m_limelight;

    /** MegaTag2 — ambiguity-free, preferred. Requires orientation seed each loop. */
    private final LimelightPoseEstimator m_mt2Estimator;

    /** MegaTag1 — fallback when MT2 has no tags. */
    private final LimelightPoseEstimator m_mt1Estimator;

    // ----------------------------------------------------------------
    //  Aiming controller
    // ----------------------------------------------------------------

    private final ProfiledPIDController m_aimController;
    private final LinearFilter m_omegaFilter = LinearFilter.movingAverage(3);

    // ----------------------------------------------------------------
    //  State
    // ----------------------------------------------------------------

    private Translation2d m_hubCenter        = BLUE_HUB_CENTER;
    private boolean       m_allianceResolved = false;
    private boolean       m_hasValidPose     = false;
    private double        m_lastTxDeg        = 0.0;
    private double        m_distToHubM       = 0.0;
    private int           m_visibleHubTags   = 0;

    // ----------------------------------------------------------------
    //  Constructor
    // ----------------------------------------------------------------

    /**
     * @param limelightName NT table name matching the Limelight web UI (e.g. "limelight")
     * @param swerveDrive   The YAGSL SwerveDrive object from your SwerveSubsystem.
     *                      Expose it with a {@code getSwerveDrive()} getter.
     */
    public LimelightSubsystem(String limelightName, SwerveDrive swerveDrive) {
        m_swerveDrive = swerveDrive;

        // YAGSL runs odometry on a background thread by default.
        // Stop it so vision and odometry updates don't race each other.
        // YAGSL will still update odometry inside its drive() calls.
        m_swerveDrive.stopOdometryThread();

        // YALL: object-based camera instantiation
        m_limelight = new Limelight(limelightName);
        Limelight.isAvailable(limelightName); // logs a WPILib alert if not found on NT

        // One estimator per mode — both share the same Limelight NT table
        m_mt2Estimator = m_limelight.createPoseEstimator(EstimationMode.MEGATAG2);
        m_mt1Estimator = m_limelight.createPoseEstimator(EstimationMode.MEGATAG1);

        // Aiming PID — continuous input wraps correctly through ±π
        m_aimController = new ProfiledPIDController(
            AIM_kP, AIM_kI, AIM_kD,
            new TrapezoidProfile.Constraints(AIM_MAX_VEL_RAD_S, AIM_MAX_ACCEL_RAD_S2)
        );
        m_aimController.enableContinuousInput(-Math.PI, Math.PI);
        m_aimController.setTolerance(AIM_TOLERANCE_RAD);

        m_limelight.getSettings().withLimelightLEDMode(LEDMode.PIPELINE);
    }

    // ----------------------------------------------------------------
    //  Subsystem periodic
    // ----------------------------------------------------------------

    @Override
    public void periodic() {
        // 0. Resolve alliance once DS confirms it
        if (!m_allianceResolved) {
            resolveAlliance();
        }

        // 1. Seed MegaTag2 with current heading + angular velocity from YAGSL.
        //    getOdometryHeading() is YAGSL's preferred heading source.
        //    getRobotVelocity().omegaRadiansPerSecond gives angular velocity.
        double yawDeg       = m_swerveDrive.getOdometryHeading().getDegrees();
        double omegaRadS    = m_swerveDrive.getRobotVelocity().omegaRadiansPerSecond;
        double gyroRateDegS = Units.radiansToDegrees(omegaRadS);

        m_limelight.getSettings().withRobotOrientation(
            new Orientation3d(
                new Rotation3d(0, 0, Units.degreesToRadians(yawDeg)),
                DegreesPerSecond.of(gyroRateDegS),
                DegreesPerSecond.of(0),
                DegreesPerSecond.of(0)
            )
        );

        // 2. Attempt MegaTag2 (preferred)
        boolean updatedFromVision = tryMegaTag2Update(gyroRateDegS);

        // 3. Fall back to MegaTag1 if MT2 had no tags
        if (!updatedFromVision) {
            tryMegaTag1Update();
        }

        // 4. Update hub aiming diagnostics
        updateHubAimingState();

        // 5. Telemetry
        publishTelemetry();
    }

    // ----------------------------------------------------------------
    //  Vision update helpers
    // ----------------------------------------------------------------

    /**
     * Injects a MegaTag2 measurement into YAGSL's internal pose estimator.
     *
     * <p>Uses YALL's {@code getAlliancePoseEstimate()} which automatically reads
     * from the correct {@code botpose_orb_wpiblue} / {@code botpose_orb_wpired}
     * NT key based on DS alliance — no manual key selection needed.
     *
     * <p>YAGSL's {@code addVisionMeasurement} accepts std-devs inline as the
     * third argument — no separate {@code setVisionMeasurementStdDevs} call needed.
     */
    private boolean tryMegaTag2Update(double gyroRateDegS) {
        if (Math.abs(gyroRateDegS) > MAX_GYRO_RATE_DEG_S) {
            return false;
        }

        Optional<PoseEstimate> estimate = m_mt2Estimator.getAlliancePoseEstimate();

        if (estimate.isEmpty() || !estimate.get().hasData || estimate.get().tagCount == 0) {
            m_hasValidPose = false;
            return false;
        }

        PoseEstimate mt2 = estimate.get();

        // Tighten std-devs when we have multiple tag geometric constraints
        double xyStdDev = (mt2.tagCount >= 2) ? MT2_XY_STDDEV * 0.6 : MT2_XY_STDDEV;

        // YAGSL: inject directly into SwerveDrive — it owns the pose estimator
        // YALL: PoseEstimate.pose is Pose3d — convert to Pose2d for YAGSL
        m_swerveDrive.addVisionMeasurement(
            mt2.pose.toPose2d(),
            mt2.timestampSeconds,
            VecBuilder.fill(xyStdDev, xyStdDev, ROT_STDDEV)
        );

        m_visibleHubTags = mt2.tagCount;
        m_hasValidPose   = true;
        return true;
    }

    /**
     * MegaTag1 fallback. YALL's {@code getMaxTagAmbiguity()} avoids
     * manually iterating rawFiducials.
     */
    private void tryMegaTag1Update() {
        Optional<PoseEstimate> estimate = m_mt1Estimator.getAlliancePoseEstimate();

        if (estimate.isEmpty() || !estimate.get().hasData || estimate.get().tagCount == 0) {
            return;
        }

        PoseEstimate mt1 = estimate.get();

        if (mt1.tagCount == 1) {
            if (mt1.getMaxTagAmbiguity() > MAX_AMBIGUITY_MT1) return;
            if (mt1.avgTagDist > MAX_SINGLE_TAG_DIST_M)       return;
        }

        m_swerveDrive.addVisionMeasurement(
            mt1.pose.toPose2d(),
            mt1.timestampSeconds,
            VecBuilder.fill(MT1_XY_STDDEV, MT1_XY_STDDEV, ROT_STDDEV)
        );

        m_visibleHubTags = mt1.tagCount;
        m_hasValidPose   = true;
    }

    // ----------------------------------------------------------------
    //  Alliance resolution
    // ----------------------------------------------------------------

    private void resolveAlliance() {
        Optional<Alliance> alliance = DriverStation.getAlliance();
        if (alliance.isEmpty()) return;

        boolean isRed = alliance.get() == Alliance.Red;
        m_hubCenter = isRed ? RED_HUB_CENTER : BLUE_HUB_CENTER;

        // YALL: withAprilTagIdFilter takes List<Integer>
        m_limelight.getSettings()
            .withAprilTagIdFilter(isRed ? RED_HUB_TAG_IDS : BLUE_HUB_TAG_IDS);

        m_allianceResolved = true;
    }

    // ----------------------------------------------------------------
    //  Hub aiming state
    // ----------------------------------------------------------------

    private void updateHubAimingState() {
        // YAGSL: getPose() returns the estimator's fused pose
        Pose2d robotPose = m_swerveDrive.getPose();
        m_distToHubM = robotPose.getTranslation().getDistance(m_hubCenter);

        // YALL: txnc (principal-pixel corrected offset) — more accurate than tx on calibrated cameras
        m_lastTxDeg = m_limelight.getData().targetData.getHorizontalOffsetFromPrincipal();
    }

    // ----------------------------------------------------------------
    //  Public aiming API
    // ----------------------------------------------------------------

    /**
     * Returns omega (rad/s) to rotate toward the hub center.
     *
     * <p>Plug into {@code ChassisSpeeds.omegaRadiansPerSecond}.
     * Driver keeps full translation control. Works even when no tags are
     * currently visible, because it uses the fused YAGSL pose estimate.
     *
     * @return omega rad/s, CCW positive
     */
    public double calculateAimOmega() {
        Pose2d        robotPose  = m_swerveDrive.getPose();
        Translation2d toHub      = m_hubCenter.minus(robotPose.getTranslation());
        double        targetRad  = Math.atan2(toHub.getY(), toHub.getX());
        double        currentRad = robotPose.getRotation().getRadians();

        double raw    = m_aimController.calculate(currentRad, targetRad);
        double smooth = m_omegaFilter.calculate(raw);
        return MathUtil.clamp(smooth, -AIM_MAX_VEL_RAD_S, AIM_MAX_VEL_RAD_S);
    }

    /**
     * Resets the aiming PID to the robot's current heading.
     * Call once at the start of an aiming command to prevent a large error spike.
     */
    public void resetAimController() {
        m_aimController.reset(m_swerveDrive.getPose().getRotation().getRadians());
        m_omegaFilter.reset();
    }

    /** @return true when heading is within tolerance AND ≥1 hub tag is visible. */
    public boolean isAimedAtHub() {
        return m_aimController.atGoal() && m_visibleHubTags >= 1;
    }

    /** @return the target heading (Rotation2d) to face the hub center. */
    public Rotation2d getHubAimAngle() {
        Translation2d toHub = m_hubCenter.minus(m_swerveDrive.getPose().getTranslation());
        return new Rotation2d(Math.atan2(toHub.getY(), toHub.getX()));
    }

    /** @return distance from estimated robot position to hub center (meters). */
    public double getDistanceToHubMeters() { return m_distToHubM; }

    /** @return number of hub tags currently visible. */
    public int getVisibleHubTagCount() { return m_visibleHubTags; }

    /** @return true if a valid vision measurement was injected this loop. */
    public boolean hasValidPose() { return m_hasValidPose; }

    /** @return horizontal offset from principal pixel to target (txnc, degrees). */
    public double getRawTxDegrees() { return m_lastTxDeg; }

    /** @return the active hub center (alliance-aware once DS is connected). */
    public Translation2d getHubCenter() { return m_hubCenter; }

    // ----------------------------------------------------------------
    //  LED + pipeline control
    // ----------------------------------------------------------------

    public void enableLEDs()        { m_limelight.getSettings().withLimelightLEDMode(LEDMode.FORCE_ON);  }
    public void disableLEDs()       { m_limelight.getSettings().withLimelightLEDMode(LEDMode.FORCE_OFF); }
    public void ledPipelineControl(){ m_limelight.getSettings().withLimelightLEDMode(LEDMode.PIPELINE);  }
    public void setPipeline(int i)  { m_limelight.getSettings().withPipelineIndex(i); }

    // ----------------------------------------------------------------
    //  Telemetry
    // ----------------------------------------------------------------

    private void publishTelemetry() {
        SmartDashboard.putBoolean("Limelight/HasValidPose",     m_hasValidPose);
        SmartDashboard.putNumber ("Limelight/TxDeg",            m_lastTxDeg);
        SmartDashboard.putNumber ("Limelight/DistToHubM",       m_distToHubM);
        SmartDashboard.putNumber ("Limelight/VisibleHubTags",   m_visibleHubTags);
        SmartDashboard.putBoolean("Limelight/IsAimed",          isAimedAtHub());
        SmartDashboard.putBoolean("Limelight/AllianceResolved", m_allianceResolved);
        SmartDashboard.putNumber ("Limelight/AimAngleDeg",      getHubAimAngle().getDegrees());
        SmartDashboard.putNumber ("Limelight/AimErrorDeg",
            Units.radiansToDegrees(m_aimController.getPositionError()));
        SmartDashboard.putNumber ("Limelight/HubCenterX",       m_hubCenter.getX());
        SmartDashboard.putNumber ("Limelight/HubCenterY",       m_hubCenter.getY());
    }
}
