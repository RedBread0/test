// ============================================================
//  AimAtHubCommand.java
//  2026 FRC — Hub aiming command using YAGSL SwerveDrive
// ============================================================

package frc.robot.commands;

import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;

import swervelib.SwerveDrive;

import frc.robot.subsystems.LimelightSubsystem;

import java.util.function.DoubleSupplier;

/**
 * AimAtHubCommand
 *
 * <p>While active, the driver keeps full X/Y translation control.
 * Rotation is overridden by the Limelight hub-aiming PID.
 *
 * <p>Uses YAGSL's built-in {@code driveFieldOriented(ChassisSpeeds)} —
 * no manual field→robot conversion needed.
 *
 * <p><b>Teleop binding (hold button):</b>
 * <pre>{@code
 *   new JoystickButton(controller, Button.kRightBumper.value)
 *       .whileTrue(new AimAtHubCommand(
 *           m_swerve.getSwerveDrive(),
 *           m_limelight,
 *           () -> -controller.getLeftY() * DriveConstants.MAX_SPEED,
 *           () -> -controller.getLeftX() * DriveConstants.MAX_SPEED
 *       ));
 * }</pre>
 *
 * <p><b>Autonomous (ends when aimed):</b>
 * Change {@code isFinished()} to {@code return m_limelight.isAimedAtHub();}
 */
public class AimAtHubCommand extends Command {

    private final SwerveDrive       m_swerveDrive;
    private final LimelightSubsystem m_limelight;
    private final DoubleSupplier    m_xSupplier;  // field-relative, m/s
    private final DoubleSupplier    m_ySupplier;  // field-relative, m/s

    /**
     * @param swerveDrive  The YAGSL SwerveDrive object
     * @param limelight    The LimelightSubsystem
     * @param xSpeed       Supplier for field-relative X speed (m/s) — driver's forward/back
     * @param ySpeed       Supplier for field-relative Y speed (m/s) — driver's strafe
     */
    public AimAtHubCommand(
        SwerveDrive swerveDrive,
        LimelightSubsystem limelight,
        DoubleSupplier xSpeed,
        DoubleSupplier ySpeed
    ) {
        m_swerveDrive = swerveDrive;
        m_limelight   = limelight;
        m_xSupplier   = xSpeed;
        m_ySupplier   = ySpeed;

        // Require LimelightSubsystem so it can't be interrupted by another command.
        // Do NOT require SwerveDrive here — it's not a SubsystemBase in YAGSL,
        // so your SwerveSubsystem wrapper should be required instead if needed.
        addRequirements(limelight);
    }

    @Override
    public void initialize() {
        m_limelight.resetAimController();
        m_limelight.enableLEDs();
    }

    @Override
    public void execute() {
        double omega = m_limelight.calculateAimOmega();

        // YAGSL: driveFieldOriented handles the field→robot frame conversion internally.
        // Driver controls vx/vy; vision controls omega.
        m_swerveDrive.driveFieldOriented(new ChassisSpeeds(
            m_xSupplier.getAsDouble(),
            m_ySupplier.getAsDouble(),
            omega
        ));
    }

    @Override
    public void end(boolean interrupted) {
        m_limelight.disableLEDs();
        m_swerveDrive.driveFieldOriented(new ChassisSpeeds(0, 0, 0));
    }

    @Override
    public boolean isFinished() {
        // Teleop: never auto-end — button hold controls the command.
        // Auto: change to: return m_limelight.isAimedAtHub();
        return false;
    }
}
