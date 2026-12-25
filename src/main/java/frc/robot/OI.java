package frc.robot;

import frc.robot.RobotConstants.RobotStates;
import frc.robot.subsystems.localization.LocalizationSubsystem;
import frc.robot.subsystems.swerve.SwerveSubsystem;
import java.util.Optional;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.button.CommandXboxController;
import org.wpilib.command2.button.Trigger;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.tunable.Tunables;

/** Controller and dashboard bindings. The only class that reads joysticks. */
public abstract class OI {
    private static final CommandXboxController driver_controller_ = new CommandXboxController(0);

    /** Binds every button. Call once, from {@link Robot}'s constructor. */
    public static void configureBindings() {
        RobotContainer robot = RobotContainer.getInstance();

        // =============================================================================
        // DASHBOARD BUTTONS
        // =============================================================================
        dashboardButton("Zero Gyro Yaw", SwerveSubsystem.getInstance().zeroGyroYaw());
        dashboardButton("Zero Wheel Offsets", SwerveSubsystem.getInstance().setModuleOffsets());
        dashboardButton(
                "Set Start Pose",
                Commands.runOnce(LocalizationSubsystem.getInstance()::resetPoseToAutoStart));

        // =============================================================================
        // DRIVER CONTROLLER BINDINGS
        // =============================================================================
        driver_controller_
                .rightStick()
                .onTrue(Commands.runOnce(robot::toggleFieldCentric).ignoringDisable(true));
        whileHeld(driver_controller_.x(), RobotStates.BRAKE, RobotStates.DRIVE);
    }

    /**
     * Holds the robot in a state while a button is down. Letting go only asks for {@code release}
     * if nothing else has asked for a different state since.
     *
     * @param button the button to hold
     * @param state the robot state while it is held
     * @param release the robot state to go to when it is let go
     */
    private static void whileHeld(Trigger button, RobotStates state, RobotStates release) {
        RobotContainer robot = RobotContainer.getInstance();
        button.whileTrue(
                Commands.startEnd(
                        () -> robot.setWantedState(state),
                        () -> {
                            if (robot.getWantedState() == state) {
                                robot.setWantedState(release);
                            }
                        }));
    }

    /**
     * Publishes a command as a dashboard button that also works while disabled. It must be a
     * tunable: WPILib 2027 telemetry is read-only to dashboards.
     */
    private static void dashboardButton(String name, Command command) {
        Tunables.publish("SmartDashboard/" + name, command.ignoringDisable(true));
    }

    /**
     * @return driver left stick x axis (raw)
     */
    public static double getDriverJoystickLeftX() {
        return driver_controller_.getLeftX();
    }

    /**
     * @return driver left stick y axis (raw)
     */
    public static double getDriverJoystickLeftY() {
        return driver_controller_.getLeftY();
    }

    /**
     * @return driver right stick x axis (raw)
     */
    public static double getDriverJoystickRightX() {
        return driver_controller_.getRightX();
    }

    /**
     * @return driver d-pad direction clockwise from up, empty if nothing is pressed
     */
    public static Optional<Rotation2d> getDriverJoystickPOV() {
        return driver_controller_.getHID().getHID().getPOV().getAngle();
    }
}
