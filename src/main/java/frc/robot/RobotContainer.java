package frc.robot;

import com.marswars.logging.MwLog;
import com.marswars.subsystem.MwSuperStateMachine;
import com.marswars.swerve_lib.SwerveStates;
import frc.robot.RobotConstants.RobotStates;
import frc.robot.subsystems.localization.LocalizationConstants.LocalizationStates;
import frc.robot.subsystems.localization.LocalizationSubsystem;
import frc.robot.subsystems.swerve.SwerveSubsystem;

/**
 * The robot's super state machine, and the only place that coordinates subsystems. Buttons (OI) and
 * autos ask for a {@link RobotStates} with {@code setWantedState(...)}. It works like a subsystem's
 * state machine and runs every loop before the subsystems:
 *
 * <ul>
 *   <li>{@link #handleStateTransition}: every decision.
 *   <li>{@link #updateLogic}: no decisions. A switch on the robot state that asks each subsystem
 *       for the state it needs, every loop.
 * </ul>
 */
public class RobotContainer extends MwSuperStateMachine<RobotStates, RobotConstants> {

    private static RobotContainer instance_ = null;

    public static synchronized RobotContainer getInstance() {
        if (instance_ == null) {
            instance_ = new RobotContainer();
        }
        return instance_;
    }

    private final SwerveSubsystem swerve_ = SwerveSubsystem.getInstance();
    private final LocalizationSubsystem localization_ = LocalizationSubsystem.getInstance();

    // Driver settings
    private boolean field_centric_ = true;

    // Decided in handleStateTransition, used in updateLogic
    private SwerveStates drive_mode_ = SwerveStates.FIELD_CENTRIC;

    private RobotContainer() {
        super(RobotStates.IDLE, new RobotConstants(), BuildConstants.class);
        // !!!!!! ALL SUBSYSTEMS MUST BE REGISTERED HERE TO RUN !!!!!!!
        registerSubsystem(swerve_);
        registerSubsystem(localization_);

        // !!!!! LEAVE THIS LINE AS THE LAST LINE IN THE CONSTRUCTOR !!!!!!
        reset();
    }

    @Override
    protected void handleStateTransition(RobotStates wanted) {
        if (field_centric_) {
            drive_mode_ = SwerveStates.FIELD_CENTRIC;
        } else {
            drive_mode_ = SwerveStates.ROBOT_CENTRIC;
        }
        system_state_ = wanted;
    }

    @Override
    protected void updateLogic(double timestamp) {
        switch (system_state_) {
            case IDLE -> {
                swerve_.setWantedState(SwerveStates.IDLE);
                localization_.setWantedState(LocalizationStates.FULL);
            }
            case DRIVE -> {
                swerve_.setWantedState(drive_mode_);
                swerve_.setTeleOpVelocityScalar(CONSTANTS.DRIVE_SPEED_SCALE);
                localization_.setWantedState(LocalizationStates.FULL);
            }
            case BRAKE -> {
                swerve_.setWantedState(SwerveStates.BRAKE);
                localization_.setWantedState(LocalizationStates.FULL);
            }
            case AUTO, MAINTENANCE -> {
                // Hands off: the auto or the maintenance dashboard buttons set subsystem states.
            }
        }
    }

    // =============================================================================
    // DRIVER SETTINGS (not robot states)
    // =============================================================================

    /** Switch between field centric and robot centric driving. */
    public void toggleFieldCentric() {
        field_centric_ = !field_centric_;
        MwLog.log(LOG_KEY + "FieldCentric", field_centric_);
    }
}
