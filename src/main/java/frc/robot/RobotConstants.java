package frc.robot;

import com.marswars.subsystem.MwConstants;
import com.marswars.util.RobotIdentity;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.hardware.power.PowerDistribution.ModuleType;

/**
 * The robot's own constants ({@link RobotContainer}'s {@code CONSTANTS}), the way each subsystem
 * has a {@code *Constants} class.
 */
public class RobotConstants extends MwConstants {

    /**
     * The robot's super state machine states, owned by {@link RobotContainer}. Buttons and autos
     * ask for one of these with {@code RobotContainer.getInstance().setWantedState(...)}.
     */
    public enum RobotStates {
        /** Disabled: nothing moves */
        IDLE,
        /** Teleop driving with no button held */
        DRIVE,
        /** Cross the wheels so the robot can't be pushed */
        BRAKE,
        /** Autonomous: the auto sets subsystem states itself, so the robot asks for nothing */
        AUTO,
        /** Utility mode: dashboard maintenance buttons set subsystem states directly */
        MAINTENANCE
    }

    // =============================================================================
    // ROBOT IDENTITY
    // =============================================================================
    // Static, not per-instance: subsystems read it while RobotContainer (which owns CONSTANTS) is
    // still being constructed, e.g. SwerveConstants.create() picks its variant from it.

    /** The robots this code can run on; per-robot constants variants switch on {@link #ROBOT}. */
    public enum Robot {
        ALPHA_BOT,
        BETA_BOT,
        SIM_BOT
    }

    /** The robot the code is running on, from the burned "RobotName" (SimBot in simulation). */
    public static final Robot ROBOT = RobotIdentity.getInstance().getRobot(Robot.class);

    // =============================================================================
    // POWER
    // =============================================================================
    // Static: logging needs the board before RobotContainer (which owns CONSTANTS) is built.
    // KICKOFF: match these to the robot. AdvantageKit logs a REV PDH or an original CTRE PDP.

    public static final CANPort POWER_DISTRIBUTION_BUS = CANPort.CAN_S0;
    public static final int POWER_DISTRIBUTION_ID = 1;
    public static final ModuleType POWER_DISTRIBUTION_TYPE = ModuleType.REV;

    // =============================================================================
    // DRIVING
    // =============================================================================

    /** Driver speed scale while driving normally (1 = full speed). */
    public final double DRIVE_SPEED_SCALE = 1.0;
}
