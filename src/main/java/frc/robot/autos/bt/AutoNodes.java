package frc.robot.autos.bt;

import com.marswars.bt.RobotStateNodes;
import com.marswars.bt.core.BehaviorTreeFactory;
import com.marswars.bt.swerve.SwerveNodes;
import frc.robot.RobotConstants.RobotStates;
import frc.robot.RobotContainer;
import frc.robot.subsystems.swerve.SwerveSubsystem;

/**
 * The robot's behavior-tree vocabulary: every action and condition an XML auto in {@code
 * deploy/autos/} can use, on top of MW-Lib's built-in nodes.
 *
 * <p>Never call a subsystem's {@code getInstance()} in a node constructor, only while it ticks:
 * trees are built to validate the XML (and in unit tests) without touching hardware.
 */
public final class AutoNodes {
    private AutoNodes() {}

    /** Factory with MW-Lib's built-ins plus every robot node. */
    public static BehaviorTreeFactory createFactory() {
        BehaviorTreeFactory factory = new BehaviorTreeFactory();
        registerNodes(factory);
        return factory;
    }

    /** Adds this robot's nodes to {@code factory}. */
    public static void registerNodes(BehaviorTreeFactory factory) {
        // SetWantedState / IsSystemState: the same robot states teleop uses
        RobotStateNodes.register(factory, RobotContainer::getInstance, RobotStates.class);

        // FollowTrajectory, WaitForChoreoEvent, SetSwerveState and the Choreo/chassis conditions
        SwerveNodes.register(factory, SwerveSubsystem::getInstance);

        // Add one factory.registerSetState(...) per subsystem that autos move on their own
    }
}
