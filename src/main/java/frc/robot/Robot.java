package frc.robot;

import com.marswars.auto.AutoManager;
import com.marswars.auto.BehaviorTreeAuto;
import com.marswars.bt.debug.BtLiveServer;
import com.marswars.bt.monitor.BehaviorTreeFileLogger;
import com.marswars.dashboard.Elastic;
import com.marswars.geometry.AllianceFlipUtil;
import com.marswars.logging.MwLog;
import com.marswars.swerve_lib.OperatorPerspective;
import frc.robot.RobotConstants.RobotStates;
import frc.robot.autos.bt.AutoNodes;
import frc.robot.field.FieldRegions;
import frc.robot.subsystems.swerve.SwerveSubsystem;
import org.littletonrobotics.junction.LoggedRobot;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.driverstation.MatchState;
import org.wpilib.framework.RobotBase;
import org.wpilib.hardware.power.PowerDistribution;
import org.wpilib.system.DataLogManager;
import org.wpilib.system.Filesystem;

/** Wires the framework together and turns match modes into robot states. */
public class Robot extends LoggedRobot {

    private final RobotContainer robot_container_;

    public Robot() {
        // Before anything that flips a pose
        AllianceFlipUtil.configureFieldGeometry(FieldRegions.FIELD);

        // Warn about slow loops at the same 80 ms as AdvantageKit, not on every small hiccup
        CommandScheduler.getInstance().setPeriod(4.0 * getPeriod());

        // Before logging starts, which is in RobotContainer
        MwLog.enablePowerDistributionLogging(
                new PowerDistribution(
                        RobotConstants.POWER_DISTRIBUTION_BUS,
                        RobotConstants.POWER_DISTRIBUTION_ID,
                        RobotConstants.POWER_DISTRIBUTION_TYPE));

        // Load the subsystems (this also starts logging)
        robot_container_ = RobotContainer.getInstance();
        if (MwLog.isReplay()) {
            setUseTiming(false); // replay as fast as possible
        }

        OI.configureBindings();

        // Autos are behavior trees: every deploy/autos/trees/*.xml is a chooser option
        AutoManager.getInstance()
                .registerAutos(
                        BehaviorTreeAuto.loadAll(
                                AutoNodes.createFactory(),
                                Filesystem.getDeployDirectory().toPath().resolve("autos/trees")));
        startBtLiveServer();
        BehaviorTreeFileLogger.enableDefault(); // one replayable .btlog per auto run

        Elastic.selectTab("Autonomous");
    }

    @Override
    public void robotPeriodic() {
        // Buttons
        CommandScheduler.getInstance().run();
        // The running auto; before doControlLoop so the states it asks for apply in this same loop
        AutoManager.getInstance().periodic();
        // The robot state machine, then every subsystem
        robot_container_.doControlLoop();

        MwLog.log(RobotContainer.LOG_KEY + "MatchTime", MatchState.getMatchTime());
    }

    @Override
    public void disabledStart() {
        AutoManager.getInstance().stop();
        robot_container_.setWantedState(RobotStates.IDLE);
    }

    @Override
    public void disabledPeriodic() {
        // The alliance can change until the match starts
        MatchState.getAlliance()
                .ifPresent(alliance ->
                        SwerveSubsystem.getInstance()
                                .setOperatorForwardDirection(
                                        OperatorPerspective.forward(
                                                alliance, FieldRegions.FIELD.origin())));
    }

    @Override
    public void autonomousStart() {
        Elastic.selectTab("Autonomous");
        robot_container_.setWantedState(RobotStates.AUTO);
        AutoManager.getInstance().start();
    }

    @Override
    public void teleopStart() {
        AutoManager.getInstance().stop();
        CommandScheduler.getInstance().cancelAll();
        robot_container_.setWantedState(RobotStates.DRIVE);
        Elastic.selectTab("Teleoperated");
    }

    @Override
    public void utilityStart() {
        CommandScheduler.getInstance().cancelAll();
        robot_container_.setWantedState(RobotStates.MAINTENANCE);
    }

    /** Streams running behavior trees to Arbor. Never fatal. */
    private static void startBtLiveServer() {
        if (MwLog.isReplay()) {
            return;
        }
        try {
            BtLiveServer.start(
                    BtLiveServer.Options.defaults()
                            .withRobotName(RobotBase.isSimulation() ? "sim" : "robot"));
        } catch (RuntimeException e) {
            DataLogManager.log("BT live server not started: " + e.getMessage());
        }
    }
}
