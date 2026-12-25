package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.marswars.logging.LogKeyAudit;
import frc.robot.RobotConstants.RobotStates;
import java.util.List;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.simulation.DriverStationSim;

/** Runs the robot through every state, then checks the names of everything it logged. */
class LogKeysTest {
    @BeforeAll
    static void runTheRobot() {
        assertTrue(HAL.initialize());
        DriverStationSim.setAllianceStationId(AllianceStationID.BLUE_1);
        DriverStationSim.setDsAttached(true);
        DriverStationSim.notifyNewData();
        LogKeyAudit.start();

        Robot robot = new Robot();
        for (RobotStates state : RobotStates.values()) {
            RobotContainer.getInstance().setWantedState(state);
            robot.robotPeriodic();
        }
    }

    @AfterAll
    static void stop() {
        LogKeyAudit.stop();
        DriverStationSim.resetData();
    }

    @Test
    void everyKeyIsClean() {
        assertEquals(List.of(), LogKeyAudit.problems());
    }

    @Test
    void theRobotWasReallyLogged() {
        List<String> keys = LogKeyAudit.keys();
        for (String key :
                List.of(
                        "RealOutputs/Robot/State",
                        "RealOutputs/Robot/MatchTime",
                        "RealOutputs/Subsystem/Swerve/LoopTimeMs",
                        "RealOutputs/Subsystem/Localization/FieldPose",
                        "RealOutputs/Vision/Accepted",
                        "Vision/TagSolutions/Timestamps")) {
            assertTrue(keys.contains(key), "missing " + key + " in\n" + String.join("\n", keys));
        }
    }
}
