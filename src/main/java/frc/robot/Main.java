package frc.robot;

import org.wpilib.framework.RobotBase;

/** Program entry point. Don't add anything here; robot code starts in {@link Robot}. */
public final class Main {
    private Main() {}

    public static void main(String... args) {
        RobotBase.startRobot(Robot::new);
    }
}
