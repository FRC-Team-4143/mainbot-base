package frc.robot;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.ObjectMapper;
import com.marswars.bt.core.BehaviorTreeFactory;
import com.marswars.bt.core.PortType;
import com.marswars.bt.core.TreeSpec;
import com.marswars.bt.xml.BtXmlParser;
import com.marswars.mechanisms.MotorConfig;
import com.marswars.subsystem.MwConstants;
import com.marswars.swerve_lib.SwerveDriveConfig;
import com.marswars.swerve_lib.module.SwerveModuleConfig;
import frc.robot.RobotConstants.Robot;
import frc.robot.autos.bt.AutoNodes;
import frc.robot.subsystems.swerve.SwerveConstants;
import java.io.IOException;
import java.lang.reflect.Field;
import java.lang.reflect.Modifier;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.TreeMap;
import java.util.regex.Pattern;
import java.util.stream.Stream;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;

/**
 * Checks that constants are filled in, and that numbers written in two places agree. Finds every
 * {@code *Constants} class that extends MwConstants by itself, so a new subsystem is covered
 * without a change here. Each test lists every problem it finds, not just the first.
 */
class ConfigTest {
    /** The robot the paths are drawn for. Choreo holds one robot's numbers; variants may differ. */
    private static final Robot CHOREO_ROBOT = Robot.ALPHA_BOT;

    private static final Path CHOREO = Path.of("src/main/deploy/choreo");
    private static final Path AUTOS = Path.of("src/main/deploy/autos/trees");

    /** How far apart Choreo and the robot may put a module, in meters. */
    private static final double POSITION_TOLERANCE = 0.005;

    /** How far apart ratios and wheel sizes may be, as a fraction. */
    private static final double RATIO_TOLERANCE = 0.03;

    /** Constants with these names can't work at zero, so zero means nobody set them. */
    private static final Pattern MUST_BE_POSITIVE =
            Pattern.compile(
                    ".*(RATIO|RADIUS|DIAMETER|MASS|CURRENT_LIMIT|SPEED_AT_12V).*"
                            + "|.*MAX_.*(RATE|ACCEL|SPEED|VELOCITY).*");

    @BeforeAll
    static void startHal() {
        assertTrue(HAL.initialize());
    }

    // ------------------------------------------------
    // Constants
    // ------------------------------------------------

    @Test
    void everyConstantIsSet() throws Exception {
        List<String> problems = new ArrayList<>();
        for (Class<?> type : constantsClasses()) {
            Object constants = type.getDeclaredConstructor().newInstance();
            for (Field field : type.getFields()) {
                String name = type.getSimpleName() + "." + field.getName();
                Object value = field.get(constants);
                if (value == null) {
                    problems.add(name + " is null");
                } else if (value instanceof Number number) {
                    double x = number.doubleValue();
                    if (!Double.isFinite(x)) {
                        problems.add(name + " is " + x);
                    } else if (x <= 0 && MUST_BE_POSITIVE.matcher(field.getName()).matches()) {
                        problems.add(name + " is " + x + ", so it was probably never set");
                    }
                }
            }
        }
        assertNoProblems(problems);
    }

    @Test
    void noTwoMotorsShareACanId() throws Exception {
        List<String> problems = new ArrayList<>();
        for (Robot robot : Robot.values()) {
            Map<String, String> owners = new HashMap<>();
            for (Map.Entry<String, MotorConfig> entry : motors(robot).entrySet()) {
                MotorConfig motor = entry.getValue();
                String device =
                        (motor.isFXS() ? "TalonFXS " : "TalonFX ")
                                + motor.can_id
                                + " on bus "
                                + motor.canbus_name;
                String other = owners.putIfAbsent(device, entry.getKey());
                if (other != null) {
                    problems.add(
                            robot
                                    + ": "
                                    + other
                                    + " and "
                                    + entry.getKey()
                                    + " are both "
                                    + device);
                }
            }
        }
        assertNoProblems(problems);
    }

    @Test
    void swerveNumbersMakeSense() throws Exception {
        List<String> problems = new ArrayList<>();
        for (Robot robot : Robot.values()) {
            SwerveConstants constants = swerve(robot);
            SwerveDriveConfig drive = constants.getDriveConfig();
            checkCorner(problems, robot + " front left", drive.FL_MODULE_CONSTANTS, 1, 1);
            checkCorner(problems, robot + " front right", drive.FR_MODULE_CONSTANTS, 1, -1);
            checkCorner(problems, robot + " back left", drive.BL_MODULE_CONSTANTS, -1, 1);
            checkCorner(problems, robot + " back right", drive.BR_MODULE_CONSTANTS, -1, -1);

            Set<Integer> encoders = new HashSet<>();
            for (SwerveModuleConfig module : modules(drive).values()) {
                if (!encoders.add(module.encoder_id)) {
                    problems.add(robot + ": two modules use encoder " + module.encoder_id);
                }
            }
            double top_speed = drive.FL_MODULE_CONSTANTS.speed_at_12_volts;
            if (constants.MAX_TRANSLATION_RATE > top_speed) {
                problems.add(
                        robot
                                + ": MAX_TRANSLATION_RATE "
                                + constants.MAX_TRANSLATION_RATE
                                + " is faster than the wheels can go ("
                                + top_speed
                                + ")");
            }
        }
        assertNoProblems(problems);
    }

    // ------------------------------------------------
    // Choreo
    // ------------------------------------------------

    @Test
    void choreoDescribesThisRobot() throws Exception {
        List<String> problems = new ArrayList<>();
        SwerveConstants constants = swerve(CHOREO_ROBOT);
        SwerveDriveConfig drive = constants.getDriveConfig();
        SwerveModuleConfig module = drive.FL_MODULE_CONSTANTS;
        JsonNode choreo = choreoConfig();

        comparePosition(problems, "front left", choreo.path("frontLeft"), module);
        comparePosition(problems, "back left", choreo.path("backLeft"), drive.BL_MODULE_CONSTANTS);
        compareRatio(
                problems, "wheel radius (m)", number(choreo.path("radius")), module.wheel_radius_m);
        compareRatio(
                problems,
                "drive gearing",
                number(choreo.path("gearing")),
                module.module_type.driveRatio);

        // Choreo's vmax is the motor's speed (rad/s), before the gearing
        double path_speed =
                number(choreo.path("vmax"))
                        / number(choreo.path("gearing"))
                        * number(choreo.path("radius"));
        if (!(path_speed <= module.speed_at_12_volts)) {
            problems.add(
                    String.format(
                            "paths may ask for %.2f m/s, but the robot's top speed is %.2f m/s",
                            path_speed, module.speed_at_12_volts));
        }
        assertNoProblems(problems);
    }

    /** Changing the robot in Choreo doesn't change the paths until each one is generated again. */
    @Test
    void everyPathWasGeneratedWithTheCurrentSettings() throws Exception {
        List<String> problems = new ArrayList<>();
        JsonNode current = choreoConfig();
        for (Path file : pathFiles()) {
            JsonNode trajectory = readJson(file).path("trajectory");
            if (trajectory.path("samples").isEmpty()) {
                problems.add(file.getFileName() + " was never generated");
                continue;
            }
            List<String> changed = new ArrayList<>();
            findChanges(changed, "", current, trajectory.path("config"));
            if (!changed.isEmpty()) {
                problems.add(file.getFileName() + " is out of date, generate it again: " + changed);
            }
        }
        assertNoProblems(problems);
    }

    /** An event name that no path has would leave the auto waiting for it. */
    @Test
    void everyEventAnAutoWaitsForIsInItsPaths() throws Exception {
        List<String> problems = new ArrayList<>();
        BehaviorTreeFactory factory = new BehaviorTreeFactory(() -> 0.0);
        AutoNodes.registerNodes(factory);
        for (Path auto : files(AUTOS, ".xml")) {
            TreeSpec spec = BtXmlParser.parse(auto);
            Set<String> events = new HashSet<>();
            for (String path : factory.literalPortValues(spec, PortType.TRAJECTORY)) {
                Path file = CHOREO.resolve(path + ".traj");
                if (Files.exists(file)) { // BtAutosParseTest reports missing paths
                    readJson(file).path("events").forEach(e -> events.add(e.path("name").asText()));
                }
            }
            for (String event : factory.literalPortValues(spec, PortType.EVENT)) {
                if (!events.contains(event)) {
                    problems.add(
                            auto.getFileName()
                                    + " waits for \""
                                    + event
                                    + "\", but its paths only have "
                                    + events);
                }
            }
        }
        assertNoProblems(problems);
    }

    // ------------------------------------------------
    // Helpers
    // ------------------------------------------------

    private static void assertNoProblems(List<String> problems) {
        assertTrue(problems.isEmpty(), "\n  " + String.join("\n  ", problems));
    }

    private static void checkCorner(
            List<String> problems, String name, SwerveModuleConfig module, int x, int y) {
        if (module.location_x * x <= 0 || module.location_y * y <= 0) {
            problems.add(
                    String.format(
                            "%s module is in the wrong corner: (%.3f, %.3f)",
                            name, module.location_x, module.location_y));
        }
        if (!(module.wheel_radius_m > 0) || !(module.speed_at_12_volts > 0)) {
            problems.add(name + " module needs a wheel radius and a speed at 12 V");
        }
    }

    private static void comparePosition(
            List<String> problems, String name, JsonNode choreo, SwerveModuleConfig module) {
        double x = number(choreo.path("x"));
        double y = number(choreo.path("y"));
        if (!(Math.hypot(x - module.location_x, y - module.location_y) <= POSITION_TOLERANCE)) {
            problems.add(
                    String.format(
                            "%s module (m): Choreo has (%.4f, %.4f), the robot has (%.4f, %.4f)",
                            name, x, y, module.location_x, module.location_y));
        }
    }

    private static void compareRatio(
            List<String> problems, String name, double choreo, double robot) {
        if (!(Math.abs(choreo / robot - 1.0) <= RATIO_TOLERANCE)) {
            problems.add(
                    String.format("%s: Choreo has %.4f, the robot has %.4f", name, choreo, robot));
        }
    }

    /** Adds the names of the settings that differ between the project and one path. */
    private static void findChanges(
            List<String> changed, String name, JsonNode project, JsonNode path) {
        if (project.isObject() && !project.has("val")) {
            project.fieldNames()
                    .forEachRemaining(key ->
                            findChanges(
                                    changed,
                                    name.isEmpty() ? key : name + "." + key,
                                    project.path(key),
                                    path.path(key)));
        } else if (!(Math.abs(number(project) - number(path)) < 1e-6)) {
            changed.add(name);
        }
    }

    /** A Choreo number, stored as {@code {"exp": "11 in", "val": 0.2794}} or plain. */
    private static double number(JsonNode node) {
        return (node.has("val") ? node.path("val") : node).asDouble(Double.NaN);
    }

    private static JsonNode choreoConfig() throws IOException {
        List<Path> projects = files(CHOREO, ".chor");
        assertFalse(projects.isEmpty(), "no Choreo project in " + CHOREO);
        return readJson(projects.get(0)).path("config");
    }

    private static List<Path> pathFiles() throws IOException {
        return files(CHOREO, ".traj");
    }

    private static List<Path> files(Path folder, String extension) throws IOException {
        try (Stream<Path> files = Files.walk(folder)) {
            return files.filter(p -> p.toString().endsWith(extension)).sorted().toList();
        }
    }

    private static JsonNode readJson(Path file) throws IOException {
        return new ObjectMapper().readTree(file.toFile());
    }

    /** Every concrete class in the robot code that extends MwConstants, per-robot ones included. */
    private static List<Class<?>> constantsClasses() throws Exception {
        Path root =
                Path.of(
                        RobotConstants.class
                                .getProtectionDomain()
                                .getCodeSource()
                                .getLocation()
                                .toURI());
        List<Class<?>> classes = new ArrayList<>();
        for (Path file : files(root, "Constants.class")) {
            String name = root.relativize(file).toString().replace(".class", "");
            Class<?> type = Class.forName(name.replace('/', '.').replace('\\', '.'));
            if (MwConstants.class.isAssignableFrom(type)
                    && !Modifier.isAbstract(type.getModifiers())) {
                classes.add(type);
            }
        }
        assertTrue(classes.contains(SwerveConstants.class), "found only " + classes);
        return classes;
    }

    /** BETA_BOT uses BetaSwerveConstants if there is one, otherwise SwerveConstants. */
    private static Object constantsFor(Class<?> base, Robot robot) throws Exception {
        String word = robot.name().split("_")[0];
        String prefix = word.charAt(0) + word.substring(1).toLowerCase();
        for (Class<?> type : constantsClasses()) {
            if (base.isAssignableFrom(type)
                    && type.getSimpleName().equals(prefix + base.getSimpleName())) {
                return type.getDeclaredConstructor().newInstance();
            }
        }
        return base.getDeclaredConstructor().newInstance();
    }

    private static SwerveConstants swerve(Robot robot) throws Exception {
        return (SwerveConstants) constantsFor(SwerveConstants.class, robot);
    }

    private static Map<String, SwerveModuleConfig> modules(SwerveDriveConfig drive) {
        return Map.of(
                "front left", drive.FL_MODULE_CONSTANTS,
                "front right", drive.FR_MODULE_CONSTANTS,
                "back left", drive.BL_MODULE_CONSTANTS,
                "back right", drive.BR_MODULE_CONSTANTS);
    }

    /** Every motor on a robot: the swerve's, and each MotorConfig field of a constants class. */
    private static Map<String, MotorConfig> motors(Robot robot) throws Exception {
        Map<String, MotorConfig> motors = new TreeMap<>();
        modules(swerve(robot).getDriveConfig())
                .forEach((name, module) -> {
                    motors.put(name + " drive", module.drive_motor_config);
                    motors.put(name + " steer", module.steer_motor_config);
                });
        List<Class<?>> classes = constantsClasses();
        for (Class<?> base : classes) {
            if (classes.contains(base.getSuperclass())) {
                continue; // a per-robot variant, reached through its base class
            }
            Object constants = constantsFor(base, robot);
            for (Field field : constants.getClass().getFields()) {
                String name = base.getSimpleName() + "." + field.getName();
                Object value = field.get(constants);
                if (value instanceof MotorConfig motor) {
                    motors.put(name, motor);
                } else if (value instanceof MotorConfig[] several) {
                    for (int i = 0; i < several.length; i++) {
                        motors.put(name + "[" + i + "]", several[i]);
                    }
                }
            }
        }
        return motors;
    }
}
