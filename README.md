# mainbot-base

Starting point for a Team 4143 (MARS/WARS) robot: **WPILib 2027**, Java 25, Systemcore, and
[MW-Lib](https://github.com/FRC-Team-4143/MW-Lib), our shared framework. It drives, knows where it is on
the field, runs behavior-tree autos and logs everything for replay. Season code gets added on top.

> **Beta.** This is on the WPILib 2027 **beta** and an MW-Lib branch. See
> [Before the season](#before-the-season).

## Start a new robot

1. On GitHub: **Use this template → Create a new repository**, then clone it.
2. Install **WPILib 2027.1.0-beta** (it includes Java 25).
3. `./gradlew build` compiles, tests and formats. `./gradlew simulateJava` runs it on your computer.
4. Change what is different about your robot:

| What | Where |
| --- | --- |
| Team number | `.wpilib/wpilib_preferences.json` |
| Robot names | `RobotConstants.Robot` |
| Swerve CAN IDs, gear ratios, gains | `subsystems/swerve/SwerveConstants.java`, plus one small subclass per robot that differs |
| This season's field and symmetry | `field/FieldConstants.java` |
| Project name shown in Arbor | `src/main/deploy/autos/bt_project.json` |

5. On a real robot, set its name once. In utility mode, type it into `Config/RobotName` on the dashboard,
   press **Burn RobotName**, and restart the code. Until then the code assumes `ALPHA_BOT`.

## What's here

| Part | What it does |
| --- | --- |
| `RobotContainer` | The robot state machine: `IDLE`, `DRIVE`, `BRAKE`, `AUTO`, `MAINTENANCE`. The only place that coordinates subsystems |
| `OI` | Buttons and dashboard buttons. Sticks drive, X crosses the wheels, right stick click toggles field centric |
| `subsystems/swerve` | Wires controller, pose and constants into MW-Lib's swerve |
| `subsystems/localization` | Field pose from wheel odometry and AprilTag vision |
| `autos/bt`, `deploy/autos` | Behavior-tree autos in XML. See [their README](src/main/deploy/autos/README.md) |
| `field/FieldConstants` | The field, its tags and the coordinate frame |

[CLAUDE.md](CLAUDE.md) has the code rules, for people as well as for Claude.

## Everyday commands

| Command | What it does |
| --- | --- |
| `./gradlew build` | Compile, test, format |
| `./gradlew deploy` | Put the code on the robot |
| `./gradlew simulateJava` | Run in simulation |
| `./gradlew checkAutos` | Check every auto will load |
| `./gradlew test -PupdateNodeSpec` | Rewrite the auto node list after adding a node |
| `AKIT_LOG_PATH=<log> ./gradlew simulateJava` | Replay a match log |
| `./gradlew build -PmwlibLocal` | Use the MW-Lib checkout in `../MW-Lib` (change the folder with `-PmwlibPath=...`) |

## Before the season

- [ ] MW-Lib: set `mwlibVersion` in `build.gradle` to a release tag.
- [ ] Choreo: when it has a WPILib 2027 beta (or final) vendordep, add it and delete the two
      temporary ChoreoLib lines in `build.gradle`.
- [ ] Field coordinates: WPILib 2027 measures from the **centre** of the field with +X toward blue. This
      project still measures from the **blue corner**, because Choreo's paths do. Pick one frame for the
      season and set it in `FieldConstants`.
- [ ] `FieldConstants.FIELD` and `SYMMETRY`: change to the new field at kickoff.
- [ ] `layouts/elastic-layout.json` is from 2026. Rebuild it: `Field` and `Selected Auto Path` moved from
      `/SmartDashboard/` to `/Telemetry/`, and robot values to `/AdvantageKit/RealOutputs/`.
