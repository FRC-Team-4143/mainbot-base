# Logging, Tunables & Replay

All telemetry goes through **`com.marswars.logging.MwLog`**. `MwLog` is our facade over **AdvantageKit**
(`org.littletonrobotics.junction`) with a **DogLog-compatible API** — so call sites read like DogLog,
but the data goes through AdvantageKit for deterministic log replay.

- **Use `MwLog`. Never `DogLog`, and never raw `Telemetry.log(...)` or `Logger.recordOutput` for
  robot data.** `Telemetry` is only for dashboard widgets such as the `Field2d`.
- **Dashboard buttons are tunables.** WPILib 2027 has no `SmartDashboard`. Publish a button with
  `dashboardButton(...)` in `OI`, which uses `Tunables.publish(...)`. A command sent with
  `Telemetry.log(...)` shows up but can't be pressed.

## Logging values

Build every key off the subsystem/mechanism prefix so logs stay grouped:

```java
// getSubsystemKey() -> "Subsystem/<Name>/"  (e.g. Subsystem/Shooter/)
MwLog.log(getSubsystemKey() + "LaunchCalculator/Hood/Angle", hood_angle, Radians);
MwLog.log(getSubsystemKey() + "IsReady", is_ready_);
MwLog.log(getSubsystemKey() + "State", system_state_);   // enums log fine
```

Overloads (mirror the DogLog signatures): `double`, `double` + `Unit`, `double[]`,
`boolean`, `long`, `String`, `String[]`, any `Enum`, any single WPI struct
(`Pose2d`, `Pose3d`, `ChassisVelocities`, `Rotation2d`, …) and struct arrays
(`SwerveModuleVelocity[]`, `Pose2d[]`, …).

Prefer the unit-typed overload with statically-imported units:

```java
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RadiansPerSecond;
MwLog.log(getSubsystemKey() + "Flywheel/Velocity", velocity, RadiansPerSecond);
```

**You don't log state yourself** — the base `MwSubsystem.update()` already logs
`<key>WantedState` and `<key>State` every tick, and each mechanism logs its own targets/actuals and
motor voltage/current/temp. Only add logs for your own derived values (setpoints, tolerances,
readiness booleans, computed poses).

Keys:
- `getSubsystemKey()` → `Subsystem/<Name>/…` — AdvantageKit outputs (the normal one to use).
- `getLoggingKey()` (inside a mechanism) → the mechanism's own prefix.
- Group related values with compound keys (`"Choreo/…"`, `"LaunchCalculator/Hood/…"`).
- Data that isn't one subsystem's goes in a topic folder: `Robot/` (`LOG_KEY`), `Vision/`, `Game/` for this
  season's field and match data, `Viz/` for 3D model poses.
- Names are PascalCase, with no spaces and no hardware names (`Gyro`, not `Pigeon2`), so layouts survive a
  hardware swap. Don't log what follows from another value. `LogKeysTest` runs the robot and fails on spaces,
  lowercase names, and empty or repeated folders.

## Live tunables

`MwLog.tunable(key, defaultValue, onChange)` publishes a `double` under `/Tuning/<key>` in
NetworkTables and fires the consumer immediately with the default and again on every change. Tunable
changes are captured in the log, so replays behave identically.

```java
MwLog.tunable(getSubsystemKey() + "Hood/kV", CONSTANTS.HOOD_KV, (new_kv) -> hood_kv_ = new_kv);
```

- Polled by `MwLog.periodic()`, which `SubsystemManager` calls at the top of every control loop.
- Tunables **don't persist** — once you settle on a value, copy it back into the `*Constants` class.
- Mechanisms already register tunable PID gains + setpoints under `/Tuning/…` automatically, for the control
  modes with a non-zero gain in constants. To tune a new mode, give it a small gain there first. You rarely need to add tunables for a mechanism's built-in control.

## Timing / profiling

```java
MwLog.time(getSubsystemKey() + "ExpensiveStepMs");
// ... work ...
MwLog.timeEnd(getSubsystemKey() + "ExpensiveStepMs");   // logs elapsed milliseconds
```

## Replay & sim gating

- `MwLog.isReplay()` is true when replaying a log (`AKIT_LOG_PATH` env var set). Use it to skip
  hardware reads and to gate sim-only subsystems:
  ```java
  if (RobotBase.isSimulation() && !MwLog.isReplay()) {
      registerSubsystem(SimulationSubsystem.getInstance());
  }
  ```
- `MwLog.timestampSeconds()` is the deterministic, log-sourced loop time. `SubsystemManager` passes it
  into `update`/`readInputs`/`writeOutputs` as `timestamp` — always use that parameter rather than
  `Timer.getTimestamp()`, or replay diverges.
- `MwLog.init(BuildConstants.class)` is called once by `SubsystemManager`; you don't call it yourself.
- **Replay picks the right robot automatically.** Every log records the robot's name as
  `RobotName` metadata; during replay `RobotIdentity` reads it back, so the matching per-robot
  constants variant loads without any setup (`AKIT_LOG_PATH=logs/foo.wpilogxz ./gradlew simulateJava`
  just works). Setting `ROBOT_NAME` explicitly still overrides it (a warning is printed if it
  disagrees with the log). Logs from before this metadata existed fall back to SimBot — set
  `ROBOT_NAME` manually for those.

## What gets logged without asking

- The robot writes compressed `.wpilogxz` files to the USB drive (`/U/logs`). AdvantageScope opens them
  directly. Phoenix's own `.hoot` data is copied inside: right-click it in AdvantageScope and choose
  **Export Original Log** if CTRE asks for one. Replay output is an uncompressed `.wpilog`.
- `MwLog.enablePowerDistributionLogging(...)` (called in `Robot`) logs the power board's currents.
- `MwLog.hasLoggingFault()` is true while log data is being lost, such as with no USB drive. Use it for a
  pit LED. AdvantageKit shows a Driver Station alert too.

## Viewing

Live NT data and logs are viewed in **AdvantageScope** and **Elastic** (the driver-station dashboard).
`Robot` switches Elastic tabs with `Elastic.selectTab("Autonomous" / "Teleoperated")`.
