---
name: systemcore-robot-codebase
description: 'Architecture, conventions, APIs, build/test commands, and current status of this WPILib 2027 SystemCore command3 robot codebase; use before changing, reviewing, or extending any code in this repository.'
---

# SystemCore robot codebase (WPILib 2027, command v3)

A Java robot framework for the WPILib 2027 **SystemCore** controller, built around **Commands v3
("command3")** with an FTC-style **opmode** layer. Team code lives in package `first`.

> Keep this file current. After any code change that alters architecture, public APIs, conventions,
> or project status, update the relevant section below (especially **Current status**).

## Toolchain and commands

| Item | Value |
|---|---|
| Build/test (run after every code change) | `./gradlew test --offline` |
| Java | 25 (toolchain in `~/.wpilib/2027_alpha7/jdk`) |
| GradleRIO / WPILib | `2027.0.0-alpha-8` |
| REVLib | `2027.0.0-alpha-9` (`com.revrobotics.spark.A301`) |
| Main class | `first.Main` → `RobotBase.startRobot(first.robot.Robot::new)` |

- Avoid `./gradlew dependencies` (it can hang).
- Intentional stack traces (`IllegalStateException: boom`) in test output come from tests that
  verify exception isolation; they're expected. Judge by `BUILD SUCCESSFUL` and
  `build/test-results/test/*.xml`.
- WPILib API sources for lookup: `~/.wpilib/2027_alpha7/maven/org/wpilib/<area>/<artifact>-java/2027.0.0-alpha-8/*-sources.jar`
  (e.g. `wpilibj`, `wpimath`, `drivers`, `telemetry`, `epilogue`; commands v3 is at
  `commandsv3-java/2027.0.0-alpha-8/` with no parent dir). Unzip into `/tmp/<dir>` to read; delete afterward.
  REVLib: inspect the jar in `~/.gradle/caches/modules-2/files-2.1/com.revrobotics.frc/REVLib-java/` with `javap`.

## Package layout (`src/main/java/first`)

```
Main.java                         entry point (do not add logic)
robot/
  Robot.java                      @Logged OpModeRobot; owns modules, driver, imu, drivetrain, localizer
                                  (createLocalizer()); loop: localizer.update → Scheduler.run → Epilogue.update → modules.log
  ExampleTeleop.java              EnhancedOpMode teleop (bindings in init, default cmd in onStart, RumbleAlertUtility)
  ExampleAuto.java                stub autonomous
  constants/Constants.java        singleton Constants.getInstance(); config records built via Configurator lambdas
  constants/configurations/       DriverConfig, IMUConfig, MecanumConfig, PinpointConfig, OctoQuadConfig,
                                  TwoDeadWheelConfig, MecanumOdometryConfig
  mechanisms/Drivetrain.java      mecanum Module + Stoppable; commands via runRepeatedly; field-centric yaw from an IMU (resetYaw/getYaw)
  modules/Module.java             interface Module extends command3 Mechanism { default void log(TelemetryTable) }
  modules/ModuleManager.java      register/log (Modules/<name>)/stopAll/getModule; isolates throwing modules
  modules/Stoppable.java          temporary, repeatable safe-stop (≠ AutoCloseable, which is permanent)
  localization/                   IMU (getYaw/resetYaw; IMU.create(IMUConfig, localizer), of, lazy), Localizer +
                                  Pinpoint/OctoQuad/TwoDeadWheel/Mecanum localizers,
                                  OdometryPodResolution, VelocityEstimator (package-private)
  opmodes/EnhancedOpMode.java     PeriodicOpMode with pluggable OpModeUtility lifecycle
  opmodes/utilities/              OpModeUtility, ClockUtility, LoopProfiler, StatusUtility, RumbleAlertUtility
util/
  a301/                           A301Builder, A301Mecanum (static wheelSpeeds/maxPowerScaling, testable), Direction
  config/                         Configuration/Configurator + vars (Var, Val, Validator, …); has own LICENSE/README
  context/OpModeContext.java      record(robot, opMode): period(), robot(Class), utility(Class), requireUtility
  octoquad/OctoQuad.java          WPILib-I2C port of DigitalChickenLabs OctoQuadFWv3 (MIT header must stay)
```

## Core architecture

### Robot loop (`Robot.robotPeriodic`)
1. `localizer.update()` — before commands so they see this loop's pose.
2. `Scheduler.getDefault().run()` — command3 scheduler lives in `Robot`.
3. `Epilogue.update(this)` — logs `@Logged` fields/getters under `/Robot/...`.
4. `modules.log()` — computed values under `Modules/<name>`.

`disabledInit()` calls `modules.stopAll()`. On disable, `OpModeRobot` ends the current
opmode **before** `disabledInit`. Period is `super(0.01)`; read it via `robot.getPeriod()` /
`OpModeContext.period()`.

### Hardware ownership (in `Robot`; there is no `RobotContainer`)
`Robot` holds the **mechanisms and controllers** as public final fields; opmodes take `Robot` in
their constructor and use e.g. `robot.drivetrain`, `robot.driver`. Bindings and default commands belong in
opmodes (command3 scopes them to the opmode's lifetime). Choose odometry hardware by editing
`createLocalizer()` (currently `MecanumLocalizer`; others are commented alternatives).
`IMU.create(Constants.imu, () -> this.localizer)` picks the field-centric yaw source (`IMUConfig.Source`):
`ONBOARD` (default) or `LOCALIZER` (lazy, because the localizer is built after the drivetrain). Field order: `imu` → `drivetrain` → `localizer`.

### Opmodes (`EnhancedOpMode`)
- Subclass with a public `(Robot robot)` constructor passing to `super`; annotate `@Teleop` / `@Autonomous`.
- Hooks: `init()` (abstract), `initLoop`, `onStart`, `loop`, `onEnd`, `onClose`. Framework methods are `final`.
- Registered by default: `LoopProfiler` (`profiler`, PRIORITY_FIRST), `ClockUtility` (`clock`), `StatusUtility` (PRIORITY_LAST).
- `register(utility)`, `getUtility(Class)`, `getContext()`, `setLoggingEnabled`.

### OpModeUtility lifecycle
`onRegister(OpModeContext)` → `disabledPeriodic` → `start` → per loop `prePeriodic` / opmode code /
`postPeriodic` → `log(TelemetryTable)` (every loop, table `Utilities/<name()>`) → `end` → `close`.
Ascending `priority()` for onRegister/start/disabledPeriodic/prePeriodic/log; descending for
postPeriodic/end/close. Exceptions in `log` disable that utility's logging rather than crashing.
`ClockUtility`: `getTime`, `getTimeSinceSelected`, `getTimestamp`, `hasElapsed`, `since`, `getDt`,
avg/min/max dt.

### Logging (Epilogue + WPILib telemetry)
- Use `@Logged` on classes/fields/getters, `@NotLogged` to exclude, `@Logged(name=...)` to rename.
  Paths look like `/Robot/drivetrain/action`.
- Use `Module.log(TelemetryTable)` / `OpModeUtility.log` for **computed** values (e.g. `Pose2d` via `Pose2d.struct`).
- Gotcha: a field-initializer lambda referencing a constructor-assigned final field fails to compile;
  assign such fields (e.g. `Drivetrain.idle`) in the constructor.

### Localization
- `Localizer extends Module`: `update()`, `getPose()`, `getRobotRelativeVelocity()`,
  `getFieldRelativeVelocity()`, `setPose`, `setHeading`, `isHealthy()`, `getStatus()`, `resetPose(Pose2d)` command,
  and `createIMU()` — an `IMU` over the pose heading whose `resetYaw()` zeroes the heading (changes the field pose).
- `Drivetrain` depends only on the `IMU` interface; teleop Start runs `drivetrain.resetYaw()`.
- `A301Mecanum` uses FTC conventions (strafe +right, rotation/angle CW+); `Drivetrain` negates the CCW heading
  before `driveFieldCentric`.
- WPILib alpha-8 constants are `Rotation2d.ZERO` (not `kZero`).
- WPILib conventions everywhere: meters, radians, +x forward, +y left, CCW positive.
- Implementations: `PinpointLocalizer` (WPILib `GoBildaPinpoint`), `OctoQuadLocalizer` (on-device localizer,
  CRC-checked bulk read), `TwoDeadWheelLocalizer` (DIO `Encoder` + `OnboardIMU` → `TwoDeadWheelOdometry`),
  `MecanumLocalizer` (A301 encoders via `Drivetrain.getWheelPositions()` → `MecanumDriveOdometry`).
  Faulty reads keep the last good pose.
- **All pod resolutions use `OdometryPodResolution`** (quadrature counts per meter):
  `GOBILDA_SWINGARM`, `GOBILDA_FOUR_BAR`, `ofTicksPerMeter(x)`, `fromWheel(diameterM, countsPerRev)`,
  `fromPinpoint(pod)`. Never hard-code tick constants elsewhere.
- Testable constructors take suppliers (`DoubleSupplier`, `Supplier<Rotation2d>`, clock); `OctoQuad`
  takes an `OctoQuad.Bus` (returns true on **success**; WPILib `I2C` returns true on **abort**).

## Conventions
- Keep top-level files (`Robot`, opmodes, mechanisms) short and declarative: wiring, bindings, and commands only.
  Put reusable logic in factories (`IMU.create`), utilities (`opmodes/utilities`), or helpers in `util/`.
- Config: each hardware config is a `record` with a static `configure(Configurator<Settings>)` that
  `requireNonNull`s every field with "`<field> was not explicitly configured`"; `Settings` has public
  boxed fields and a private constructor. Add new constants to `Constants` this way.
- Mechanisms implement `Module` (and `Stoppable` if they actuate), are registered with
  `modules.register(...)` in `Robot`, expose commands built with `run`/`runRepeatedly(...).named(...)`.
- Prefer WPILib types/units; report device problems with `DriverStationErrors.reportWarning`, not exceptions in the loop.
- Comments only where clarification is needed; keep third-party license headers.
- Tests (JUnit 5): `HAL.initialize()`, `TelemetryRegistry.registerBackend(path, new MockTelemetryBackend())`;
  read strings with `getLastAction(path)`. With `DriverStationSim`, call `setDsAttached`/`setEnabled` then
  `notifyNewData()`. Commands scheduled while disabled are rejected unless the mechanism allows it.

## Current status (update me)
_Last updated: 2026-11-28_

Done:
- OpModeUtility framework, EnhancedOpMode, OpModeContext, ClockUtility, LoopProfiler (as utility), StatusUtility.
- Module system stripped to logging; ModuleManager with `stopAll`; `Stoppable`. (`RobotContainer` was removed; its contents live in `Robot`.)
- Epilogue logging wired through `Robot` → `Drivetrain`.
- Localization: `Localizer` + 4 implementations, OctoQuad driver port, config records, `OdometryPodResolution` refactor.
- `A301Mecanum` max-power scaling fixed (previously had no effect) + `A301MecanumTest`.
- IMU mount orientation lives only in `IMUConfig` (`Constants.imu.mountOrientation()`); localizer factories take it as a parameter.
- `IMU` interface + `IMUConfig`; `Drivetrain` takes an `IMU` (onboard by default, or `localizer.createIMU()`).
- Tests: config, vars, ModuleManager, EnhancedOpMode, RobotLogging, OctoQuad, odometry localizers, pod resolution. All passing.

Open / caveats:
- IMU work and the `RobotContainer` → `Robot` merge are uncommitted (last commit `df9309c`).
- `MecanumLocalizer`/`TwoDeadWheelLocalizer` construct their own `OnboardIMU` (separate yaw zero from `Robot.imu`).
- All odometry values in `Constants` are **placeholders** (offsets, ports, DIO channels, wheel geometry, gear ratio).
- Unverified: A301 `getRelativeEncoderPosition()` units (assumed rotations); OctoQuad velocity frame (assumed field-relative).
- Nothing tested on real hardware, including the field-centric sign (`Drivetrain` negates CCW yaw for `A301Mecanum`).
- `ExampleAuto` is a stub.

Recommended next steps: commit; a field-relative velocity drive command (`ChassisVelocities`) for
path following; tune odometry on hardware; robot/commands interface polish; path following (PathPlanner/Choreo-style) on top of `Localizer`. Pedro Pathing port was deprioritized.
