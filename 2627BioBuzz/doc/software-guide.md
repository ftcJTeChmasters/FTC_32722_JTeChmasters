# BIOBUZZ Software Guide

This guide is for new team members and for developers working deeper in the
FTC Robot Controller code. It describes the code currently in this repository;
some mechanisms and autonomous features depend on hardware or configuration
that is not enabled by default.

## Contents

- [1. The basics](#1-the-basics)
- [2. Build and deploy](#2-build-and-deploy)
- [3. Project map](#3-project-map)
- [4. Hardware configuration](#4-hardware-configuration)
- [5. Runtime architecture](#5-runtime-architecture)
- [6. OpModes and robot behavior](#6-opmodes-and-robot-behavior)
- [7. Drive modes, odometry, and field coordinates](#7-drive-modes-odometry-and-field-coordinates)
- [8. Safety, faults, and telemetry](#8-safety-faults-and-telemetry)
- [9. Making and validating changes](#9-making-and-validating-changes)
- [10. Troubleshooting](#10-troubleshooting)
- [11. Reference links](#11-reference-links)

## 1. The basics

FTC (FIRST Tech Challenge) robot code runs as an Android app on the Robot
Controller device, usually a Control Hub. The Driver Station connects to that
robot and lets the team select and start an **OpMode**. An OpMode is one
specific operating program: for example, driver-controlled **TeleOp**,
**Autonomous**, or a sensor test.

This repository is an Android Studio / Gradle project. The FTC SDK provides
the app framework, hardware APIs, Driver Station connection, and vision
libraries. Team-specific Java code lives in the `TeamCode` module. Code that
uses a device asks the SDK for the matching device from the active
`hardwareMap`; the name and device type must match the Robot Configuration
created on the Control Hub.

Before making a change:

1. Read the relevant OpMode and subsystem before changing code.
2. Check the hardware names in `HardwareNames` against the Robot Configuration.
3. Use a secured robot for first motor, servo, and drive tests.
4. Change one tuning variable at a time and record the result.
5. Test the actual selected OpMode and drive mode; compiling alone cannot
   validate wiring, directions, or field calibration.

For the gamepad layout, operating controls, and coordinate convention, see
[`driverinfo.md`](../driverinfo.md).

For complete field layout coordinates, game element positions, loading zones, and autonomous start poses, see
[`field-reference.md`](field-reference.md).

## 2. Build and deploy

### Requirements

- Android Studio **Narwhal 3 Feature Drop or later** is specified by the FTC
  SDK README in this repository.
- Java sources use Java 8 language compatibility, as configured in
  [`build.common.gradle`](../build.common.gradle).
- The root Gradle wrapper is the project build entry point. Use the wrapper
  rather than installing a different Gradle version globally.

### Open and build

1. Clone or download this repository (not the upstream SDK repository).
2. Open the repository root in Android Studio and allow Gradle sync to finish.
3. Build the TeamCode app from a terminal:

   ```powershell
   .\gradlew.bat :TeamCode:assembleDebug
   ```

   On macOS/Linux, the equivalent wrapper command is `./gradlew
   :TeamCode:assembleDebug`.

The app's dependencies are defined in
[`build.dependencies.gradle`](../build.dependencies.gradle); the current
FTC SDK dependencies are version `12.0.0`. Team-specific Android
configuration is in [`TeamCode/build.gradle`](../TeamCode/build.gradle).

For deployment, select the FTC Robot Controller run configuration in Android
Studio and connect the Control Hub as required by the FTC SDK workflow. After
installation, use the Driver Station to select the OpMode and press Init,
then Start. Always verify that the displayed OpMode is the intended one.

## 3. Project map

```text
.
├── FtcRobotController/    FTC Robot Controller app and SDK integration
├── TeamCode/
│   └── src/main/java/org/firstinspires/ftc/teamcode/
│       ├── config/        Hardware names and tunable robot constants
│       ├── opmodes/       Registered TeleOp and Autonomous entry points
│       ├── robot/         Hardware aggregate, subsystems, odometry, debug UI
│       │   └── control/   Stateless drivetrain safety helpers
│       └── util/          Shared safety, timing, PID, motor, button helpers
├── doc/                   Team documentation and media
├── gradle/                Gradle wrapper files
└── README.md              SDK getting-started text and release notes
```

### Main files and ownership

| Area | Responsibility |
| --- | --- |
| [`HardwareNames.java`](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/config/HardwareNames.java) | Exact Robot Configuration device names and device roles. |
| [`RobotConstants.java`](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/config/RobotConstants.java) | Drive and odometry tuning, traction calibration, feature flags, robot dimensions, field poses, fault thresholds, and E-stop options. |
| [`VirtualWallConfig.java`](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/config/VirtualWallConfig.java) | Field-coordinate lines and polygons used by virtual walls and playback. |
| [`RobotHardware.java`](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/RobotHardware.java) | Creates subsystems and calls each subsystem's update once per cycle. |
| [`DriveTrain.java`](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/DriveTrain.java) | Mecanum motor control, ramping, fault reporting, and waypoint drive logic. |
| [`Intake.java`](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Intake.java) | Intake state machine, jam recovery, and fault reporting. |
| [`FlyWheel.java`](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/FlyWheel.java) | Flywheel velocity PID control and fault/E-stop handling. |
| [`BallLaunchSequence.java`](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/BallLaunchSequence.java) | Nonblocking TeleOp launch sequence: validate ball and pose, align, aim, spin up, and feed. |
| [`Aimer.java`](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/subsystems/Aimer.java) | Servo position selection and color-based ball-size detection. |
| [`TwoWheelOdometry.java`](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/odometry/TwoWheelOdometry.java) | Pose estimate from two encoder pods and the Control Hub IMU. |
| [`RobotMonitor.java`](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/debug/RobotMonitor.java) | Shared OpMode initialization, E-stop polling, and Driver Station telemetry. |
| [`TelemetryServer.java`](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/debug/TelemetryServer.java) | Optional live JSON telemetry server used by development tools. |
| [`MatchRecorder.java`](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/debug/MatchRecorder.java) | Bounded, asynchronous per-OpMode JSONL match recording. |
| [`MatchPlaybackServer.java`](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/debug/MatchPlaybackServer.java) | Read-only CORS-enabled listing and download service for completed recordings. |
| [`match-viewer.html`](../match-viewer.html) | Standalone offline-capable match viewer. |

## 4. Hardware configuration

Device strings in `HardwareNames` must match the configured names exactly,
including capitalization. A missing or wrongly typed hardware device normally
causes initialization to fail when `hardwareMap.get(...)` runs.

### Devices used by the robot

The drivetrain is four-wheel mecanum. `RobotHardware.init()` maps the drive,
intake, flywheel, aimer, and feeder hardware for team OpModes:

| Robot Configuration name | Expected type | Purpose |
| --- | --- | --- |
| `FrontLeftDriveMotor` | DC motor | Front-left mecanum wheel. |
| `FrontRightDriveMotor` | DC motor | Front-right mecanum wheel. |
| `BackLeftDriveMotor` | DC motor | Back-left mecanum wheel. |
| `BackRightDriveMotor` | DC motor | Back-right mecanum wheel. |
| `IntakeMotor` | DC motor | Intake mechanism. |
| `FlyWheelMotor` | DC motor | Flywheel. |
| `AimerServo` | Servo | Ball guide / aimer position. |
| `ColorSensor` | Color sensor | Ball color and approximate size detection. |
| `BallPusherServo` | Servo | Ball feeder pusher. |
| `EarlyStopperServo` | Servo | Ball feeder stopper. |

The Control Hub voltage sensor is read when available. Team code reads the
default hub IMU name `imu` when odometry is enabled.

### Additional devices for odometry

Set `ODOMETRY_INSTALLED` to `true` only when both tracking pods and the IMU are
configured and physically checked. Mecanum is the only supported drivetrain.

| Robot Configuration name | Purpose |
| --- | --- |
| `OdoForward` | Forward-aligned odometry encoder pod. |
| `OdoStrafe` | Strafe-aligned odometry encoder pod. |
| `imu` | Control Hub built-in IMU. |

The mecanum motor direction booleans and IMU mounting orientation are also in
`RobotConstants`. Direction flags must be verified on the assembled robot.
`MECANUM_MOTORS_HAVE_ENCODERS` is true because the four drive encoders are
connected; verify all four on blocks before enabling traction control. The two
tracking pods remain separate from the drive-motor encoders.

Use [`HardwareNames.java`](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/config/HardwareNames.java)
and [`RobotConstants.java`](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/config/RobotConstants.java)
as the authoritative sources. Do not copy port or hub assignments from an old
comment: those assignments depend on the physical wiring and active Robot
Configuration.

### Configuration and calibration checklist

1. Confirm each configured device's type and name.
2. With wheels lifted, test each motor direction at low power and confirm
   neutral power brakes as intended.
3. Set and test the servo endpoints without binding the mechanism.
4. Compare color sensor readings under actual lighting; tune hue,
   saturation, and value thresholds if needed.
5. For odometry, set pod wheel diameter, ticks per revolution, direction signs,
   pod offsets, and IMU orientation from measured hardware.
6. Calibrate the effective mecanum wheel diameter, drive ticks per output
   revolution, and wheel-center spacing before relying on traction-control
   thresholds. The current 7.65 cm diameter is a nominal starting value.
7. Enable odometry only after its hardware and direction/scale are validated.

## 5. Runtime architecture

### OpMode lifecycle

Most team modes use `LinearOpMode`. Their lifecycle is broadly:

1. **Initialize:** map devices, create subsystems, clear stale safety state,
   and show a waiting status.
2. **Wait:** `waitForStart()` leaves hardware initialized while the Driver
   Station operator prepares the match.
3. **Run:** while active, read controls or perform the autonomous step, update
   subsystem state, and publish telemetry.
4. **Stop:** stop motors and mark telemetry as stopped when the OpMode exits.

`DriverControlled` is the shared TeleOp behavior. The alliance-specific
`TeleOp...` launcher classes select alliance and starting position, initialize
odometry from the matching `RobotConstants` pose, then delegate to that
implementation. Generic `DriverControlled` has no configured start pose. The
actual controls are documented in
[`driverinfo.md`](../driverinfo.md).

### One-loop update path

The normal TeleOp loop works roughly like this:

```text
DriverControlled loop
  ├─ update ButtonUtils edge state
  ├─ poll global E-stop gestures
  ├─ if not globally stopped: apply drive and mechanism inputs
  └─ RobotMonitor.update()
       ├─ RobotHardware.updateAll()
       │    ├─ Aimer.update()
       │    ├─ DriveTrain.update()
       │    ├─ FlyWheel.update()
       │    └─ Intake.update()
       ├─ publish motor errors and E-stop state
       ├─ enqueue one match sample without disk I/O on the OpMode thread
       └─ render Driver Station telemetry
```

Keep subsystem `update()` methods non-blocking and call them regularly. Time
delays inside a loop can prevent timely input, safety, and control updates.
Use the existing non-blocking wait helper for timed autonomous intervals.

### Subsystem responsibilities

- **DriveTrain:** receives target motor powers; applies the field-coordinate
  virtual-wall limiter, speed scaling, acceleration/deceleration ramping,
  traction scaling, braking, and fault detection. The wall limiter preserves
  tangent/away translation; traction control uniformly scales all wheel
  powers. In mecanum mode it also updates odometry and can execute waypoint
  commands.
- **Intake:** transitions among `STOPPED`, `IDLE`, `NORMAL`, `SUPER`, and
  `REVERSE`. It detects stalls/jams, tries automatic recovery, and may latch
  an E-stop if recovery or motor checks fail.
- **FlyWheel:** compares measured encoder velocity to a target, calculates
  output with the shared PID controller, and reports faults. The target and
  PIDF gains are in `RobotConstants` unless adjusted by the live tuner.
- **Aimer:** reads RGB, converts it to HSV, classifies configured colors, and
  optionally selects a servo target. `BallLaunchSequence` handles a recognized
  opponent-colored large ball with a configurable low-speed ejection; color
  sensing is not proof that the ball was physically expelled.

### Intake state machine

When enabled, the intake state machine uses `IDLE`, `NORMAL`, `SUPER`,
`REVERSE`, and `STOPPED`. In `IDLE` it applies a small configured holding
power and watches encoder speed; activity moves it to `NORMAL`. A detected
low-speed stall starts a reverse recovery, then the code retries at `SUPER`
power. If the retry still stalls, the intake stops and can latch its automatic
E-stop. State timing and speed thresholds live in `RobotConstants`;
`triggerReverse()` is the driver's manual short reverse action. Check the
actual mechanism before increasing power or changing recovery timings.

### Shared utilities

| Class | Purpose and contract |
| --- | --- |
| [`ButtonUtils.java`](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/ButtonUtils.java) | Converts a gamepad into one-shot button presses. Call `update()` once each loop before checking `pressed()`; held inputs otherwise report only once until released. |
| [`EmergencyStop.java`](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/EmergencyStop.java) | Stores global and per-subsystem stop latches and the configured hold gestures. |
| [`MotorFaultDetector.java`](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/MotorFaultDetector.java) | Samples a motor's power, position, speed, current (when supported), and optional PID status to classify faults. |
| [`MotorError.java`](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/MotorError.java) | Shared fault types, severity levels, and immutable diagnostic reports. |
| [`MotorErrorTracker.java`](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/MotorErrorTracker.java) | Registers fault sources and provides the aggregate active motor errors used by telemetry. |
| [`MotorUtils.java`](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/MotorUtils.java) | Gets encoder velocity in ticks/second (built-in for `DcMotorEx`; position-delta estimate otherwise) and resets its per-motor samples. |
| [`PIDController.java`](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/PIDController.java) | Bounded PIDF controller with output saturation tracking, optional continuous input, derivative on measurement, and integral limiting. |
| [`NonBlockingWait.java`](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/util/NonBlockingWait.java) | Pollable timer for autonomous steps. `isDone()` returns true once per started interval; it does not sleep or stop the OpMode loop. |

`FlyWheel` uses `PIDController.calculate(targetSpeed, measuredSpeed)` with
velocity in encoder ticks per second. PID output is bounded and status is fed
to the motor fault detector. The controller's feedforward term is `kF *
target` unless a custom velocity feedforward is configured. For tuning,
change one gain at a time, watch target and measured speed, and keep the
mechanism secured.

## 6. OpModes and robot behavior

OpModes are registered with FTC annotations such as `@TeleOp` and
`@Autonomous`. The annotation's `name` is the entry shown to the driver on the
Driver Station. Each launcher should be small; share common behavior in a base
class rather than copying the complete control loop.

### TeleOp modes

- **Driver Controlled:** shared implementation in
  `opmodes/teleop/DriverControlled.java`.
- **TeleOp - Blue/Red Start Pos 1/2/3/Unk:** thin launchers extending
  `TeleOpLauncher`; they set the alliance color and position label, then use
  the shared driver logic.
- **Testing:** a separate test OpMode; read it before enabling or using it.

Standard TeleOp always uses the four-wheel mecanum drive.
![Circle button](media/button-circle.svg) cancels the
active launch sequence or drive assist; it does not reset odometry. There is
no normal TeleOp pose-reset control.

### Autonomous modes

- **Auto - Blue/Red Start Pos 1/2/3/Unk:** launchers extending
  `AutoLauncher`. The base routine sets the configured robot-center pose,
  attempts the launch sequence, then drives to the alliance park target. It
  does not visit the hive and flower staging poses.
- **Auto Leave:** a simple timed routine that drives forward at configured
  low power, waits, then reverses for the same duration. It does not use
  odometry to stop at a field coordinate.
- **Vision Op Mode:** initializes an AprilTag processor and reports the
  detection count; it is a vision demonstration, not a field-driving routine.

**Readiness note:** `AutoLauncher` requires
`ODOMETRY_INSTALLED = true`, valid two-wheel odometry/IMU calibration, and a
safe route to the configured alliance park target. It attempts the nonblocking
launch sequence first and continues to park after a launch-sequence failure;
the launch positions themselves must be configured before scoring can occur.
`Auto Leave` uses timed mecanum commands and does not use odometry. Targets,
obstacle estimates, and PID values still require validation on the actual
field.

## 7. Drive, odometry, and field coordinates

### Mecanum drive

The four wheel powers are calculated from forward, strafe, and
turn inputs, normalized to avoid exceeding motor power bounds, scaled by the
selected speed multiplier, and ramped in `DriveTrain.update()`. Verify wheel
and turn directions with the robot lifted before the first test.

Acceleration, deceleration, wheel reverse flags, and drive fault thresholds
are in `RobotConstants`. `setSpeedMultiplier()` affects subsequent target
powers; the driver fast/slow buttons select 1.0 and 0.5 respectively.

### Odometry and coordinate frames

`TwoWheelOdometry` uses a forward encoder pod, a strafe encoder pod, and IMU
yaw. It converts encoder deltas to centimeters, compensates for configured pod
mount offsets during turns, and integrates displacement into the field pose.
`resetPose()` resets the estimate to `(0, 0, 0°)`; it does not physically move
the robot or establish its field starting location.

`TwoWheelOdometry` exposes field velocity and latches its reliability warning
after a non-finite or implausible sample. Virtual walls and traction
calculations are inactive while odometry is unreliable; the Driver Station
shows the status. This sample check cannot detect a consistently wrong start
pose or slow calibration drift.

### Virtual walls and traction control

`VirtualWallConfig` is the single source for the field perimeter lines, HIVE
support rectangles, and polygonal FLOWER approximations. The wall limiter
accounts for the oriented 42 by 44 cm chassis footprint and configured
clearance. Its braking envelope uses speed, reaction time, turn-rate, and
deceleration constants in `RobotConstants`. Keep-out checks constrain only
motion toward a zone; tangential motion and motion away remain available.

Odometry status has three states exposed via `DriveTrain.getOdometryState()`:

- `OK`: sensors and absolute `(X, Y)` pose are valid.
- `POSE_INVALID` (`REL_ONLY`): IMU and pods report valid data, but `(X, Y)` is
  uncertain (translation jump, frozen pods, inconclusive corner check, or
  `StartPosition.UNKNOWN` in `TeleOpLauncher`). Auto-drive, auto-park, Garden
  approach, launch-pose navigation, virtual walls, and
  ![L3 stick button](media/button-l3.svg) position hold are blocked
  (`Nav: BLOCKED (POSE_INVALID)`). Field-relative drive,
  ![R3 stick button](media/button-r3.svg) heading
  mode, traction control, manual driving, intake, flywheel/aimer, and
  stationary launches stay available.
- `ODO_FAULT`: sensor/IMU data is missing or invalid, or hardware bypass is on.

Heading reliability (`TwoWheelOdometry.isHeadingReliable()`) is tracked
separately from absolute `(X, Y)` validity, normalized to `[0, 360)` degrees
(`0° = +X Blue`, `90° = +Y far`, `180° = -X Red`, `270° = -Y audience`, CCW+).
Transient IMU/pod/timing faults auto-recover after `5` consecutive valid samples
into `POSE_INVALID (REL)`. `DriveTrain` also detects frozen pods (`600 ms` of
wheel/IMU motion with unchanged pod ticks), applies brownout scaling (`< 10.5 V`
→ `70%`, recovers at `>= 11.2 V`), soft current throttling (`>= 6.5 A` → `75%`),
and disables traction control on drive-encoder faults. `FlyWheel` runs one
bounded reverse pulse before stall auto E-stop and resets PID windup on
sustained saturation. `Intake` runs up to `2` reverse/super recovery cycles with
a pre-stall current trigger (`>= 6.5 A`). `Aimer` guards color-sensor reads and
flags glare (`R,G,B >= 254`, `400 ms`).

In shared TeleOp, hold ![Hold Square button](media/button-square-hold.svg) for
`GAMEPAD_SECOND_FUNCTION_HOLD_MS` (default 1000 ms) to toggle the global
odometry-functions bypass. Bypass leaves `POSE_INVALID` untouched so a drifted
pose is not reported as faulty hardware. Hold again to restore assists;
field-relative drive, heading mode, position hold, and traction control remain
deselected until re-enabled. Holding
![Hold Triangle button](media/button-triangle-hold.svg) for the same duration
toggles traction control. Traction control uses pod/IMU velocities
(`areSensorsReliable()`), so it stays usable in `POSE_INVALID`. Its four-wheel
encoder comparison uses 529.2 ticks/revolution, 28.8 cm wheelbase, 34.699097 cm
track width, and nominal 7.65 cm effective wheel diameter.

Hold ![Hold Cross button](media/button-cross-hold.svg) for the configured
`GAMEPAD_SECOND_FUNCTION_HOLD_MS` duration (default 1000 ms), with sticks released,
no E-stop, bypass off, and no active launch or auto-drive, to run a bounded
two-axis corner check (low power, current/stall/delta/drift/timeout stops,
outside virtual walls and traction control) and reset the pose to the alliance park corner
(`BLUE_PARK_CORNER_RESET_POSE`: `(161.88, -160.88, 180°)` /
`RED_PARK_CORNER_RESET_POSE`: `(-161.88, 160.88, 0°)`). `POSE_INVALID` is
cleared only when both axes pass cleanly; otherwise status stays
`POSE_INVALID (REL)`. ![Circle button](media/button-circle.svg), stick input,
or E-stop cancels without
overwriting the pose.

Holding ![Hold Circle button](media/button-circle-hold.svg) for the same configured duration
marks the current absolute pose `POSE_INVALID (REL)`, blocking absolute
navigation until a clean ![Hold Cross button](media/button-cross-hold.svg)
corner check verifies and resets it.

### Match recording and playback

`RobotMonitor` starts one recorder for each active OpMode run. The OpMode
thread captures a compact immutable snapshot and offers it to a bounded queue;
a daemon writer serializes JSON and writes to the app-private
`match-recordings` directory. When an OpMode stops normally, the writer drains
the queue and finalizes a `.jsonl` file. If the queue fills, dropped-record
counts are included in the file and reported to Driver Station. The current
implementation does not merge autonomous and TeleOp runs into one combined
match file. A Robot Controller crash or Control Hub power loss can interrupt
the writer and leave an incomplete temporary file.

`MatchPlaybackServer` is a separate read-only HTTP service on port 8001 with
CORS enabled for the local viewer. It lists and sends completed files only;
the existing `TelemetryServer` on port 8000 also has writable diagnostic
endpoints and is not the read-only playback service. Use
[`match-viewer.html`](../match-viewer.html) to connect, load, play, graph,
download, or open a local recording.

For competition, the official BIOBUZZ manual rule E301 restricts team-set-up
2.4/5 GHz wireless communications. It does not publish an allowed TCP-port
list. Unless the event/FTA authorizes use, set
`DISABLE_TELEMETRY = true` and `DISABLE_MATCH_PLAYBACK_SERVER = true` and
do not connect a laptop to the robot network. See the [driver guide](../driverinfo.md)
for the manual reference and viewer instructions.

Field convention used by `RobotConstants`:

- Origin: field center.
- `+X`: toward the Blue alliance wall; `-X`: toward the Red alliance wall.
- `+Y`: toward the far wall; `-Y`: toward the audience wall.
- Heading: `0°` along `+X`; positive counter-clockwise.
- Units: centimeters for positions and degrees for headings in waypoint arrays.
- Robot poses identify the chassis center; the chassis is 42 cm long and 44 cm
  wide. Heading `0°` points along `+X`, `90°` along `+Y`, `180°` along `-X`,
  and `270°` along `-Y`.

`AutoLauncher` initializes odometry from the configured center pose. Blue
starts touch the Blue wall and face `180°` toward the field center; Red starts
touch the Red wall and face `0°`. Matching Blue/Red position numbers are
reflections through the field center. This is an assumption, not an absolute
localization measurement. Confirm placement, pod geometry, encoder signs, IMU
orientation, and drift experimentally. See
[`field-reference.md`](field-reference.md) for exact poses and staging points.

### Waypoint drive

`DriveTrain` exposes waypoint and path helpers. Its auto-drive update loop
uses configured position and heading controllers, advances when tolerances
are met, and reports results such as timeout, E-stop, odometry fault, or
obstacle detection. Call `updateAutoDrive()` repeatedly while active and
continue updating robot subsystems and monitoring stops. Current waypoint,
timeouts, gains, tolerances, speed caps, and odometry-fault timing are
configured in `RobotConstants`.

The auto-drive result enum includes `SUCCESS`, `WAYPOINT_UNREACHABLE`,
`E_STOP_TRIGGERED`, `TIMEOUT`, `ODOMETRY_FAULT`, and `OBSTACLE_DETECTED`.
Check both the result and `getLastAutoDriveError()` when a move fails. A
waypoint is a target pose `(x, y, heading)`; it is not automatically a
collision-free path. Validate route geometry and obstacle assumptions on the
real field at safe speed.

### TeleOp assisted controls

The shared driver OpMode starts in the translation frame configured by
`FIELD_CENTRIC_DRIVE_DEFAULT` in `RobotConstants`.
![Options button](media/button-options.svg) toggles between
absolute (field-relative) translation and relative (robot-relative)
translation; absolute mode uses the alliance-specific field X direction and
odometry heading, with a robot-relative fallback if odometry is unavailable.
![R3 stick button](media/button-r3.svg) toggles between direct
![Right stick](media/stick-right.svg) turning and alliance-relative
point-to-heading mode (`0° = +X Blue`, `90° = +Y far`, `180° = -X Red`,
`270° = -Y audience`, CCW+): Red maps stick right to `270°`, Blue maps stick
right to `90°`, keeping the last target when the stick returns to center.
![R3 stick button](media/button-r3.svg) and
field-relative translation rely only on IMU heading, so they stay available in
`POSE_INVALID (REL)`. ![L3 stick button](media/button-l3.svg) captures the current odometry pose
and enables bounded translation/heading PD corrections; those corrections
respond to measured displacement, not a direct force sensor. Press
![L3 stick button](media/button-l3.svg) again to release the hold.
![D-pad left](media/button-dpad-left.svg) selects the alliance LOADING ZONE park
target, ![D-pad right](media/button-dpad-right.svg) selects the alliance GARDEN
staging target, ![D-pad up](media/button-dpad-up.svg) selects the nearest of
the two configured launch poses for the current HIVE orientation, and
![D-pad down](media/button-dpad-down.svg) records a HIVE TIP confirmed by the
driver coach.
![Left stick](media/stick-left.svg) input cancels an active auto-drive task.
See the [driver controls reference](../driverinfo.md) for the
bindings and [field reference](field-reference.md) for geometry and
calibration limits.

![Cross button](media/button-cross.svg) starts `BallLaunchSequence`, which moves to the nearest configured
pose for the current alliance and HIVE orientation, aims, spins up, and feeds
up to four balls. A recognized opponent ball uses a low-speed timed ejection
instead of a scoring shot, without moving to a launch pose. This ejection
speed/time must be tuned on the secured robot and is not sensor-confirmed.
![D-pad up](media/button-dpad-up.svg) only pre-positions and does not fire. Scoring shots require odometry
and measured launch poses; the first tap of
![Cross button](media/button-cross.svg) clears a latched flywheel fault without
launching. ![Circle button](media/button-circle.svg), manual stick movement,
D-pad actions, ![R3 stick button](media/button-r3.svg) /
![L3 stick button](media/button-l3.svg) changes, or an E-stop cancel the active
sequence.
Launch-pose coordinates are deliberately left unconfigured until measured
for the physical robot. The game manual specifies scoring zones and rules, not
safe robot-specific shooter poses. Feeder servo values in `RobotConstants` are
provisional travel placeholders and must be checked for direction and
mechanical clearance before launcher use.

The shared autonomous OpModes start the launch sequence and then park at the
configured alliance target, continuing to park after non-critical launch
failures, targeting completion by 30 seconds. Separately, TeleOp can start
timed parking early enough to meet its 120-second deadline. Both deadlines and
their enable flags/margins are in `RobotConstants`. Auto-drive ETA uses the
route geometry and measured odometry speed when available; intermediate
waypoints are passed through instead of treated as stop points.

## 8. Safety, faults, and telemetry

### E-stop layers

`EmergencyStop` is a singleton that stores a global latch and independent
subsystem latches.

- Global E-stop gesture: both triggers above the configured threshold for the
  configured hold duration on either gamepad.
- Global reset gesture: hold BACK/SHARE for the configured duration on either
  gamepad; this clears the global and all subsystem latches.
- Automatic subsystem stops can isolate the intake, flywheel, or drivetrain.
  Their causes and enable flags are configured in `RobotConstants`.
- `RobotMonitor.init()` clears the in-memory latches at OpMode initialization.

The global stop is enforced by `RobotMonitor` and commands the drive,
flywheel, and intake motors off. A software stop is not a substitute for the
robot's physical power disconnect or competition safety procedures.

### Motor diagnostics

`MotorFaultDetector` tracks enabled checks such as no encoder movement while
powered, stall/low speed, sustained overcurrent (when the motor supports
current reporting), and reversed encoder polarity. The subsystem selects
threshold presets and decides which faults should trigger an automatic stop.
`MotorErrorTracker` collects active diagnostics; `MotorError` provides their
shared representation. Encoder-dependent checks can be disabled for motors
without encoder wiring.

When debugging, read the reported subsystem, motor name, fault label, and
reason first. Then inspect wiring, motor direction, encoder connection,
mechanical binding, battery voltage, and the relevant threshold. Do not
silence a fault by raising limits until the mechanical cause is understood.

Automatic recovery is intentionally limited to the intake's bounded jam
recovery sequence. A critical motor fault latches that subsystem off and
requires an operator reset after inspection; software cannot safely repair
loose wiring, a failed encoder, a jammed mechanism, or a damaged motor.

### Driver Station telemetry and live dashboard

`DriverStationTelemetry` renders robot state, battery, motor status, current
task, and subsystem information on the Driver Station. OpModes using
`RobotMonitor` should call its `init()`, `start()`, `update()`, and `stop()`
at the corresponding lifecycle points.

`RobotHardware.init()` starts `TelemetryServer` on port 8000. It publishes
runtime, battery voltage, gamepad state, subsystem values, pose, PID samples,
and E-stop/fault state for development tools. It has a master disable flag
`DISABLE_TELEMETRY`. The server is diagnostic tooling; a failed connection
does not imply the robot-control loop failed. The server source currently
documents basic HTTP endpoints in
[`TelemetryServer.java`](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/debug/TelemetryServer.java).

## 9. Making and validating changes

### Where to make common changes

| Change | Start here |
| --- | --- |
| Rename a configured motor/sensor | `HardwareNames.java`, then update the Control Hub Robot Configuration to match. |
| Change a threshold, speed, PID gain, pose, or feature flag | `RobotConstants.java`. |
| Change gamepad actions | `DriverControlled.java`; update [`driverinfo.md`](../driverinfo.md) in the same change. |
| Change subsystem behavior | The corresponding class in `robot/subsystems/`; preserve the per-loop `update()` contract. |
| Change an autonomous route | `AutoLauncher` or the specific autonomous OpMode; confirm mecanum/odometry readiness first. |
| Add a registered OpMode | Add a Java class under `opmodes/` with the correct FTC annotation and a unique visible name. |
| Change status and fault display | `RobotMonitor.java`, `DriverStationTelemetry.java`, or the subsystem's telemetry reporting. |

### Safe development workflow

1. Make a focused change and review the complete diff.
2. Build the TeamCode app with `.\gradlew.bat :TeamCode:assembleDebug`.
3. If Java logic changed, test on a secured robot with the relevant OpMode.
4. Confirm stop behavior, E-stop behavior, hardware directions, telemetry, and
   the intended alliance/mode.
5. Update these docs when hardware names, controls, drive mode, field
   assumptions, or match behavior change.

The repository does not currently describe a dedicated automated unit-test
suite for the team module. A successful build verifies compilation, not
physical correctness or autonomous readiness.

## 10. Troubleshooting

| Symptom | Checks |
| --- | --- |
| OpMode missing from Driver Station list | Confirm it compiles, has `@TeleOp` or `@Autonomous`, is not disabled, and the updated Robot Controller app is installed. |
| Error during OpMode initialization | Match each required `HardwareNames` string and expected device type to the active Robot Configuration. Check the mode-specific hardware list. |
| Robot moves backward or turns unexpectedly | Lift the robot, verify motor directions, gamepad axis signs, and `MECANUM_REVERSE_*` flags. |
| Mecanum TeleOp or waypoint auto cannot initialize/run | Confirm the four drive motor names; waypoint auto also requires both pod names, IMU orientation, encoder directions, and `ODOMETRY_INSTALLED = true`. |
| Odometry warning disables virtual walls/traction | Read the Driver Station warning; inspect pod/IMU samples and start-pose assumptions. A numeric sample failure stays latched for the OpMode. |
| Odometry drifts or moves on the wrong axis | Verify pod mounting/alignment, wheel diameter, ticks/revolution, sign constants, pod offsets, IMU mounting direction, and pose reset/start assumptions. |
| Mechanism stays off after an error | Read Driver Station fault/E-stop telemetry. Hold SHARE/BACK to reset all latches, then use the mechanism toggle as described in [`driverinfo.md`](../driverinfo.md). |
| PID target is not reached | Check encoder readings, motor direction, power limits, target units (ticks/second for flywheel), PID gains, and battery voltage. Test safely before tuning. |
| Development dashboard unavailable | Confirm Control Hub network connectivity, port 8000, `DISABLE_TELEMETRY`, and whether another service occupies the port. Robot control should still be tested independently. |
| Match viewer cannot connect | Confirm the practice network, `DISABLE_MATCH_PLAYBACK_SERVER`, port 8001, and that the server reports ready; use **Open file** for offline recordings. |
| AprilTag OpMode has no detections | Check camera availability/configuration, visibility, lighting, and the Driver Station telemetry count. This OpMode reports detections but does not navigate. |

## 11. Reference links

- [Driver controls and field reference](../driverinfo.md)
- [FTC SDK getting started and release notes](../README.md)
- [FTC documentation](https://ftc-docs.firstinspires.org/index.html)
- [FTC Java SDK API reference](https://javadoc.io/doc/org.firstinspires.ftc)
- [FTC community forum](https://ftc-community.firstinspires.org/)
