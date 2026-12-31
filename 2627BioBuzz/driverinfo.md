# BIOBUZZ Driver and Robot Operator Guide

This is the operating guide for the team's current FTC BIOBUZZ TeleOp code. It
covers the driver controls, operator-visible automation, safety behavior,
field-coordinate assumptions, and the places that must be configured before
using the robot on a competition field.

**Printable edition:** [Download the A4 PDF](driverinfo.pdf). The five figures
in this guide are newly redrawn vector diagrams; they are also included in the
PDF for printing.

> **Before driving:** verify launch-pose coordinates and headings against the
> actual robot and field. Auto-launch and ![D-pad up](doc/media/button-dpad-up.svg)
> can drive to these targets;
> check route clearance and odometry before using them.
> A recognized opponent ball can be rejected without a launch pose. Its low
> eject speed is an initial estimate and must be tuned on the secured robot.
> Scoring launches normally use odometry for automatic launch-pose correction.
> With the odometry bypass on, a launch still runs but skips that movement;
> drivers must position and aim manually. Auto-drive, field-relative/heading
> assists, position hold, virtual walls, and traction control need reliable
> odometry and are unavailable while bypassed.

## Contents

- [Quick start](#quick-start)
- [Controller diagrams](#controller-diagrams)
- [Controller mapping](#controller-mapping)
- [Driving modes](#driving-modes)
- [Virtual walls and traction control](#virtual-walls-and-traction-control)
- [Odometry bypass and reset](#odometry-bypass-and-reset)
- [D-pad automation](#d-pad-automation)
- [Intake, aimer, and launch sequence](#intake-aimer-and-launch-sequence)
- [Emergency stop and fault recovery](#emergency-stop-and-fault-recovery)
- [Match playback viewer](#match-playback-viewer)
- [Competition wireless and network guidance](#competition-wireless-and-network-guidance)
- [Odometry, alliance, and starting position](#odometry-alliance-and-starting-position)
- [BIOBUZZ field reference](#biobuzz-field-reference)
- [Configuration: eight launch poses](#configuration-eight-launch-poses)
- [Practice and commissioning](#practice-and-commissioning)
- [Further reading](#further-reading)

## Quick start

1. Inspect the robot and field. Make sure the wheels, intake, launcher, sensors,
   wiring, and game elements are clear. Keep people away from moving parts.
2. In the Driver Station OpMode list, choose the correct **alliance and start
   position**. The launcher OpMode sets the alliance color and initializes the
   odometry estimate; it does not physically place or localize the robot.
3. Place the robot at the matching team preset. Positions 1 and 2 touch the
   alliance wall; Position 3 touches the far wall for Blue or audience wall
   for Red. Check that the full robot is on its own side, outside the LOADING
   ZONE, and facing into the field. The manual does not assign fixed numbered
   start marks.
4. Start with ![L1 button](doc/media/button-l1.svg) (slow mode) selected. Confirm the drivetrain
   responds in the expected directions with small stick movements.
5. Test the intake and flywheel only when their mechanisms are clear. Check
   that the aimer's detected ball type and alliance color are plausible.
6. Use automated movement only after checking localization and the planned
   route. Keep a driver ready to cancel it or use the emergency stop.
7. At the end of the run, stop the OpMode and safely disable robot power using
   the team's normal shutdown procedure.

## Controller diagrams

The controller drawing shows button locations only. The table that follows is
the single source for button assignments; the drive diagram shows how the
three drive behaviors differ.

![Controller layout](doc/media/controller.svg)

### Drive behavior

![Direct-turn, point-heading, and position-hold behavior](doc/media/drive-controls.svg)

### Field and navigation references

![BIOBUZZ coordinate map; no drive route is implied](doc/media/field-layout.svg)

Blue and red diamonds show their alliance's Garden staging target. They are
navigation markers, not scoring or contact points.

The field image is a visual reference, not a sensor map or a guarantee that an
automated route is clear. Actual field setup, tape, robots, and game elements
must be checked by the drive team.

### Launch-position field view

![Configured Blue and Red launch poses, heading rays, and chassis footprints](doc/media/launch-positions.svg)

This view plots the current `BLUE_LAUNCH_POSITIONS` and
`RED_LAUNCH_POSITIONS` values from `RobotConstants.java`. The coordinates are
robot-center poses in centimeters; heading is counter-clockwise from +X. The
footprints use the configured 42 x 44 cm chassis dimensions. These are code
targets; the diagram does not confirm actual field placement or clearance.

Red poses are reflected over the field Y-axis: X changes sign, Y stays the
same, and heading becomes `180 degrees - Blue heading` (normalized to the
heading range). Red's HIVE-state ordering maps R0/R1 to Blue B2/B3 and R2/R3
to Blue B0/B1. Thus R1 and R3 use `X = +89.9 cm`, mirroring Blue's
`X = -89.9 cm`.

The dashed aim lines extend each configured robot heading from the chassis
center to the field edge. They show facing direction only; the code does not
calculate a ball trajectory or impact point.

Check the drawn poses against the robot's actual starting locations and
mechanism clearance before relying on auto-launch or
![D-pad up](doc/media/button-dpad-up.svg) pre-positioning.
The rectangular footprint does not include the intake, launcher, or other
protruding mechanisms.

## Controller mapping

Unless stated otherwise, driving and mechanism controls use **Gamepad 1**.
The global emergency-stop and reset gestures work on either gamepad. There is
no separate Gamepad 2 mechanism-control layout in this OpMode.

| Button/input | Action |
| --- | --- |
| ![Left stick](doc/media/stick-left.svg) | Field-relative translation. Push up toward field -X for Blue or +X for Red. |
| ![Right stick](doc/media/stick-right.svg), default mode | Turn left/right. The vertical axis is not used for direct turning. |
| ![Right stick](doc/media/stick-right.svg) + ![R3 stick button](doc/media/button-r3.svg) | Point the robot toward the stick's field direction; see [Heading mode](#heading-mode-r3). |
| ![L3 stick button](doc/media/button-l3.svg) | Toggle position-and-heading hold. |
| ![R3 stick button](doc/media/button-r3.svg) | Toggle direct-turn / point-heading mode. |
| ![L1 button](doc/media/button-l1.svg) | Select reduced-speed driving. |
| ![R1 button](doc/media/button-r1.svg) | Select full-speed driving. |
| ![Cross button](doc/media/button-cross.svg) | Start the launch sequence: align, aim, spin up, and feed up to four balls. |
| ![Hold Cross button](doc/media/button-cross-hold.svg) | After the configured hold (`GAMEPAD_SECOND_FUNCTION_HOLD_MS`, default 1000 ms), run the corner check and reset pose; see [Odometry bypass and reset](#odometry-bypass-and-reset). |
| ![Square button](doc/media/button-square.svg) | Toggle the intake. |
| ![Hold Square button](doc/media/button-square-hold.svg) | After the configured hold (`GAMEPAD_SECOND_FUNCTION_HOLD_MS`, default 1000 ms), toggle the odometry-functions bypass (leaves `POSE_INVALID` untouched). |
| ![Triangle button](doc/media/button-triangle.svg) | Run a short intake-reverse pulse. |
| ![Hold Triangle button](doc/media/button-triangle-hold.svg) | After the configured hold (`GAMEPAD_SECOND_FUNCTION_HOLD_MS`, default 1000 ms), toggle traction control on/off. |
| ![Circle button](doc/media/button-circle.svg) | Cancel the launch sequence or active drive assist; see [Cancel behavior](#button-behavior-notes). |
| ![Hold Circle button](doc/media/button-circle-hold.svg) | After the configured hold (`GAMEPAD_SECOND_FUNCTION_HOLD_MS`, default 1000 ms), mark the current pose `POSE_INVALID` and block absolute navigation until verified. |
| ![D-pad left](doc/media/button-dpad-left.svg) | Start the auto-park route. |
| ![D-pad right](doc/media/button-dpad-right.svg) | Start the Garden approach route. |
| ![D-pad up](doc/media/button-dpad-up.svg) | Pre-position at the nearest configured launch pose for the current HIVE state; does not launch. |
| ![D-pad down](doc/media/button-dpad-down.svg) | Confirm/update the driver's HIVE-tip state. It does not touch the HIVE. |
| ![Hold L2](doc/media/button-l2-hold.svg) + ![Hold R2](doc/media/button-r2-hold.svg) | Global emergency stop when both are held past the configured threshold. |
| ![Options button](doc/media/button-options.svg) | Toggle absolute (field-relative) and relative (robot-relative) translation. |
| ![Hold Share](doc/media/button-share-hold.svg) | Hold on either gamepad for 500 ms to clear global and subsystem emergency-stop latches. |

An icon without a gray outer circle means a tap or press. A button icon inside a
gray circle means hold it for the configured duration.

Important confirmations—including launch start, hive-orientation changes, odometry
bypass or traction-control changes, and pose invalidation/reset—give the driver
a short gamepad rumble.

### Button behavior notes

- **![L1 button](doc/media/button-l1.svg) and ![R1 button](doc/media/button-r1.svg) select manual speed; they do not need to be held.**
  They select reduced and full speed respectively. Auto-drive uses its
  configured full-speed multiplier; the selected manual speed is restored
  after that task ends.
- **![Options button](doc/media/button-options.svg) toggles the translation frame.** Absolute mode keeps the
  stick direction aligned to the field; relative mode moves in the robot's
  forward/strafe directions. This button does not clear an E-stop.
- **![Circle button](doc/media/button-circle.svg) cancels the active launch sequence first.** If no sequence is
  running, it cancels auto-drive, releases ![L3 stick button](doc/media/button-l3.svg) position hold, or exits
  ![R3 stick button](doc/media/button-r3.svg) heading
  mode. It does not stop the intake or clear an E-stop.
- **![Cross button](doc/media/button-cross.svg) runs the launch sequence.** The robot selects the nearest
  configured launch pose for the current HIVE orientation, aims, spins up,
  and feeds up to four balls. ![Circle button](doc/media/button-circle.svg),
  manual stick movement, a D-pad action, ![R3 stick button](doc/media/button-r3.svg) /
  ![L3 stick button](doc/media/button-l3.svg) mode changes, or an emergency
  stop cancels the sequence. Hold ![Hold Cross button](doc/media/button-cross-hold.svg)
  to run the corner check and reset the odometry pose.
- **![D-pad up](doc/media/button-dpad-up.svg) is only a positioning action.** It drives to a launch pose but
  does not aim, feed, or fire.
- **D-pad controls are actions, not team or position selectors.** Alliance
  and start position are chosen by selecting the appropriate OpMode before
  pressing INIT/START.
- A quick press and release runs the tap action; a held face-button icon runs
  its second action after the configured hold time. For
  ![D-pad down](doc/media/button-dpad-down.svg), press once
  for each real, driver-coach-confirmed HIVE tip.

## Driving modes

### Translation frame: absolute or relative

The robot starts in the mode configured by
`FIELD_CENTRIC_DRIVE_DEFAULT` in `RobotConstants`. Press
![Options button](doc/media/button-options.svg) to toggle modes. The Driver Station's **Drive frame**
status shows the selected mode.

- **Absolute (field-relative):** ![Left stick](doc/media/stick-left.svg) up/down commands motion along
  field X: toward `-X` for Blue and `+X` for Red. Left-stick left/right
  commands motion along field Y. Turning the robot does not change the
  direction a stick input moves it.
- **Relative (robot-relative):** ![Left stick](doc/media/stick-left.svg) up/down moves toward/away from
  the robot's front, and left-stick left/right strafes relative to the robot.
- ![Right stick](doc/media/stick-right.svg) left/right commands rotation. It has no direct
  turn function in this mode.
- Absolute mode uses odometry heading. If odometry is unavailable, it falls
  back to relative translation and the status reports that fallback.
- The code applies a small stick deadzone and rescales input outside that
  deadzone. Small accidental stick drift should not move the robot.
- ![L1 button](doc/media/button-l1.svg) selects reduced manual speed;
  ![R1 button](doc/media/button-r1.svg) selects full manual speed.

### Heading mode (R3)

Press ![R3 stick button](doc/media/button-r3.svg) to switch between direct-turn mode and heading mode. The mode remains
selected until ![R3 stick button](doc/media/button-r3.svg) is pressed again.

- Move ![Right stick](doc/media/stick-right.svg) away from center to choose a desired **field heading**
  (alliance-relative, `0° = +X Blue`, `90° = +Y far`, `180° = -X Red`, `270° = -Y audience`, CCW+):
  - **Red:** right = `270°`, up = `0°`, left = `90°`, down = `180°`.
  - **Blue:** right = `90°`, up = `180°`, left = `270°`, down = `0°`.
- Stick deadzone and rescaling match the other drive axes.
- ![Left stick](doc/media/stick-left.svg) continues to translate using the selected absolute or
  relative frame; ![R3 stick button](doc/media/button-r3.svg) changes the right-stick function, not translation
  controls.
- Centering ![Right stick](doc/media/stick-right.svg) leaves the last heading target in place, so the
  robot maintains that heading while ![Left stick](doc/media/stick-left.svg) drives.
- This mode uses IMU heading independently of `(X, Y)` pose validity, so it
  remains available in `POSE_INVALID (REL)`. It is disabled in `ODO_FAULT` or bypass.
- ![Circle button](doc/media/button-circle.svg), ![R3 stick button](doc/media/button-r3.svg) toggle, and E-stop all cancel heading mode immediately.

### Position-and-heading hold (![L3 stick button](doc/media/button-l3.svg))

Press ![L3 stick button](doc/media/button-l3.svg) while stopped at the desired location to capture the current
odometry position and heading. The robot then applies bounded correction
based on the difference between the captured pose and its estimated current
pose.

- The hold can resist some external displacement by driving back toward the
  captured pose; it is **not a basic fixed-output PID lock**.
- The controller detects displacement through odometry. There is no force or
  contact sensor, so it cannot identify who or what pushed the robot, and it
  cannot guarantee that holding is safe against every obstruction.
- Press ![L3 stick button](doc/media/button-l3.svg) again to disable hold. Manual stick input is ignored while hold is
  active; a valid automated drive task disables hold when it starts.
- Do not use it to brace against another robot, a field structure, or a person.
  It can command the wheels while correcting its estimated position.
- Test it on a clear field at low speed. Disable it immediately if the robot
  moves unexpectedly or the odometry estimate is unreliable.

## Virtual walls and traction control

### Virtual walls

Virtual walls use the field-coordinate zones in
[`VirtualWallConfig.java`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/config/VirtualWallConfig.java):
the field perimeter, the two modeled HIVE support bases, and the four
configured FLOWER obstacles. They are enabled by default and can be disabled
with `VIRTUAL_WALLS_ENABLED` in `RobotConstants.java`. The chassis footprint is
treated as an oriented 42 by 44 cm rectangle, so its clearance changes with
robot heading. The code
slows the requested motion smoothly using estimated stopping distance and
speed, and removes only the part of translation aimed into a zone. Rotation
that would swing the chassis into a boundary is also limited. Sliding along a
zone and driving away remain available. This is software protection, not a
contact sensor or a guarantee against collision.

The feature operates only while odometry is reporting valid, recent samples.
An implausible sample latches an odometry warning for the OpMode; virtual walls
and traction calculations become inactive and the Driver Station reports why.
The pose can still drift from a wrong starting placement, wheel slip, or
calibration error without triggering a numeric reliability warning.

### Odometry bypass and reset

Odometry status has three states shown as `Odo:`:
- `OK`: sensors and absolute `(X, Y)` pose are valid.
- `POSE_INVALID (REL)`: IMU and pods still report valid data, but `(X, Y)` drifted
  or the corner check was inconclusive. Auto-drive, auto-park, Garden approach,
  launch-pose navigation, virtual walls, and ![L3 stick button](doc/media/button-l3.svg) position hold are blocked
  (`Nav: BLOCKED (POSE_INVALID)`). Field-relative drive, ![R3 stick button](doc/media/button-r3.svg) heading mode, manual
  driving, intake, flywheel/aimer, and stationary launches stay available.
- `FAULT`: sensor/IMU data is missing or invalid, or hardware bypass is on.

Hold ![Hold Square button](doc/media/button-square-hold.svg) for the configured
`GAMEPAD_SECOND_FUNCTION_HOLD_MS` duration (default 1000 ms) to toggle the
odometry-functions bypass. Toggling bypass leaves `POSE_INVALID` untouched so a
drifted pose is not confused with faulty hardware.

Hold ![Hold Cross button](doc/media/button-cross-hold.svg) for the configured
`GAMEPAD_SECOND_FUNCTION_HOLD_MS` duration (default 1000 ms), with sticks released,
no E-stop, bypass off, and no active launch or auto-drive, to run a short
two-axis low-power corner check (outside virtual walls and traction control,
with current, stall, and timeout stops). The robot sets the pose to the alliance corner
(`Blue (161.88, -160.88, 180°)` or `Red (-161.88, 160.88, 0°)`). Only a clean,
confirmed check clears `POSE_INVALID`; otherwise status stays `POSE_INVALID (REL)`.
Moving a stick, tapping ![Circle button](doc/media/button-circle.svg), or triggering E-stop cancels the check without
overwriting the pose.

Hold ![Hold Circle button](doc/media/button-circle-hold.svg) for the same configured duration
to mark the current absolute pose `POSE_INVALID (REL)`. This blocks absolute
navigation while leaving relative driving available; use
![Hold Cross button](doc/media/button-cross-hold.svg) for the corner
check above to verify and reset the pose.

### Traction control

Traction control starts **off**. Hold ![Hold Triangle button](doc/media/button-triangle-hold.svg)
for the configured `GAMEPAD_SECOND_FUNCTION_HOLD_MS` duration (default 1000 ms)
to toggle it. It
compares the four drive encoder speeds with translation from the odometry pods
and rotation from the IMU. When sustained slip is detected, it smoothly scales
all four wheel powers together, preserving the mecanum strafe and turn ratios.
It becomes inactive if odometry or encoder data is invalid.

The starting calibration is 529.2 encoder ticks per driven-wheel revolution,
wheel-center spacing 288 mm front-to-rear and 346.99097 mm left-to-right, and
a **nominal 76.5 mm effective wheel diameter**. Mecanum roller motion changes
effective diameter; this starting value and the thresholds in
`RobotConstants.java` need verification on the assembled robot. Keep traction
control off until the encoder direction and slip response have been tested
safely with the robot lifted.

## D-pad automation

These are preconfigured drive tasks. They require a valid alliance,
the expected odometry hardware, a useful pose estimate, and a field path that
is clear. They are not substitutes for a driver watching the robot.

| Button | Task | Current behavior |
| --- | --- | --- |
| ![D-pad left](doc/media/button-dpad-left.svg) | Auto-park | Drives toward the configured alliance Loading Zone target. Reaching the target is not a guarantee of official scoring; confirm the whole robot/zone position at match end. |
| ![D-pad right](doc/media/button-dpad-right.svg) | Garden approach | Drives toward a Garden staging pose. It does not collect, score, or place a game element. |
| ![D-pad up](doc/media/button-dpad-up.svg) | Nearest launch pose | Drives to the nearest configured launch pose for the current HIVE state. |
| ![D-pad down](doc/media/button-dpad-down.svg) | HIVE state confirmation | Toggles the software's HIVE orientation state after the drive coach confirms a legal tip. It does not sense a tip and does not command contact with the HIVE. |

### Auto-drive safety and cancellation

- Auto tasks use hand-authored staging targets and the configured full-speed
  multiplier. Intermediate route points are passed through rather than treated
  as required stop positions; final targets still use position/heading
  tolerances.
- Driver Station telemetry shows a drive ETA. It begins with a conservative
  configured speed estimate and adapts to measured odometry progress.
- Path planning models the configured field obstacles and can select a detour,
  but it is not a complete live field map and cannot detect unmodeled objects.
  A route with no modeled-safe path is rejected.
- With `TELEOP_PARK_DEADLINE_ENABLED`, TeleOp starts the park route early enough
  to reserve its ETA and margin before the 120-second deadline. Normal drive
  inputs are ignored while this timed route is active; the emergency stop still
  takes priority. Disable the setting in `RobotConstants` to turn off timed
  TeleOp parking.
- Keep watching the robot, the path, and other teams. An odometry error,
  unexpected obstacle, or wrong alliance/start pose can make a planned route
  unsafe.
- Moving ![Left stick](doc/media/stick-left.svg) cancels the active auto-drive so the driver can take
  over. Other drive-mode changes, a new D-pad task, an emergency stop, or an
  invalid navigation state can also stop/cancel the task. ![Circle button](doc/media/button-circle.svg) cancels
  the active auto-drive immediately.
- If an auto task stops early, read the Driver Station status/telemetry, check
  the robot's real position and clearances, and do not repeatedly retry the
  same failed route without correcting the cause.

### Current staging targets

Coordinates below are robot-center poses, not field-element contact points.
They are implementation targets from the project configuration and must be
validated on the team's physical field.

| Task | Blue target `(X, Y, heading)` | Red target `(X, Y, heading)` |
| --- | --- | --- |
| Park | `(140.0, -110.0, 180°)` | `(-140.0, 110.0, 0°)` |
| Garden approach | `(152.4, 152.4, 90°)` | `(-152.4, -152.4, 270°)` |

Coordinates are centimeters and degrees. See
[`field-reference.md`](doc/field-reference.md) for the coordinate convention,
field feature references, start poses, and simplified obstacle model.

## Intake, aimer, and launch sequence

### Launch sequence (![Cross button](doc/media/button-cross.svg))

- Tap ![Cross button](doc/media/button-cross.svg) once to start the nonblocking launch sequence. For scoring,
  it requires odometry and a valid pose for the selected alliance and current
  HIVE orientation. It moves to the nearest configured pose, aims, spins up,
  and feeds balls one at a time.
- A recognized opponent-colored large ball is not held for a scoring-speed
  shot: the sequence sets the flywheel to the low opponent-eject target and
  feeds it out from the current position. This starts at 20% of the small-ball
  target speed; tune that value and the feed time on the secured robot. The
  code times the ejection attempt but cannot confirm the ball physically left.
- Unknown color, sensor/flywheel faults, timeouts, or missing scoring poses
  stop the sequence without feeding that ball. It processes at most four balls
  per press, including opponent-eject attempts. A missing initial ball is
  given a short detection window and the Driver Station displays the specific
  failure reason.
- Feeder positions in `RobotConstants` are provisional travel placeholders,
  not robot-calibrated positions. Verify the pusher and stopper move freely
  and in the intended direction before using the launcher.
- ![Circle button](doc/media/button-circle.svg) cancels safely. Stick movement, a D-pad action, changing ![R3 stick button](doc/media/button-r3.svg) / ![L3 stick button](doc/media/button-l3.svg)
  modes, and the global emergency stop also cancel it. The launch sequence
  controls the drivetrain while active; do not approach the robot or launcher.
- ![D-pad up](doc/media/button-dpad-up.svg) only pre-positions the robot. It does not start the flywheel or feed
  a ball.
- If the flywheel has latched an automatic subsystem stop, the first tap of
  ![Cross button](doc/media/button-cross.svg) clears that latch and does not
  launch. Inspect the fault before
  tapping ![Cross button](doc/media/button-cross.svg) again.

### Intake (![Square button](doc/media/button-square.svg) and ![Triangle button](doc/media/button-triangle.svg))

- Tap ![Square button](doc/media/button-square.svg) to toggle the intake on or off.
- Tap ![Triangle button](doc/media/button-triangle.svg) for a short reverse pulse to clear or reposition a game
  element. If the intake was off, this action enables it before running the
  reverse pulse.
- The intake controller monitors motor speed and current. When it detects a
  jam or sustained high current (`>= 6.5 A`), it runs up to two automatic
  reverse/super-speed recovery cycles (with a longer second reverse pulse)
  before latching an intake emergency stop. The retry counter resets after
  normal operation.
- If the intake has latched a stop, the first tap of
  ![Square button](doc/media/button-square.svg) clears the latch and leaves the
  intake off. Check for a jam or hardware issue before
  tapping ![Square button](doc/media/button-square.svg) again.

### Aimer and ball-color detection

The aimer uses its color sensor to classify incoming game elements:

- Recognized alliance-color large balls select the large-ball guide position.
- Yellow small balls select the small-ball guide position.
- An opponent-color large ball does not cause the Aimer itself to change
  position. The launch sequence commands the wide guide opening and low-speed
  ejection for a recognized opponent ball.
- If the reading is too dim, weak, saturated by glare, or ambiguous, the sensor
  reports `UNKNOWN` so the aimer does not act on bad data. Transient read errors
  are caught without crashing and recover automatically after valid reads return.

The launch sequence requires a known ball classification. Sensor readings can
still be wrong or stale; the operator must verify the ball and follow the
manual and team procedures.

## Emergency stop and fault recovery

### Global emergency stop gesture

Hold ![Hold L2](doc/media/button-l2-hold.svg) + ![Hold R2](doc/media/button-r2-hold.svg)
on the same gamepad. Both trigger
values must exceed the configured 85% threshold for at least 150 ms. Either
Gamepad 1 or Gamepad 2 can trigger it.

The global E-stop latches. While latched, ordinary driving and mechanism
commands are blocked and the drivetrain, intake, and flywheel motors covered
by this TeleOp are commanded off. It is not a substitute for disconnecting
robot power, and it should not be assumed to disable every servo or external
device. Use the team's physical power-disconnect procedure if the robot is
unsafe.

### Clearing a stop

Hold ![Hold Share](doc/media/button-share-hold.svg) on either gamepad for at least
500 ms. This clears the
global latch and subsystem E-stop latches. Normal control resumes as soon as
the global latch clears. Keep the sticks centered and buttons released while
resetting; any held manual input can command the robot immediately afterward.

Some subsystem buttons have a cautious first-press behavior:

- If the flywheel E-stop is latched, the first tap of
  ![Cross button](doc/media/button-cross.svg) clears it but
  does not start the launch sequence.
- If the intake E-stop is latched, the first tap of
  ![Square button](doc/media/button-square.svg) clears it but
  leaves the intake off.
- Inspect the mechanism and the reported reason before commanding it again.

Starting a new OpMode initializes the software's stop/fault state. This is
not a repair: find and correct the cause before restarting or enabling the
robot.

### Controller rumble alerts

Both gamepads give **three rumble blips** when a new motor warning/error or
global/subsystem E-stop is reported. A short, softer pulse on both controllers
means ![L3 stick button](doc/media/button-l3.svg) position hold is ignoring stick movement. That lock pulse happens
once while input remains blocked; release the sticks before another pulse can
occur. Fault alerts take priority over a lock pulse.

Rumble is an attention cue, not a diagnosis or a safety cutoff. Read the
Driver Station alert and follow the stop procedure above. Controller hardware
or connection settings may not support vibration.

### Automatic fault detection and recovery

The TeleOp code handles transient issues automatically and degrades safely when
a fault persists:

| Subsystem | Detection | Automatic action |
| --- | --- | --- |
| Odometry / IMU | NaN, bad `dt`, read exception, translation jump, frozen pods | Recovers sensor fault after `5` good samples into `POSE_INVALID (REL)`. Translation jumps and frozen pods (`600 ms` moving/turning with zero pod change) block absolute nav while keeping IMU heading and field-relative drive active. |
| DriveTrain | Battery `< 10.5 V`, motor current `>= 6.5 A`, encoder fault | Scales drive power smoothly to `70%` during brownout (recovers at `>= 11.2 V`), throttles to `75%` on high current (hard E-stop remains at `8.5 A`), and disables traction control if a drive encoder faults. |
| FlyWheel | Stall, PID saturation, low/invalid voltage | Runs one bounded reverse pulse (`-0.35`, `180 ms`) + coast (`120 ms`) before latching stall E-stop. Resets PID windup after `500 ms` saturation (`1500 ms` cooldown). Overspeed, encoder fault, and overcurrent trigger immediate E-stop. |
| Intake | Jam stall, pre-stall current (`>= 6.5 A`, `180 ms`) | Up to `2` reverse/super-speed recovery cycles (second reverse `1.5×` longer) before latching intake E-stop. Counter resets after `2.5 s` normal operation. |
| Aimer / Color | Read exception, negative RGB, glare (`R,G,B >= 254`, `400 ms`) | Returns `UNKNOWN` instead of crashing or misclassifying; clears fault after `5` valid reads. |

Short telemetry tags (`Odo`, `Nav`, `Brownout`, `Power limit`, `Flywheel`,
`Intake`, `Color`) appear on the Driver Station only when active.

### Reading the Driver Station status

The OpMode's telemetry panel is intended to make the current robot state and
faults visible:

- A **GLOBAL E-STOP** or **AUTO E-STOP** banner names the active stop and its
  reason. Do not clear it until the robot and mechanism are safe and the cause
  is understood.
- **MOTOR ALERTS** lists tracked motor warnings/errors. `ALL OK` means no
  tracked motor error is active; it does not certify every sensor or
  mechanism.
- The drivetrain line shows the selected speed, estimated `X/Y/heading`, and
  wheel powers. Odometry pod tick counts are diagnostic values, not a
  guarantee that the pose is correct.
- The flywheel line shows `ON`, `OFF`, or `E-STOP`, current and target speed,
  motor power, and any `[SAT]` (controller saturation) or `[SPD]` (speed
  error) flag.
- The intake line shows `ON`, `OFF`, or `E-STOP`, its state and velocity, and
  a recovery-stage indicator when automatic jam recovery is in progress.
- The aimer line reports the detected ball type and servo position. `UNKNOWN`
  means the color sensor did not classify the object reliably.
- The OpMode info line includes the active task, auto-drive readiness,
  right-stick mode, position-hold state, and HIVE-state confirmation.
- Battery voltage and OpMode runtime are displayed near the top. Treat a
  warning, unexpected reading, or stale/implausible pose as a reason to stop
  and inspect rather than continuing an automated task.

### Automatic fault handling

Fault detection is intended to stop or recover from certain detectable
problems, not to repair broken hardware.

| Subsystem | Automatic response |
| --- | --- |
| Drivetrain | Monitors motor/encoder conditions; the current configuration latches a drivetrain stop for sustained overcurrent, while automatic stall E-stop is disabled. An automatic drive task can also stop when navigation data or an obstacle/path check is invalid. |
| Flywheel | Monitors speed/encoder behavior. Configured stall, encoder, overcurrent, or overspeed faults stop and latch the subsystem. Speed-error and PID-saturation flags are reported in telemetry. |
| Intake | Detects speed/stall behavior, tries bounded recovery, and can latch a stop on failed recovery or configured encoder/overcurrent faults. |
| Aimer | Reports sensor classification and position telemetry; it is not a safety stop or a ball-launch interlock. |

When a stop or warning appears:

1. Stop the robot and make the area around the mechanism safe.
2. Read the Driver Station error/status message and note which subsystem and
   fault were reported.
3. Inspect for a jam, obstruction, loose connection, damaged mechanism, or
   incorrect sensor/encoder reading. Do not keep clearing and retrying an
   unexplained fault.
4. Clear a latch only after the cause has been addressed. If it returns, stop
   testing and have a team member inspect the hardware/code.

## Match playback viewer

Each active OpMode run creates a separate match-recording file in private
Control Hub app storage. The background writer records time, pose and velocity,
both gamepads, motor powers and supported motor currents, battery voltage,
traction state, wall state, and slip/wall event transitions. The Driver
Station's **Match recording** status reports save errors or dropped records.
Autonomous and TeleOp OpModes are recorded as separate runs rather than merged.
A normal early OpMode stop still asks the writer to drain and finalize its
queue. A Control Hub power loss or Robot Controller process crash can interrupt
the file and is not guaranteed to produce a usable recording.

The read-only HTTP service runs on port `8001` for practice playback. To view
matches:

1. Copy [`match-viewer.html`](match-viewer.html) to a laptop; it is a single
   offline-capable file and needs no install.
2. During practice, connect the laptop to the robot network only when local
   rules permit. Open the HTML file in a modern browser.
3. Keep the default robot address `192.168.43.1`, press **Connect**, choose a
   saved match, and press **Load**.
4. Use **Play/Pause**, the timeline, and speed selector. Event markers and the
   live values/graphs follow the selected time.
5. **Download** saves the selected match as a `.jsonl` file. **Open file** can
   load that file later without the robot or network.

The viewer reports connection, address, service, and file-format errors. A
failed network connection does not affect robot control or local recording.
The service sends CORS headers for the local HTML viewer and supports only
listing and downloading completed files.

## Competition wireless and network guidance

The current [BIOBUZZ Competition Manual](https://ftc-resources.firstinspires.org/ftc/game)
(TU15, updated December 24, 2026), rule E301, prohibits teams from setting up
their own 2.4/5 GHz wireless communications at event venues. The manual does
not publish a TCP-port allowlist, so do not assume ports `8000` or `8001` are
approved. Unless the event/FTA explicitly authorizes otherwise, before
competition set `DISABLE_TELEMETRY = true` and
`DISABLE_MATCH_PLAYBACK_SERVER = true`, deploy that configuration, and do not
connect a laptop to the robot network. Internal match recording can remain
enabled because it writes to local app storage without a wireless transfer.

## Odometry, alliance, and starting position

### Alliance and start OpModes

Choose the competition launcher that matches both alliance and physical start
position. The current competition entries are:

| Driver Station name | Configuration |
| --- | --- |
| `TeleOp - Blue Start Pos 1` | Blue, position 1 |
| `TeleOp - Blue Start Pos 2` | Blue, position 2 |
| `TeleOp - Blue Start Pos 3` | Blue, position 3 |
| `TeleOp - Blue Start Pos Unk` | Blue, configured unknown-position fallback |
| `TeleOp - Red Start Pos 1` | Red, position 1 |
| `TeleOp - Red Start Pos 2` | Red, position 2 |
| `TeleOp - Red Start Pos 3` | Red, position 3 |
| `TeleOp - Red Start Pos Unk` | Red, configured unknown-position fallback |

`Driver Controlled` is the generic OpMode and defaults to Blue; it does not
choose among the alliance-specific start poses. Do not use it for competition
unless its alliance and initial odometry pose have been deliberately set.
`Testing` is not a competition driver OpMode.

The launcher sets the alliance color used by the aimer and assigns the matching
start-pose estimate. It does **not** check where the robot was physically
placed. Verify the starting position and heading yourself.

### Odometry coordinate convention

- Units are centimeters and degrees.
- `(0, 0)` is the field center.
- `+X` points toward the Blue wall; `+Y` points toward the far wall.
- `0°` points along `+X`; `90°` points along `+Y`; `180°` points along `-X`;
  `270°` points along `-Y`. Positive heading is counter-clockwise.
- A pose describes the center of the chassis, not a wheel, bumper, or game
  element.
- The field is 365.76 cm (12 ft) square, with walls at `X = ±182.88 cm` and
  `Y = ±182.88 cm`.

The launcher initializes an **estimate** from the configured start pose.
Odometry tracks movement from sensors; it is not field vision and does not
automatically correct an incorrect starting placement. Wheel slip, collisions,
encoder faults, or incorrect calibration can make the estimate drift.

Tap ![Circle button](doc/media/button-circle.svg) to cancel. Hold
![Hold Circle button](doc/media/button-circle-hold.svg) to mark the pose
invalid; hold ![Hold Cross button](doc/media/button-cross-hold.svg) to run the
deliberate pose reset. See [Odometry bypass and reset](#odometry-bypass-and-reset)
for the required physical location and stationary-robot warning.

### Configured start poses

The manual does not define three numbered robot start spots: G304 requires
the ROBOT to be fully on its own ALLIANCE side, touching a FIELD perimeter
wall, and outside the LOADING ZONE, among other setup requirements. Figure
11-1 shows examples of legal locations. These three team-selected presets use
different legal wall locations; they are not official numbered marks or
auto-park targets.

![Field overview and detailed Blue and Red TeleOp starting poses](doc/media/start-positions.svg)

| Position | Blue `(X, Y, heading)` | Red `(X, Y, heading)` |
| --- | --- | --- |
| 1 | `(161.88, 121.92, 180°)` | `(-161.88, -121.92, 0°)` |
| 2 | `(161.88, 0, 180°)` | `(-161.88, 0, 0°)` |
| 3 | `(90.0, 161.88, 270°)` | `(-90.0, -161.88, 90°)` |
| Unknown fallback | Starts in `REL_ONLY (POSE_INVALID)` | Starts in `REL_ONLY (POSE_INVALID)` |

`TeleOp - Blue Start Pos Unk` and `TeleOp - Red Start Pos Unk` start with
`Odo: POSE_INVALID (REL)` and `Nav: BLOCKED (POSE_INVALID)`. Field-relative
drive, ![R3 stick button](doc/media/button-r3.svg) heading mode, traction control, manual driving, intake, and
stationary launches work immediately; auto-drive, auto-park, Garden approach,
and L3 hold stay blocked until a clean
![Hold Cross button](doc/media/button-cross-hold.svg) corner check.

Position 1 and 2 touch the alliance wall; Position 3 touches the far wall for
Blue and the audience wall for Red. The loading-zone shading and distinct
locations are plotted in the field diagram. Confirm the event's tape and
physical robot footprint before using any preset. The source of truth is
[`RobotConstants.java`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/config/RobotConstants.java).

## BIOBUZZ field reference

The notes here were checked against the official
[BIOBUZZ Competition Manual](https://ftc-resources.firstinspires.org/ftc/game),
Version TU15, updated December 24, 2026. Re-check the current season manual
and event setup before competition.

### Game and field at a glance

- The field is a 12 ft by 12 ft square, divided into Blue and Red alliance
  areas, HIVE structures, FLOWERS, GARDENS, and LOADING ZONES.
- The match has an autonomous period, a short transition period, and a
  teleoperated period. The current manual specifies 30 seconds autonomous,
  8 seconds transition, and 2 minutes teleoperated.
- Scoring elements include POLLEN and NECTAR. The game involves collecting
  and launching elements, interacting with the FLOWERS/GARDENS, and scoring
  into the HIVE. Confirm exact scoring rules and deadlines in the event manual.
- A PARK requires at least part of the ROBOT in its alliance LOADING ZONE at
  the relevant end-of-period scoring time. The manual awards PARK points in
  both autonomous and teleoperated scoring; a software target is not proof
  that the scoring condition has been met.
- A GARDEN is a tape-defined zone (approximately 23 in by 2 in in the manual),
  not a solid obstacle.
- The HIVE has upward- and downward-facing CELLS. Under G417, the robot may
  not manipulate the HIVE; a HIVE TIP must be caused by launching a scoring
  element into an upward-facing CELL. ![D-pad down](doc/media/button-dpad-down.svg) is only a human-confirmed
  software state update after a legal tip.

### Field features used by the code

The following are coordinate references from the project field model. They
are approximate feature centers, not robot driving targets.

| Feature | Approximate center `(X, Y)` |
| --- | --- |
| Field center / HIVE frame | `(0, 0)` |
| Blue HIVE CELL | `(32.41, -23.88)` cm |
| Red HIVE CELL | `(-32.41, 23.88)` cm |
| Blue side-wall FLOWER | `(182.88, 58.93)` cm |
| Red side-wall FLOWER | `(-182.88, -58.93)` cm |
| Audience-wall FLOWER | `(58.93, -182.88)` cm |
| Far-wall FLOWER | `(-58.93, 182.88)` cm |
| Blue GARDEN reference | `(152.4, 182.88)` cm |
| Red GARDEN reference | `(-152.4, -182.88)` cm |

The field diagram shows the HIVE's paired frame supports and both HIVE
locations. Auto-drive checks the two support bases as separate long capsule
obstacles rather than blocking a large circle around the whole HIVE. The
capsules approximate the support footprints from the frame's overall
dimensions; collision checks add the robot's circumscribed footprint and a
clearance margin. FLOWERS are checked as circles. This is a 2D approximation:
it does not model the HIVE crossbar or the robot's mechanisms, and an
obstructed path stops and reports a fault rather than rerouting. Verify
clearance on the actual field before using auto-drive.

For the full project coordinate notes, staging poses, and obstacle
approximations, see [`field-reference.md`](doc/field-reference.md).

## Configuration: eight launch poses

There are **eight robot launch poses total**: four for Blue and four for Red.
The current targets are stored in
[`RobotConstants.java`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/config/RobotConstants.java),
in the `BLUE_LAUNCH_POSITIONS` and `RED_LAUNCH_POSITIONS` arrays.
See the [launch-position field view](#launch-position-field-view). Measure the
robot's chassis center and heading at each desired launch spot, and update
these values if the robot setup or field placement changes.

Each entry is:

```java
{ xCm, yCm, headingDegrees }
```

Use the coordinate convention from
[Odometry, alliance, and starting position](#odometry-alliance-and-starting-position).
Measure the robot's **chassis center and heading** at the actual desired
launch spot. Do not guess or copy the example feature-center coordinates:
the official game manual does not define robot-specific launch positions.

The array order is significant:

```text
Index 0: initial HIVE orientation, launch option 1
Index 1: initial HIVE orientation, launch option 2
Index 2: after one confirmed HIVE tip, launch option 1
Index 3: after one confirmed HIVE tip, launch option 2
```

Blue and Red require separately measured alliance poses. All eight current
entries are finite, so the code treats them as usable targets even though they
have not been field-verified. A `NaN` entry is treated as unconfigured and is
skipped; if neither pose for the current HIVE state is usable, the robot
reports the issue instead of starting the drive.

When ![D-pad up](doc/media/button-dpad-up.svg) is pressed, the code chooses the nearer configured pose in the
active pair based on estimated position. Invalid entries are skipped; if only
one pose in the pair is configured, that one is used. Heading is not used to
decide which pose is nearer; the heading is used as the pose target after
selection. Configure both entries in each pair to make the two-option
selection useful, and all four per alliance to support both HIVE states.

![D-pad down](doc/media/button-dpad-down.svg) flips the software's HIVE-state flag between the two pairs. The
program does **not** observe or infer a HIVE tip. The drive coach must confirm
that a legal tip occurred, then press ![D-pad down](doc/media/button-dpad-down.svg)
once. If the HIVE tips again, press ![D-pad down](doc/media/button-dpad-down.svg)
once again to switch back to the other pair. A wrong confirmation makes
![D-pad up](doc/media/button-dpad-up.svg) choose from the wrong pair.

After editing the arrays, compile/deploy and test each pose at low speed with
the robot attended. Check alliance mirroring, heading direction, stop
clearance, and that the robot does not intersect the HIVE, walls, or other
robots. Update the values whenever the chassis, odometry configuration, or
field setup changes.

## Practice and commissioning

Before using auto-drive, heading mode, or position hold in a match:

- Test in an empty practice area, beginning from each feature's intended
  starting region with the correct alliance and a plausible odometry pose.
- Use reduced speed and keep a driver ready to cancel the assist or use the
  E-stop. Verify the robot's full footprint and mechanism clearance.
- Test position hold without pushing the robot or bracing it against a person,
  field structure, or another robot. Confirm B cancels the active assist.
- Configure and verify the launch poses on the actual field before using
  ![D-pad up](doc/media/button-dpad-up.svg). Stop if motion and telemetry disagree; do not retry an unexplained
  blocked or failed path.

### Virtual-wall and traction checks

1. Put the robot securely on blocks, keep hands and loose items clear, and
   leave traction control **off**. Verify each drive motor's direction and
   encoder speed at very low power. Confirm the Driver Station odometry status
   is reliable and matches the robot's actual starting pose before testing
   virtual walls.
2. With the robot still on blocks and a spotter at the Driver Station, use
   brief low-power commands toward a modeled field edge. Confirm the wall
   status reports slowing/intervention and that commands tangent to the edge
   or away from it remain available. Hold
   ![Hold Square button](doc/media/button-square-hold.svg) for the configured duration and confirm the
   Driver Station reports bypass, field-relative and assisted controls are
   unavailable, and robot-relative manual control still works. Tap again to
   restore; do not rely on this check to prove field calibration or collision
   protection.
3. Verify the configured ![Hold Cross button](doc/media/button-cross-hold.svg) on blocks first (with drive encoders active):
   it should finish as `POSE_INVALID (X slip/blocks)` or timeout without
   clearing `POSE_INVALID`. On a practice field, place the stationary robot in
   the alliance park corner (Blue `180°`, Red `0°`), release all sticks, and
   hold ![Hold Cross button](doc/media/button-cross-hold.svg) for the configured duration. Confirm the brief backward then left push seats
   against both walls and reports `Odo reset: OK (corner verified)` and `Odo: OK`.
   Confirm ![Circle button](doc/media/button-circle.svg), stick input, and E-stop abort the check immediately
   without overwriting the pose.
4. Keep traction control off while the robot is lifted; free-spinning wheels
   without matching pod motion resemble slip. Lower the robot onto a clear,
   level practice area. At reduced speed, test straight driving, strafing, and
   turning with traction control off, then hold
   ![Hold Triangle button](doc/media/button-triangle-hold.svg) for the configured
   duration to toggle it on.
   Confirm it does not cut power during normal motion and that any reduction
   recovers smoothly. Do not deliberately induce wheel slip.
5. If odometry warnings appear, wheel directions are wrong, walls intervene
   in an unexpected direction, or traction cuts power during ordinary driving,
   stop, switch traction off, and inspect calibration before trying again.
   Keep an operator ready to stop the OpMode and use the physical power
   disconnect if needed.
6. In a rules-permitted practice network, stop the OpMode and confirm its
   recording reports **Saved**. Open the downloaded `.jsonl` with the viewer's
   **Open file** control while offline, then separately test **Connect** and
   download on the robot network. Do not enable either HTTP service at an
   event unless the event/FTA explicitly permits it.

## Further reading

- [`field-reference.md`](doc/field-reference.md) records field coordinates
  and manual-specific notes.
- [`software-guide.md`](doc/software-guide.md) describes the robot software
  and subsystems. Source links are included next to the relevant settings and
  controls above.
