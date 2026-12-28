# BIOBUZZ Driver and Robot Operator Guide

This is the operating guide for the team's current FTC BIOBUZZ TeleOp code. It
covers the driver controls, operator-visible automation, safety behavior,
field-coordinate assumptions, and the places that must be configured before
using the robot on a competition field.

**Printable edition:** [Download the A4 PDF](driverinfo.pdf). The four figures
in this guide are newly redrawn vector diagrams; they are also included in the
PDF for printing.

> **Before driving:** the automatic launch positions are intentionally
> unconfigured. Scoring balls requires at least one measured pose for the
> selected alliance and current HIVE state in
> [`RobotConstants.java`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/config/RobotConstants.java).
> A recognized opponent ball can be rejected without a launch pose. Its low
> eject speed is an initial estimate and must be tuned on the secured robot.
> Scoring launches, auto-park, Garden approach, heading hold, and position hold
> require working and calibrated odometry.

## Contents

- [Quick start](#quick-start)
- [Controller diagrams](#controller-diagrams)
- [Controller mapping](#controller-mapping)
- [Driving modes](#driving-modes)
- [D-pad automation](#d-pad-automation)
- [Intake, aimer, and launch sequence](#intake-aimer-and-launch-sequence)
- [Emergency stop and fault recovery](#emergency-stop-and-fault-recovery)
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
4. Start with **L1 / left bumper (slow mode)** selected. Confirm the drivetrain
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

![PlayStation-style controller layout](doc/media/controller.svg)

### Drive behavior

![Direct-turn, point-heading, and position-hold behavior](doc/media/drive-controls.svg)

### Field and navigation references

![BIOBUZZ coordinate map; no drive route is implied](doc/media/field-layout.svg)

The field image is a visual reference, not a sensor map or a guarantee that an
automated route is clear. Actual field setup, tape, robots, and game elements
must be checked by the drive team.

## Controller mapping

Unless stated otherwise, driving and mechanism controls use **Gamepad 1**.
The global emergency-stop and reset gestures work on either gamepad. There is
no separate Gamepad 2 mechanism-control layout in this OpMode.

| Input | PlayStation label | Xbox label | Action |
| --- | --- | --- | --- |
| Left stick | Left stick | Left stick | Field-relative translation. Push up toward field -X for Blue or +X for Red. |
| Right stick, default mode | Right stick | Right stick | Turn left/right. The vertical axis is not used for direct turning. |
| Right stick, R3 mode | Right stick | Right stick | Point the robot toward the stick's field direction; see [Heading mode](#heading-mode-r3). |
| Left stick click | L3 | L3 | Toggle position-and-heading hold. |
| Right stick click | R3 | R3 | Toggle direct-turn / point-heading mode. |
| Left bumper | L1 | LB | Select reduced-speed driving. |
| Right bumper | R1 | RB | Select full-speed driving. |
| Cross | Cross | A | Start the launch sequence: align, aim, spin up, and feed up to four balls. |
| Square | Square | X | Toggle the intake. |
| Triangle | Triangle | Y | Run a short intake-reverse pulse. |
| Circle | Circle | B | Cancel the launch sequence or active drive assist; see [Cancel behavior](#button-behavior-notes). |
| D-pad left | Left | Left | Start the auto-park route. |
| D-pad right | Right | Right | Start the Garden approach route. |
| D-pad up | Up | Up | Pre-position at the nearest configured launch pose for the current HIVE state; does not launch. |
| D-pad down | Down | Down | Confirm/update the driver's HIVE-tip state. It does not touch the HIVE. |
| Both triggers on the same gamepad | L2 + R2 | LT + RT | Global emergency stop when both are held past the configured threshold. |
| Options | Options | Menu / Start | Toggle absolute (field-relative) and relative (robot-relative) translation. |
| Back / Share | Share | Back / View | Hold to clear global and subsystem emergency-stop latches. |

### Button behavior notes

- **L1 and R1 select manual speed; they do not need to be held.** L1 selects
  the reduced-speed setting and R1 selects full speed. Auto-drive uses its
  configured full-speed multiplier; the selected manual speed is restored
  after that task ends.
- **Options / Menu toggles the translation frame.** Absolute mode keeps the
  stick direction aligned to the field; relative mode moves in the robot's
  forward/strafe directions. This button does not clear an E-stop.
- **Circle / B cancels the active launch sequence first.** If no sequence is
  running, it cancels auto-drive, releases L3 position hold, or exits R3 heading
  mode. It does not stop the intake or clear an E-stop.
- **Cross / A runs the launch sequence.** The robot selects the nearest
  configured launch pose for the current HIVE orientation, aims, spins up,
  and feeds up to four balls. Circle / B, manual stick movement, a D-pad
  action, R3/L3 mode changes, or an emergency stop cancels the sequence.
- **D-pad Up is only a positioning action.** It drives to a launch pose but
  does not aim, feed, or fire.
- **D-pad controls are actions, not team or position selectors.** Alliance
  and start position are chosen by selecting the appropriate OpMode before
  pressing INIT/START.
- Button actions are edge-triggered: pressing and releasing is one action;
  holding a button generally does not repeat it. For D-pad Down, press once
  for each real, driver-coach-confirmed HIVE tip.

## Driving modes

### Translation frame: absolute or relative

The robot starts in the mode configured by
`FIELD_CENTRIC_DRIVE_DEFAULT` in `RobotConstants`. Press Options (PlayStation)
or Menu/Start (Xbox) to toggle modes. The Driver Station's **Drive frame**
status shows the selected mode.

- **Absolute (field-relative):** left-stick up/down commands motion along
  field X: toward `-X` for Blue and `+X` for Red. Left-stick left/right
  commands motion along field Y. Turning the robot does not change the
  direction a stick input moves it.
- **Relative (robot-relative):** left-stick up/down moves toward/away from
  the robot's front, and left-stick left/right strafes relative to the robot.
- Right-stick left/right commands rotation. Right-stick up/down has no direct
  turn function in this mode.
- Absolute mode uses odometry heading. If odometry is unavailable, it falls
  back to relative translation and the status reports that fallback.
- The code applies a small stick deadzone and rescales input outside that
  deadzone. Small accidental stick drift should not move the robot.
- L1 selects reduced manual speed; R1 selects full manual speed.

### Heading mode (R3)

Press R3 to switch between direct-turn mode and heading mode. The mode remains
selected until R3 is pressed again.

- Move the right stick away from center to choose a desired **field heading**.
  The robot turns toward that direction using its heading controller.
- The left stick continues to translate using the selected absolute or
  relative frame; R3 changes the right-stick function, not the translation
  controls.
- Centering the right stick leaves the last heading target in place, so the
  robot attempts to maintain that heading while the left stick drives.
- This mode requires valid odometry/heading data.
- A heading target is an angle, not a destination. The mode does not drive the
  robot to a field coordinate.

### Position-and-heading hold (L3)

Press L3 while stopped at the desired location to capture the current
odometry position and heading. The robot then applies bounded correction
based on the difference between the captured pose and its estimated current
pose.

- The hold can resist some external displacement by driving back toward the
  captured pose; it is **not a basic fixed-output PID lock**.
- The controller detects displacement through odometry. There is no force or
  contact sensor, so it cannot identify who or what pushed the robot, and it
  cannot guarantee that holding is safe against every obstruction.
- Press L3 again to disable hold. Manual stick input is ignored while hold is
  active; a valid automated drive task disables hold when it starts.
- Do not use it to brace against another robot, a field structure, or a person.
  It can command the wheels while correcting its estimated position.
- Test it on a clear field at low speed. Disable it immediately if the robot
  moves unexpectedly or the odometry estimate is unreliable.

## D-pad automation

These are preconfigured drive tasks. They require a valid alliance,
the expected odometry hardware, a useful pose estimate, and a field path that
is clear. They are not substitutes for a driver watching the robot.

| D-pad | Task | Current behavior |
| --- | --- | --- |
| Left | Auto-park | Drives toward the configured alliance Loading Zone target. Reaching the target is not a guarantee of official scoring; confirm the whole robot/zone position at match end. |
| Right | Garden approach | Drives toward a Garden staging pose. It does not collect, score, or place a game element. |
| Up | Nearest launch pose | Drives to the nearest configured launch pose for the current HIVE state. |
| Down | HIVE state confirmation | Toggles the software's HIVE orientation state after the drive coach confirms a legal tip. It does not sense a tip and does not command contact with the HIVE. |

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
- Moving the left stick cancels the active auto-drive so the driver can take
  over. Other drive-mode changes, a new D-pad task, an emergency stop, or an
  invalid navigation state can also stop/cancel the task. Circle / B cancels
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

### Launch sequence (Cross / A)

- Press Cross / A once to start the nonblocking launch sequence. For scoring,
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
- Circle / B cancels safely. Stick movement, a D-pad action, changing R3/L3
  modes, and the global emergency stop also cancel it. The launch sequence
  controls the drivetrain while active; do not approach the robot or launcher.
- D-pad Up only pre-positions the robot. It does not start the flywheel or feed
  a ball.
- If the flywheel has latched an automatic subsystem stop, the first Cross / A
  press clears that latch and does not launch. Inspect the fault before
  pressing Cross / A again.

### Intake (Square / X and Triangle / Y)

- Press Square / X to toggle the intake on or off.
- Press Triangle / Y for a short reverse pulse to clear or reposition a game
  element. If the intake was off, this action enables it before running the
  reverse pulse.
- The intake controller monitors motor speed and can automatically try a
  bounded reverse/super-speed recovery when it detects a jam. If recovery
  fails or a configured hardware fault occurs, it can latch an intake
  emergency stop.
- If the intake has latched a stop, the first Square / X press clears the
  latch and leaves the intake off. Check for a jam or hardware issue before
  using Square / X again.

### Aimer and ball-color detection

The aimer uses its color sensor to classify incoming game elements:

- Recognized alliance-color large balls select the large-ball guide position.
- Yellow small balls select the small-ball guide position.
- An opponent-color large ball does not cause the Aimer itself to change
  position. The launch sequence commands the wide guide opening and low-speed
  ejection for a recognized opponent ball.
- If the reading is too dim, weak, or ambiguous, the sensor may report
  `UNKNOWN`; the aimer then has no reliable new classification to act on.

The launch sequence requires a known ball classification. Sensor readings can
still be wrong or stale; the operator must verify the ball and follow the
manual and team procedures.

## Emergency stop and fault recovery

### Global emergency stop gesture

Hold **both triggers on the same gamepad** (L2 + R2, or LT + RT). Both trigger
values must exceed the configured 85% threshold for at least 150 ms. Either
Gamepad 1 or Gamepad 2 can trigger it.

The global E-stop latches. While latched, ordinary driving and mechanism
commands are blocked and the drivetrain, intake, and flywheel motors covered
by this TeleOp are commanded off. It is not a substitute for disconnecting
robot power, and it should not be assumed to disable every servo or external
device. Use the team's physical power-disconnect procedure if the robot is
unsafe.

### Clearing a stop

Hold **Back / Share** on either gamepad for at least 500 ms. This clears the
global latch and subsystem E-stop latches. Normal control resumes as soon as
the global latch clears. Keep the sticks centered and buttons released while
resetting; any held manual input can command the robot immediately afterward.

Some subsystem buttons have a cautious first-press behavior:

- If the flywheel E-stop is latched, the first Cross / A press clears it but
  does not start the launch sequence.
- If the intake E-stop is latched, the first Square / X press clears it but
  leaves the intake off.
- Inspect the mechanism and the reported reason before commanding it again.

Starting a new OpMode initializes the software's stop/fault state. This is
not a repair: find and correct the cause before restarting or enabling the
robot.

### Controller rumble alerts

Both gamepads give **three rumble blips** when a new motor warning/error or
global/subsystem E-stop is reported. A short, softer pulse on both controllers
means L3 position hold is ignoring stick movement. That lock pulse happens
once while input remains blocked; release the sticks before another pulse can
occur. Fault alerts take priority over a lock pulse.

Rumble is an attention cue, not a diagnosis or a safety cutoff. Read the
Driver Station alert and follow the stop procedure above. Controller hardware
or connection settings may not support vibration.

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

Circle / B is no longer an odometry reset. No pose-reset control is exposed in
normal TeleOp, to prevent accidental loss of localization. Use a deliberate
team-approved localization procedure if the pose estimate must be corrected.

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
| Unknown fallback | Same as position 2 | Same as position 2 |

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
  element into an upward-facing CELL. D-pad Down is only a human-confirmed
  software state update after a legal tip.

### Field features used by the code

The following are coordinate references from the project field model. They
are approximate feature centers, not robot driving targets.

| Feature | Approximate center `(X, Y)` |
| --- | --- |
| Field center / HIVE frame | `(0, 0)` |
| Blue HIVE CELL | `(32.41, -23.88)` cm |
| Red HIVE CELL | `(-32.41, 23.88)` cm |
| Blue side-wall FLOWER | `(182.88, -58.93)` cm |
| Red side-wall FLOWER | `(-182.88, 58.93)` cm |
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
Enter measured values in
[`RobotConstants.java`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/config/RobotConstants.java),
in the `BLUE_LAUNCH_POSITIONS` and `RED_LAUNCH_POSITIONS` arrays.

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

Blue and Red require separately measured alliance poses. Until all desired
entries are valid finite coordinates, the corresponding D-pad Up selection
may be unavailable. Invalid/unconfigured entries are skipped; if neither pose
for the current HIVE state is usable, the robot reports the issue instead of
starting the drive.

When D-pad Up is pressed, the code chooses the nearer configured pose in the
active pair based on estimated position. Invalid entries are skipped; if only
one pose in the pair is configured, that one is used. Heading is not used to
decide which pose is nearer; the heading is used as the pose target after
selection. Configure both entries in each pair to make the two-option
selection useful, and all four per alliance to support both HIVE states.

D-pad Down flips the software's HIVE-state flag between the two pairs. The
program does **not** observe or infer a HIVE tip. The drive coach must confirm
that a legal tip occurred, then press Down once. If the HIVE tips again, press
Down once again to switch back to the other pair. A wrong confirmation makes
D-pad Up choose from the wrong pair.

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
  D-pad Up. Stop if motion and telemetry disagree; do not retry an unexplained
  blocked or failed path.

## Further reading

- [`field-reference.md`](doc/field-reference.md) records field coordinates
  and manual-specific notes.
- [`software-guide.md`](doc/software-guide.md) describes the robot software
  and subsystems. Source links are included next to the relevant settings and
  controls above.
