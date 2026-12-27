# Driver Controls and Field Reference

![PlayStation controller reference](doc/media/controller.svg)

Use the numbered diagram to locate each physical control. Button names in the
FTC SDK are based on the logical gamepad layout, which is why PlayStation
Cross/Circle/Square/Triangle are named `a`/`b`/`x`/`y` in code.

Bindings below describe the shared [`DriverControlled` OpMode](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/teleop/DriverControlled.java).
The numbered diagram is a physical reference, not a promise that every
controller model labels its controls identically.

## Driver controls

Normal driving and mechanism buttons read **gamepad 1**. The global emergency
stop and reset gestures work on **either gamepad**.

| # | Physical control | FTC SDK field | Current action |
| :-: | --- | --- | --- |
| **1** | L2 trigger | `gamepad.left_trigger` | With R2, hold both triggers above 85% for 150 ms to latch the global E-stop. |
| **2** | L1 / left bumper | `gamepad.left_bumper` | Select slow drive speed (50%). The selection remains until R1 is pressed. |
| **3** | D-pad | `gamepad.dpad_up/down/left/right` | Up: drive to the nearest configured shooting pose for the current HIVE orientation. Down: confirm a HIVE TIP (driver coach confirms); update the next shooting-pose pair. Left: auto-park in the alliance LOADING ZONE. Right: drive to the alliance GARDEN approach. |
| **4** | Left stick / L3 | `gamepad.left_stick_x`, `gamepad.left_stick_y` | Y drives forward/back; X strafes. L3 toggles position-and-heading hold at the current pose. |
| **5** | SHARE / back | `gamepad.back` | Hold for 500 ms to clear the global and all subsystem E-stop latches. |
| **6** | OPTIONS / start | `gamepad.start` | Not assigned by team code. The Driver Station may use it for gamepad assignment. |
| **7** | R2 trigger | `gamepad.right_trigger` | With L2, hold both triggers above 85% for 150 ms to latch the global E-stop. |
| **8** | R1 / right bumper | `gamepad.right_bumper` | Select full drive speed (100%). The selection remains until L1 is pressed. |
| **9** | Triangle | `gamepad.y` | Trigger a short intake reverse pulse to clear a jam. |
| **10** | Circle | `gamepad.b` | When odometry is installed, reset the estimated pose to `(0, 0, 0°)`. |
| **11** | Cross | `gamepad.a` | Toggle the flywheel. If its automatic E-stop is latched, the first press clears the latch and leaves the flywheel off. |
| **12** | Square | `gamepad.x` | Toggle the intake. If its automatic E-stop is latched, the first press clears the latch and leaves the intake off. |
| **13** | Right stick / R3 | `gamepad.right_stick_x`, `gamepad.right_stick_y` | Default: X turns. R3 toggles point-to-heading mode: stick direction selects a field heading while the left stick drives. |

The joystick deadzone is 5%. Positive left-stick Y input is forward (the raw
SDK Y value is inverted), positive left-stick X is rightward strafe, and
positive right-stick X is clockwise/right turn in the default mode. In
point-to-heading mode, the right stick points to a field-relative heading and
the robot turns to that heading; returning the stick to center keeps the last
heading target.

## E-stop behavior

- **Global manual E-stop:** On either gamepad, hold both triggers past 85% for
  at least 150 ms. The drivetrain, flywheel, and intake are commanded off, and
  normal TeleOp controls are ignored while latched.
- **Reset:** Hold SHARE/back on either gamepad for 500 ms. This clears the
  global latch and all subsystem automatic E-stops. Release the control before
  trying to operate again.
- **Flywheel automatic E-stop:** Stall, encoder fault, or overcurrent can latch
  the flywheel off. Cross first clears the fault latch; press Cross again to
  run it.
- **Intake automatic E-stop:** Failed jam recovery, encoder fault, or
  overcurrent can latch the intake off. Square first clears the latch; press
  Square again to enable it.
- **Drivetrain automatic E-stop:** Sustained overcurrent can latch the drive
  off. A held SHARE/back reset clears it along with other E-stops.

E-stop thresholds and enable flags are configured in
[`RobotConstants.java`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/config/RobotConstants.java).
Always test safety controls with the robot lifted or otherwise secured before
driving.

## Aimer and color sensing

The aimer still uses automatic color-based ball-size selection; its mode is no
longer assigned to the D-pad. Alliance-specific TeleOp entries set the team
color automatically. Choose the correct alliance/position OpMode before the
match; the generic **Driver Controlled** entry defaults to Blue.

The launch-pose arrays in `RobotConstants.java` are intentionally unconfigured.
The manual gives field scoring rules, not a robot-specific firing pose. D-pad
Up reports that setup is required rather than moving to a guessed target until
the two launch poses for the current HIVE orientation have been measured and
entered for the selected alliance.

## Drive train

Odometry is independently controlled by `ODOMETRY_INSTALLED` in
[`RobotConstants.java`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/config/RobotConstants.java).

- The four-wheel mecanum drive uses left stick Y for forward/back, left stick
  X for strafe, and right stick X for turn.
- R3 toggles between direct turning and field-heading selection with the right
  stick. The left stick remains the translation control.
- L3 captures the current pose and applies bounded translation/heading
  corrections when odometry detects that the robot has been displaced. Press
  L3 again to disable hold. This is not a force sensor; calibrate odometry and
  test the hold behavior at low power before match use.
- Circle resets the estimated pose when odometry is installed.
- Odometry requires both tracking pods and the configured Control Hub IMU.
- D-pad Left returns toward the alliance LOADING ZONE, D-pad Right drives to a
  GARDEN staging pose, and D-pad Up drives to the nearest configured launch
  pose for the confirmed HIVE orientation. These are low-speed, odometry-based
  tasks; any stick input cancels auto-drive immediately. A blocked or failed
  path stops and reports the reason instead of trying an unverified route.
- D-pad Down is only an operator confirmation that a legal scoring-element
  launch tipped the HIVE. It does not command contact with or manipulation of
  the HIVE.

Verify motor direction and odometry calibration before driving. More on
hardware and field coordinates is in the
[software guide](doc/software-guide.md#4-hardware-configuration).

### Stick directions at a glance

The sketches show the direction to push the stick and the resulting robot
motion. They are robot-centric: turning the robot does not change what
forward/left/right mean to these controls.

![Mecanum drive stick directions](doc/media/drive-controls.svg)

The diagrams assume the motor directions and mecanum wheel layout have been
configured correctly. Lift the robot before the first powered direction test.

## Field coordinate convention

Field coordinates in code use centimeters and degrees. Each robot pose uses
the center of the 42 cm-long × 44 cm-wide chassis:

- `(0, 0)` is the field center.
- `+X` points toward the Blue alliance wall; `-X` points toward the Red wall.
- `+Y` points toward the far wall; `-Y` points toward the audience wall.
- Heading `0°` points along `+X`; positive heading is counter-clockwise.
  Blue starts face `180°` toward `-X`; Red starts face `0°` toward `+X`.
- Field dimensions are represented as 144 by 144 inches, with the perimeter
  at approximately `X = ±72` and `Y = ±72`.

![Field coordinate system, robot-center starts, and staging route](doc/media/field-layout.svg)

The diagram shows robot-center start poses and staging waypoints. Use the
tables and [`field-reference.md`](doc/field-reference.md) for the exact
coordinates, and verify the physical placement and field rules before use.

The route is a safe staging route, not a scoring routine. It requires
four-wheel mecanum drive and odometry and must be tested on the actual field.

The configured alliance start poses are stored in centimeters and shown here
in inches in
[`RobotConstants.java`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/config/RobotConstants.java):

| Alliance | Position 1 (X, Y, heading) | Position 2 (X, Y, heading) | Position 3 (X, Y, heading) | Unknown |
| --- | --- | --- | --- | --- |
| Blue | `(63.7", -48", 180°)` | `(63.7", -46", 180°)` | `(63.7", -44", 180°)` | Position 2 |
| Red | `(-63.7", 48", 0°)` | `(-63.7", 46", 0°)` | `(-63.7", 44", 0°)` | Position 2 |

The chassis edge aligns with the alliance wall; each pose is at the robot
center. Position numbers identify mirrored Blue/Red pairs, not left/right
positions. Alliance-specific TeleOp and Auto entries initialize odometry from
these poses but do not move or localize the robot. Verify actual placement and
odometry calibration before relying on them.

## Keeping this reference current

When bindings change, update this file alongside
[`DriverControlled.java`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/teleop/DriverControlled.java).
Also check the alliance-specific launcher classes and E-stop handling in
[`RobotMonitor.java`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/debug/RobotMonitor.java).
