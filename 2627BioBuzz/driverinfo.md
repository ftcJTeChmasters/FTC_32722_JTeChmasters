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
| **3** | D-pad | `gamepad.dpad_up/down/left/right` | Up: large-ball aimer position. Down: small-ball position. Left: toggle color auto-detection. Right: toggle alliance color. |
| **4** | Left stick / L3 | `gamepad.left_stick_x`, `gamepad.left_stick_y` | Tank mode: Y drives the left side. Mecanum mode: Y drives forward/back and X strafes. L3 press is unused. |
| **5** | SHARE / back | `gamepad.back` | Hold for 500 ms to clear the global and all subsystem E-stop latches. |
| **6** | OPTIONS / start | `gamepad.start` | Not assigned by team code. The Driver Station may use it for gamepad assignment. |
| **7** | R2 trigger | `gamepad.right_trigger` | With L2, hold both triggers above 85% for 150 ms to latch the global E-stop. |
| **8** | R1 / right bumper | `gamepad.right_bumper` | Select full drive speed (100%). The selection remains until L1 is pressed. |
| **9** | Triangle | `gamepad.y` | Trigger a short intake reverse pulse to clear a jam. |
| **10** | Circle | `gamepad.b` | When odometry is installed, reset the estimated pose to `(0, 0, 0°)`. |
| **11** | Cross | `gamepad.a` | Toggle the flywheel. If its automatic E-stop is latched, the first press clears the latch and leaves the flywheel off. |
| **12** | Square | `gamepad.x` | Toggle the intake. If its automatic E-stop is latched, the first press clears the latch and leaves the intake off. |
| **13** | Right stick / R3 | `gamepad.right_stick_x`, `gamepad.right_stick_y` | Mecanum mode: X turns. Tank mode: Y drives the right side. R3 press is unused. |

The joystick deadzone is 5%. In mecanum mode, positive left-stick Y input is
forward (the raw SDK Y value is inverted), positive left-stick X is rightward
strafe, and positive right-stick X is clockwise/right turn.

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

The D-pad up/down controls set the servo target to the configured large- or
small-ball position. Current configured values are `0.3` (large blue/red
balls) and `0.5` (small yellow balls); confirm these positions on the physical
robot before use.

D-pad left toggles automatic color-based position selection. D-pad right
toggles the assumed alliance color. Automatic detection uses the configured
HSV hue, saturation, and brightness thresholds. An opponent-colored large
ball does **not** move the aimer, but the code does not prevent the flywheel
from running or otherwise enforce a shooting restriction.

The alliance-specific TeleOp entries set the alliance color automatically and
initialize odometry from the selected start position before the match starts.
This only sets the estimated pose; it does not move the robot.
The generic **Driver Controlled** entry uses the default value (Blue) until
changed with D-pad right.

## Drive modes

Drive and odometry are selected independently by `MECANUM_DRIVE_INSTALLED` and
`ODOMETRY_INSTALLED` in
[`RobotConstants.java`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/config/RobotConstants.java).

- **Current configuration:** tank drive (`MECANUM_DRIVE_INSTALLED = false`)
  with odometry (`ODOMETRY_INSTALLED = true`). Left stick Y controls the left
  motor and right stick Y controls the right motor. Circle resets the
  odometry pose; the current pose is shown in Driver Station telemetry.
- **Mecanum drive:** set `MECANUM_DRIVE_INSTALLED = true` after configuring
  all four mecanum motors. Left stick controls forward/back and strafe; right
  stick X controls turn. Odometry can be enabled separately and requires both
  tracking pods and the configured Control Hub IMU.

Do not enable mecanum mode until its hardware is installed, mapped, and tested.
More on this configuration and the field coordinate convention is in the
[software guide](doc/software-guide.md#4-hardware-configuration).

### Stick directions at a glance

The sketches show the direction to push the stick and the resulting robot
motion. They are robot-centric: turning the robot does not change what
forward/left/right mean to these controls.

**Current drive: tank (`MECANUM_DRIVE_INSTALLED = false`)**

![Tank drive stick directions](doc/media/drive-controls.svg)

**Mecanum drive (`MECANUM_DRIVE_INSTALLED = true`)**

The second panel of the same diagram shows forward, strafe, and turn inputs.

The diagrams assume the motor directions and mecanum wheel layout have been
configured correctly. Lift the robot before the first powered direction test.

## Field coordinate convention

Field coordinates below use inches and degrees; the robot code stores and
updates poses in centimeters and degrees:

- `(0, 0)` is the field center.
- `+X` points toward the Blue alliance wall; `-X` points toward the Red wall.
- `+Y` points toward the far wall; `-Y` points toward the audience wall.
- Heading `0°` points along `+X`; positive heading is counter-clockwise.
- Field dimensions are represented as 144 by 144 inches, with the perimeter
  at approximately `X = ±72` and `Y = ±72`.

![Field coordinate system, candidate start locations, and conceptual autonomous route](doc/media/field-layout.svg)

The map is **not to scale**. Its outlined candidate locations are field
references, not the exact configured start poses in the table below. Verify
candidate locations and actual field rules before use.

The route arrows show the waypoint sequence encoded by `AutoLauncher`, not a
field-validated path. It requires both mecanum drive and odometry, and is not
executable with the current tank-drive configuration.

The configured alliance start poses are stored in centimeters and shown here
in inches in
[`RobotConstants.java`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/config/RobotConstants.java):

| Alliance | Position 1 (X, Y, heading) | Position 2 (X, Y, heading) | Position 3 (X, Y, heading) | Unknown (X, Y, heading) |
| --- | --- | --- | --- | --- |
| Blue | `(77.5", -48", 0°)` | `(77.5", -36", 0°)` | `(77.5", -24", 0°)` | `(77.5", -36", 0°)` |
| Red | `(-77.5", 24", 180°)` | `(-77.5", 36", 180°)` | `(-77.5", 48", 180°)` | `(-77.5", 36", 180°)` |

Alliance-specific TeleOp and Auto launcher entries initialize odometry from
these configured poses; they do not physically move the robot. These are
software pose assumptions, not sensor-derived localization. Verify the
robot's actual placement and odometry calibration before relying on them.

## Keeping this reference current

When bindings change, update this file alongside
[`DriverControlled.java`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/teleop/DriverControlled.java).
Also check the alliance-specific launcher classes and E-stop handling in
[`RobotMonitor.java`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/debug/RobotMonitor.java).
