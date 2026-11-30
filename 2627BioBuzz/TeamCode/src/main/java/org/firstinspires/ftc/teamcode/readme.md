# TeamCode package

This package contains the BIOBUZZ team robot software. It is not an empty
sample module: team OpModes, hardware configuration, robot subsystems, and
support utilities are organized here.

Start with the repository's [software guide](../../../../../../../../doc/software-guide.md)
for setup, architecture, hardware names, drive modes, safety, and development
workflow. See the [driver controls reference](../../../../../../../../driverinfo.md)
for gamepad and field-position information.

## Package layout

- `config/` — `HardwareNames` and `RobotConstants`.
- `opmodes/teleop/` — shared driver-controlled mode and alliance/position launchers.
- `opmodes/auto/` — autonomous launchers, timed leave routine, and AprilTag demo.
- `robot/` — central `RobotHardware`, subsystems, odometry, and diagnostics.
- `util/` — shared buttons, E-stop, motor fault, PID, and timing utilities.

New OpModes should use the existing subsystem and monitoring patterns where
appropriate. Check hardware readiness and test safely before enabling a mode
for team use.
