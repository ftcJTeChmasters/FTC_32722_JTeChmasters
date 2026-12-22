package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.config.RobotConstants;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;
import org.firstinspires.ftc.teamcode.robot.debug.RobotMonitor;
import org.firstinspires.ftc.teamcode.robot.subsystems.Aimer;
import org.firstinspires.ftc.teamcode.util.ButtonUtils;

/**
 * TeleOp mode for driver-controlled operation.
 * <p>
 * Emergency Stop (PlayStation layout):
 * <ul>
 *   <li>Hold both triggers (L2 + R2 > 85% for 150ms): GLOBAL E-STOP (all motors off)</li>
 *   <li>Hold SHARE (0.5s): clear global & subsystem E-Stops</li>
 * </ul>
 * <p>
 * Drive controls depend on {@link RobotConstants#MECANUM_DRIVE_INSTALLED};
 * odometry pose reset is available when {@link RobotConstants#ODOMETRY_INSTALLED}:
 * <ul>
 *   <li>Mecanum drive: Left stick = forward/strafe, Right stick X = turn</li>
 *   <li>Tank drive: Left stick Y = left drive, Right stick Y = right drive</li>
 *   <li>Circle: reset odometry when odometry is installed</li>
 * </ul>
 * <p>
 * Mechanism controls:
 * <ul>
 *   <li>Square (X): toggle intake enabled/disabled (or clear intake Auto E-Stop)</li>
 *   <li>Triangle (Y): trigger intake reverse (jam clearing)</li>
 *   <li>R1 (Right Bumper): set drive speed to fast (100%)</li>
 *   <li>L1 (Left Bumper): set drive speed to slow (50%)</li>
 *   <li>Cross (A): start the automatic launch sequence for up to four balls</li>
 * </ul>
 * <p>
 * Aimer controls:
 * <ul>
 *   <li>D-Pad UP: set aimer to large ball position (blue/red balls)</li>
 *   <li>D-Pad DOWN: set aimer to small ball position (yellow balls)</li>
 *   <li>D-Pad LEFT: toggle auto-detect on/off</li>
 *   <li>D-Pad RIGHT: toggle team color (BLUE/RED alliance)</li>
 * </ul>
 */
@TeleOp(name = "Driver Controlled")
public class DriverControlled extends LinearOpMode {

    private final RobotHardware robot = new RobotHardware(this);
    private final RobotMonitor monitor = new RobotMonitor(this, robot);
    private ButtonUtils pad1;

    @Override
    public void runOpMode() {
        monitor.init();
        robot.driveTrain.initAutoDrive();
        applyConfiguredStartPose();
        pad1 = new ButtonUtils(gamepad1);

        waitForStart();
        monitor.start();

        while (opModeIsActive()) {
            pad1.update();

            if (monitor.pollEmergencyStop()) {
                robot.launchSequence.cancel();
            } else {
                if (pad1.pressed(ButtonUtils.Button.A)) {
                    robot.launchSequence.start();
                }

                if (!robot.launchSequence.isActive()) {
                    if (RobotConstants.MECANUM_DRIVE_INSTALLED) {
                        double forward = applyDeadzone(-gamepad1.left_stick_y, RobotConstants.GAMEPAD_DEADZONE);
                        double strafe = applyDeadzone(gamepad1.left_stick_x, RobotConstants.GAMEPAD_DEADZONE);
                        double turn = applyDeadzone(gamepad1.right_stick_x, RobotConstants.GAMEPAD_DEADZONE);
                        robot.driveTrain.setMecanumPowers(forward, strafe, turn);
                    } else {
                        double leftPower = applyDeadzone(-gamepad1.left_stick_y, RobotConstants.GAMEPAD_DEADZONE);
                        double rightPower = applyDeadzone(-gamepad1.right_stick_y, RobotConstants.GAMEPAD_DEADZONE);
                        robot.driveTrain.setPowers(leftPower, rightPower);
                    }

                    if (RobotConstants.ODOMETRY_INSTALLED && pad1.pressed(ButtonUtils.Button.B)) {
                        robot.driveTrain.resetOdometry();
                    }

                    if (pad1.pressed(ButtonUtils.Button.X)) {
                        robot.intake.toggle();
                    }

                    if (pad1.pressed(ButtonUtils.Button.Y)) {
                        robot.intake.triggerReverse();
                    }

                    if (pad1.pressed(ButtonUtils.Button.RIGHT_BUMPER)) {
                        robot.driveTrain.setSpeedMultiplier(RobotConstants.FAST_SPEED_MULTIPLIER);
                    }
                    if (pad1.pressed(ButtonUtils.Button.LEFT_BUMPER)) {
                        robot.driveTrain.setSpeedMultiplier(RobotConstants.SLOW_SPEED_MULTIPLIER);
                    }

                    if (pad1.pressed(ButtonUtils.Button.DPAD_UP)) {
                        robot.aimer.setLargeBallPosition();
                    }
                    if (pad1.pressed(ButtonUtils.Button.DPAD_DOWN)) {
                        robot.aimer.setSmallBallPosition();
                    }
                    if (pad1.pressed(ButtonUtils.Button.DPAD_LEFT)) {
                        robot.aimer.setAutoDetectEnabled(!robot.aimer.isAutoDetectEnabled());
                    }
                    if (pad1.pressed(ButtonUtils.Button.DPAD_RIGHT)) {
                        Aimer.setTeamColorBlue(!Aimer.isTeamColorBlue());
                    }
                }
            }

            monitor.update();
        }

        robot.launchSequence.cancel();
        robot.driveTrain.stopImmediately();
        robot.flyWheel.stop();
        monitor.stop();
    }

    private void applyConfiguredStartPose() {
        double[] startPose = getConfiguredStartPose();
        if (startPose == null) {
            return;
        }
        if (startPose.length < RobotConstants.FIELD_POSE_COORDINATE_COUNT) {
            throw new IllegalStateException("Configured TeleOp start pose must contain X, Y, and heading");
        }

        if (robot.driveTrain.getOdometry() == null) {
            monitor.setDriverStationExtra("StartPose", "Not applied: odometry is disabled");
            telemetry.addLine("Start pose not applied: odometry is disabled.");
        } else {
            robot.driveTrain.getOdometry().setPose(startPose[0], startPose[1], startPose[2]);
            String pose = String.format(
                    "Robot center X=%.1f Y=%.1f H=%.1f",
                    startPose[0],
                    startPose[1],
                    startPose[2]
            );
            monitor.setDriverStationExtra("StartPose", pose);
            telemetry.addLine("Start pose set: " + pose);
        }
        telemetry.update();
    }

    /** Returns the field pose to apply after robot hardware has initialized, if configured. */
    protected double[] getConfiguredStartPose() {
        return null;
    }

    /**
     * Applies a deadzone to a joystick value and rescales the active range to [0, 1].
     *
     * @param value    raw joystick value (-1.0 to 1.0)
     * @param deadzone deadzone threshold (0.0 to 1.0)
     * @return value with deadzone applied, or 0 if within deadzone
     */
    private static double applyDeadzone(double value, double deadzone) {
        if (Math.abs(value) < deadzone) {
            return 0.0;
        }
        return (value > 0)
                ? (value - deadzone) / (1.0 - deadzone)
                : (value + deadzone) / (1.0 - deadzone);
    }
}