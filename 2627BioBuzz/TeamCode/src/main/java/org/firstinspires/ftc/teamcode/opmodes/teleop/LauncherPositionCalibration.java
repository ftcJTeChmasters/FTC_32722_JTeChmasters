package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.config.RobotConstants;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;
import org.firstinspires.ftc.teamcode.robot.debug.RobotMonitor;
import org.firstinspires.ftc.teamcode.util.ButtonUtils;

import java.util.Locale;

@TeleOp(name = "Launcher Position Calibration", group = "Calibration")
public class LauncherPositionCalibration extends LinearOpMode {

    private final RobotHardware robot = new RobotHardware(this);
    private final RobotMonitor monitor = new RobotMonitor(this, robot);

    @Override
    public void runOpMode() {
        boolean blueAlliance = true;
        while (!isStarted() && !isStopRequested()) {
            if (gamepad1.dpad_left) {
                blueAlliance = true;
            } else if (gamepad1.dpad_right) {
                blueAlliance = false;
            }

            telemetry.addLine("Launcher Position Calibration");
            telemetry.addData("Alliance", blueAlliance ? "Blue" : "Red");
            telemetry.addLine("D-pad left: Blue corner | D-pad right: Red corner");
            telemetry.addLine("Press START, then drive to each launch position and record the displayed pose.");
            telemetry.update();
            idle();
        }
        if (isStopRequested()) {
            return;
        }

        RobotConstants.TEAM_COLOR_BLUE = blueAlliance;
        monitor.init();

        if (robot.driveTrain.getOdometry() == null) {
            telemetry.addLine("Calibration requires odometry, but no odometry is configured.");
            telemetry.update();
            monitor.stop();
            return;
        }

        double[] startPose = blueAlliance
                ? RobotConstants.BLUE_START_POS_1
                : RobotConstants.RED_START_POS_1;
        robot.driveTrain.getOdometry().setPose(startPose[0], startPose[1], startPose[2]);
        monitor.setDriverStationExtra("CalibrationStart", blueAlliance ? "Blue corner" : "Red corner");

        waitForStart();
        if (isStopRequested()) {
            monitor.stop();
            return;
        }
        monitor.start();
        ButtonUtils buttons = new ButtonUtils(gamepad1);

        while (opModeIsActive()) {
            buttons.update();
            if (monitor.pollEmergencyStop()) {
                robot.driveTrain.stopImmediately();
            } else {
                robot.aimer.setSmallBallPosition();
                if (gamepad1.right_bumper) {
                    robot.driveTrain.setSpeedMultiplier(RobotConstants.FAST_SPEED_MULTIPLIER);
                } else if (gamepad1.left_bumper) {
                    robot.driveTrain.setSpeedMultiplier(RobotConstants.SLOW_SPEED_MULTIPLIER);
                }
                if (buttons.pressed(ButtonUtils.Button.A)) {
                    robot.flyWheel.toggle();
                }

                robot.driveTrain.setMecanumPowers(
                        applyDeadzone(-gamepad1.left_stick_y),
                        applyDeadzone(gamepad1.left_stick_x),
                        applyDeadzone(gamepad1.right_stick_x)
                );
            } 

            monitor.setDriverStationExtra(
                    "CalibrationPose",
                    String.format(
                            Locale.US,
                            "X %.1f cm (%.1f in), Y %.1f cm (%.1f in), H %.1f deg",
                            robot.driveTrain.getPoseX(),
                            robot.driveTrain.getPoseX() / RobotConstants.INCHES_TO_CM,
                            robot.driveTrain.getPoseY(),
                            robot.driveTrain.getPoseY() / RobotConstants.INCHES_TO_CM,
                            robot.driveTrain.getHeadingDegrees()
                    )
            );
            monitor.update();
        }

        robot.driveTrain.stopImmediately();
        monitor.stop();
    }

    private double applyDeadzone(double value) {
        return Math.abs(value) < RobotConstants.GAMEPAD_DEADZONE ? 0.0 : value;
    }
}