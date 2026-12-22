package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.config.RobotConstants;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;
import org.firstinspires.ftc.teamcode.robot.debug.RobotMonitor;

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
            telemetry.addLine("D-pad left: Blue | D-pad right: Red");
            telemetry.addLine("Place robot at that alliance's Position 1, then press START.");
            telemetry.addLine("Coordinates are robot-center X/Y in cm, heading in degrees.");
            telemetry.addLine("After START, drive to a shooting position; D-pad up/down selects slot, A records it.");
            telemetry.addLine("Captured rows are displayed for copying into RobotConstants; they are not saved automatically.");
            double[] startPose = blueAlliance
                    ? RobotConstants.BLUE_START_POS_1
                    : RobotConstants.RED_START_POS_1;
            telemetry.addData(
                    "Position 1 center",
                    String.format(
                            Locale.US,
                            "X %.2f cm, Y %.2f cm, H %.1f deg",
                            startPose[0],
                            startPose[1],
                            startPose[2]
                    )
            );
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
            return;
        }

        double[] startPose = blueAlliance
                ? RobotConstants.BLUE_START_POS_1
                : RobotConstants.RED_START_POS_1;
        robot.driveTrain.getOdometry().setPose(startPose[0], startPose[1], startPose[2]);
        monitor.setDriverStationExtra(
                "CalibrationStart",
                blueAlliance ? "Blue Position 1 robot-center pose" : "Red Position 1 robot-center pose"
        );

        waitForStart();
        if (isStopRequested()) {
            return;
        }
        monitor.start();

        int launchPositionCount = blueAlliance
                ? RobotConstants.BLUE_LAUNCH_POSITIONS.length
                : RobotConstants.RED_LAUNCH_POSITIONS.length;
        double[][] capturedPositions = new double[launchPositionCount][RobotConstants.FIELD_POSE_COORDINATE_COUNT];
        boolean[] hasCapturedPosition = new boolean[launchPositionCount];
        int selectedPosition = 0;
        boolean previousDpadUp = false;
        boolean previousDpadDown = false;
        boolean previousA = false;

        while (opModeIsActive()) {
            if (monitor.pollEmergencyStop()) {
                robot.driveTrain.stopImmediately();
            } else if (robot.driveTrain.isMecanumInstalled()) {
                if (gamepad1.right_bumper) {
                    robot.driveTrain.setSpeedMultiplier(RobotConstants.FAST_SPEED_MULTIPLIER);
                } else if (gamepad1.left_bumper) {
                    robot.driveTrain.setSpeedMultiplier(RobotConstants.SLOW_SPEED_MULTIPLIER);
                }

                robot.driveTrain.setMecanumPowers(
                        applyDeadzone(-gamepad1.left_stick_y),
                        applyDeadzone(gamepad1.left_stick_x),
                        applyDeadzone(gamepad1.right_stick_x)
                );
            } else {
                robot.driveTrain.setPowers(
                        applyDeadzone(-gamepad1.left_stick_y),
                        applyDeadzone(-gamepad1.right_stick_y)
                );
            }

            if (gamepad1.dpad_up && !previousDpadUp) {
                selectedPosition = (selectedPosition + 1) % launchPositionCount;
            } else if (gamepad1.dpad_down && !previousDpadDown) {
                selectedPosition = (selectedPosition + launchPositionCount - 1) % launchPositionCount;
            }

            if (gamepad1.a && !previousA) {
                capturedPositions[selectedPosition][0] = robot.driveTrain.getPoseX();
                capturedPositions[selectedPosition][1] = robot.driveTrain.getPoseY();
                capturedPositions[selectedPosition][2] = robot.driveTrain.getHeadingDegrees();
                hasCapturedPosition[selectedPosition] = true;

                String alliancePositions = blueAlliance ? "BLUE_LAUNCH_POSITIONS" : "RED_LAUNCH_POSITIONS";
                monitor.setDriverStationExtra(
                        "Captured Launch Slot " + (selectedPosition + 1),
                        String.format(
                                Locale.US,
                                "%s[%d] row: {%.2f, %.2f, %.1f},",
                                alliancePositions,
                                selectedPosition,
                                capturedPositions[selectedPosition][0],
                                capturedPositions[selectedPosition][1],
                                capturedPositions[selectedPosition][2]
                        )
                );
            }

            previousDpadUp = gamepad1.dpad_up;
            previousDpadDown = gamepad1.dpad_down;
            previousA = gamepad1.a;

            monitor.setDriverStationExtra(
                    "CalibrationSlot",
                    String.format(
                            Locale.US,
                            "%s slot %d of %d - D-pad up/down selects, A captures",
                            blueAlliance ? "Blue" : "Red",
                            selectedPosition + 1,
                            launchPositionCount
                    )
            );
            monitor.setDriverStationExtra(
                    "CalibrationPose",
                    String.format(
                            Locale.US,
                            "Robot center: X %.2f cm (%.2f in), Y %.2f cm (%.2f in), H %.1f deg",
                            robot.driveTrain.getPoseX(),
                            robot.driveTrain.getPoseX() / RobotConstants.INCHES_TO_CM,
                            robot.driveTrain.getPoseY(),
                            robot.driveTrain.getPoseY() / RobotConstants.INCHES_TO_CM,
                            robot.driveTrain.getHeadingDegrees()
                    )
            );
            for (int position = 0; position < hasCapturedPosition.length; position++) {
                if (hasCapturedPosition[position]) {
                    monitor.setDriverStationExtra(
                            "Launch Position " + (position + 1),
                            String.format(
                                    Locale.US,
                                    "{%.2f, %.2f, %.1f}",
                                    capturedPositions[position][0],
                                    capturedPositions[position][1],
                                    capturedPositions[position][2]
                            )
                    );
                }
            }
            monitor.update();
        }

        robot.driveTrain.stopImmediately();
        monitor.stop();
    }

    private double applyDeadzone(double value) {
        return Math.abs(value) < RobotConstants.GAMEPAD_DEADZONE ? 0.0 : value;
    }
}
