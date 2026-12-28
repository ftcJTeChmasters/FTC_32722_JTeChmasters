package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.config.RobotConstants;
import org.firstinspires.ftc.teamcode.robot.BallLaunchSequence;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;
import org.firstinspires.ftc.teamcode.robot.debug.RobotMonitor;
import org.firstinspires.ftc.teamcode.robot.subsystems.DriveTrain;
import org.firstinspires.ftc.teamcode.util.ButtonUtils;
import org.firstinspires.ftc.teamcode.util.EmergencyStop;
import org.firstinspires.ftc.teamcode.util.MotorError;
import org.firstinspires.ftc.teamcode.util.MotorErrorTracker;

import java.util.Map;
import java.util.TreeSet;

@TeleOp(name = "Driver Controlled")
public class DriverControlled extends LinearOpMode {

    private static final double BLOCKED_INPUT_RUMBLE_INTENSITY = 0.35;
    private static final int BLOCKED_INPUT_RUMBLE_DURATION_MS = 120;
    private static final int FAULT_RUMBLE_BLIPS = 3;

    private final RobotHardware robot = new RobotHardware(this);
    private final RobotMonitor monitor = new RobotMonitor(this, robot);
    private BallLaunchSequence launchSequence;
    private ButtonUtils pad1;
    private boolean autoDriveReady;
    private boolean headingModeActive;
    private boolean positionHoldActive;
    private boolean hiveTipped;
    private boolean autoDriveSpeedSaved;
    private boolean positionHoldInputBlockedLastLoop;
    private double headingTargetDegrees;
    private double autoDrivePreviousSpeed;
    private String lastFaultRumbleSignature = "";

    @Override
    public void runOpMode() {
        monitor.init();
        launchSequence = new BallLaunchSequence(
                robot.aimer,
                robot.ballFeeder,
                robot.driveTrain,
                robot.flyWheel
        );
        autoDriveReady = robot.driveTrain.initAutoDrive();
        applyConfiguredStartPose();
        pad1 = new ButtonUtils(gamepad1);
        monitor.setDriverStationExtra(
                "Auto drive",
                autoDriveReady ? "Ready (reduced speed)" : "Unavailable: odometry/controllers not ready"
        );
        monitor.setDriverStationExtra("Right stick", "Turn");
        monitor.setDriverStationExtra("Position hold", "Off");
        monitor.setDriverStationExtra("Hive", "Initial orientation");

        waitForStart();
        monitor.start();

        while (opModeIsActive()) {
            pad1.update();

            if (monitor.pollEmergencyStop()) {
                if (launchSequence.isActive()) {
                    launchSequence.cancel();
                    monitor.setDriverStationExtra("Launch sequence", "Stopped by emergency stop");
                }
                positionHoldInputBlockedLastLoop = false;
            } else if (pad1.pressed(ButtonUtils.Button.B)) {
                cancelForegroundDriveAction();
                positionHoldInputBlockedLastLoop = false;
            } else {
                double forward = applyDeadzone(-gamepad1.left_stick_y, RobotConstants.GAMEPAD_DEADZONE);
                double strafe = applyDeadzone(gamepad1.left_stick_x, RobotConstants.GAMEPAD_DEADZONE);
                double rightX = applyDeadzone(gamepad1.right_stick_x, RobotConstants.GAMEPAD_DEADZONE);
                double rightY = applyDeadzone(gamepad1.right_stick_y, RobotConstants.GAMEPAD_DEADZONE);

                if (positionHoldActive && !robot.driveTrain.isPositionHoldActive()) {
                    positionHoldActive = false;
                    monitor.setDriverStationExtra("Position hold", "Off");
                }

                if (pad1.pressed(ButtonUtils.Button.RIGHT_STICK_BUTTON)) {
                    cancelLaunchSequence("Launch sequence cancelled by heading-mode change");
                    if (robot.driveTrain.canControlHeading()) {
                        cancelAutoDrive("Manual control");
                        headingModeActive = !headingModeActive;
                        headingTargetDegrees = robot.driveTrain.getHeadingDegrees();
                        robot.driveTrain.resetHeadingController();
                        monitor.setDriverStationExtra(
                                "Right stick",
                                headingModeActive ? "Point-to-heading" : "Turn"
                        );
                    } else {
                        monitor.setDriverStationExtra("Right stick", "Heading mode unavailable without odometry");
                    }
                }

                if (pad1.pressed(ButtonUtils.Button.LEFT_STICK_BUTTON)) {
                    cancelLaunchSequence("Launch sequence cancelled by position-hold change");
                    cancelAutoDrive("Position hold selected");
                    positionHoldActive = !positionHoldActive;
                    if (!robot.driveTrain.setPositionHoldEnabled(positionHoldActive)) {
                        positionHoldActive = false;
                        monitor.setDriverStationExtra("Position hold", "Unavailable: odometry not installed");
                    } else {
                        monitor.setDriverStationExtra(
                                "Position hold",
                                positionHoldActive ? "Holding captured pose" : "Off"
                        );
                    }
                }

                boolean dpadUp = pad1.pressed(ButtonUtils.Button.DPAD_UP);
                boolean dpadDown = pad1.pressed(ButtonUtils.Button.DPAD_DOWN);
                boolean dpadLeft = pad1.pressed(ButtonUtils.Button.DPAD_LEFT);
                boolean dpadRight = pad1.pressed(ButtonUtils.Button.DPAD_RIGHT);
                if (dpadUp || dpadDown || dpadLeft || dpadRight) {
                    cancelLaunchSequence("Launch sequence cancelled by D-pad action");
                    cancelAutoDrive("Changing automatic task");
                }

                int dpadPressCount = (dpadUp ? 1 : 0) + (dpadDown ? 1 : 0)
                        + (dpadLeft ? 1 : 0) + (dpadRight ? 1 : 0);
                if (dpadPressCount > 1) {
                    reportAutoDriveUnavailable("Press one D-pad direction at a time");
                } else if (dpadDown) {
                    hiveTipped = !hiveTipped;
                    monitor.setDriverStationExtra(
                            "Hive",
                            hiveTipped ? "Tipped (confirmed)" : "Initial orientation"
                    );
                    monitor.setCurrentTask("Hive tip recorded; shooting targets updated");
                } else if (dpadLeft) {
                    startAutoPark();
                } else if (dpadRight) {
                    startGardenDrive();
                } else if (dpadUp) {
                    startNearestLaunchPosition();
                }

                if (pad1.pressed(ButtonUtils.Button.A)) {
                    requestLaunchSequence();
                }

                if (pad1.pressed(ButtonUtils.Button.X)) {
                    robot.intake.toggle();
                }

                if (pad1.pressed(ButtonUtils.Button.Y)) {
                    robot.intake.triggerReverse();
                }

                if (pad1.pressed(ButtonUtils.Button.RIGHT_BUMPER)) {
                    if (autoDriveSpeedSaved) {
                        autoDrivePreviousSpeed = RobotConstants.FAST_SPEED_MULTIPLIER;
                    } else {
                        robot.driveTrain.setSpeedMultiplier(RobotConstants.FAST_SPEED_MULTIPLIER);
                    }
                }
                if (pad1.pressed(ButtonUtils.Button.LEFT_BUMPER)) {
                    if (autoDriveSpeedSaved) {
                        autoDrivePreviousSpeed = RobotConstants.SLOW_SPEED_MULTIPLIER;
                    } else {
                        robot.driveTrain.setSpeedMultiplier(RobotConstants.SLOW_SPEED_MULTIPLIER);
                    }
                }

                boolean joystickMoved = Math.abs(forward) > 0.0
                        || Math.abs(strafe) > 0.0
                        || Math.abs(rightX) > 0.0
                        || Math.abs(rightY) > 0.0;
                boolean blockedByPositionHold = positionHoldActive && joystickMoved;
                if (blockedByPositionHold && !positionHoldInputBlockedLastLoop) {
                    rumbleForBlockedMovement();
                }
                positionHoldInputBlockedLastLoop = blockedByPositionHold;

                if (launchSequence.isActive() && joystickMoved) {
                    cancelLaunchSequence("Launch sequence cancelled by manual stick input");
                }

                if (launchSequence.isActive()) {
                    updateLaunchSequence();
                } else {
                    if (robot.driveTrain.isAutoDriveActive() && joystickMoved) {
                        cancelAutoDrive("Auto drive cancelled by manual stick input");
                    }

                    if (robot.driveTrain.isAutoDriveActive()) {
                        boolean wasActive = robot.driveTrain.isAutoDriveActive();
                        robot.driveTrain.updateAutoDrive();
                        if (wasActive && !robot.driveTrain.isAutoDriveActive()) {
                            finishAutoDrive();
                        }
                    } else if (positionHoldActive) {
                        if (!robot.driveTrain.updatePositionHold()) {
                            positionHoldActive = false;
                        }
                    } else if (headingModeActive) {
                        if (Math.hypot(rightX, rightY) > 0.0) {
                            headingTargetDegrees = Math.toDegrees(Math.atan2(-rightY, rightX));
                        }
                        double turn = -robot.driveTrain.calculateHeadingHoldTurn(headingTargetDegrees);
                        robot.driveTrain.setMecanumPowers(forward, strafe, turn);
                    } else {
                        robot.driveTrain.setMecanumPowers(forward, strafe, rightX);
                    }
                }
            }

            if (autoDriveSpeedSaved && !robot.driveTrain.isAutoDriveActive()) {
                restoreAutoDriveSpeed();
            }

            monitor.update();
            alertOnNewFaults();
        }

        cancelLaunchSequence("OpMode stopped");
        cancelAutoDrive("OpMode stopped");
        robot.driveTrain.stopImmediately();
        robot.flyWheel.stop();
        monitor.stop();
    }

    private void startAutoPark() {
        if (!requireAutoDrive()) {
            return;
        }

        DriveTrain.Waypoint parkTarget = DriveTrain.Waypoint.fromArray(
                RobotConstants.TEAM_COLOR_BLUE ? RobotConstants.BLUE_PARK_POSE : RobotConstants.RED_PARK_POSE,
                "AllianceLoadingZone"
        );
        if (parkTarget == null) {
            reportAutoDriveUnavailable("Auto-park target is invalid");
            return;
        }

        double x = inches(RobotConstants.TEAM_COLOR_BLUE ? 48.0 : -48.0);
        double y = inches(RobotConstants.TEAM_COLOR_BLUE ? -36.0 : 36.0);
        double currentY = robot.driveTrain.getPoseY();
        boolean needsReturnRoute = RobotConstants.TEAM_COLOR_BLUE
                ? currentY > inches(-30.0)
                : currentY < inches(30.0);
        if (needsReturnRoute) {
            double approachX = inches(RobotConstants.TEAM_COLOR_BLUE ? 45.0 : -45.0);
            DriveTrain.Waypoint outsideHive = new DriveTrain.Waypoint(
                    approachX,
                    0.0,
                    RobotConstants.TEAM_COLOR_BLUE ? 180.0 : 0.0,
                    "ClearHiveApproach"
            );
            DriveTrain.Waypoint returnLane = new DriveTrain.Waypoint(
                    x,
                    y,
                    RobotConstants.TEAM_COLOR_BLUE ? 180.0 : 0.0,
                    "LoadingZoneLane"
            );
            startAutoDrive("Auto-parking in alliance Loading Zone", outsideHive, returnLane, parkTarget);
        } else {
            startAutoDrive("Auto-parking in alliance Loading Zone", parkTarget);
        }
    }

    private void startGardenDrive() {
        if (!requireAutoDrive()) {
            return;
        }

        boolean blue = RobotConstants.TEAM_COLOR_BLUE;
        DriveTrain.Waypoint gardenTarget = DriveTrain.Waypoint.fromArray(
                blue ? RobotConstants.BLUE_GARDEN_APPROACH_POSE : RobotConstants.RED_GARDEN_APPROACH_POSE,
                "AllianceGardenApproach"
        );
        if (gardenTarget == null) {
            reportAutoDriveUnavailable("Garden approach target is invalid");
            return;
        }

        double currentY = robot.driveTrain.getPoseY();
        boolean startsOnAllianceLoadingSide = blue ? currentY < 0.0 : currentY > 0.0;
        if (startsOnAllianceLoadingSide) {
            DriveTrain.Waypoint loadingLane = new DriveTrain.Waypoint(
                    inches(blue ? 48.0 : -48.0),
                    inches(blue ? -48.0 : 48.0),
                    blue ? 180.0 : 0.0,
                    "LoadingLane"
            );
            DriveTrain.Waypoint hiveClearance = new DriveTrain.Waypoint(
                    inches(blue ? 45.0 : -45.0),
                    0.0,
                    blue ? 90.0 : 270.0,
                    "ClearHiveApproach"
            );
            startAutoDrive("Driving to alliance Garden approach", loadingLane, hiveClearance, gardenTarget);
        } else {
            startAutoDrive("Driving to alliance Garden approach", gardenTarget);
        }
    }

    private void startNearestLaunchPosition() {
        if (!requireAutoDrive()) {
            return;
        }

        double[][] launchPositions = RobotConstants.TEAM_COLOR_BLUE
                ? RobotConstants.BLUE_LAUNCH_POSITIONS
                : RobotConstants.RED_LAUNCH_POSITIONS;
        int firstIndex = hiveTipped ? 2 : 0;
        DriveTrain.Waypoint nearest = null;
        double nearestDistance = Double.POSITIVE_INFINITY;
        for (int index = firstIndex; index < firstIndex + 2; index++) {
            DriveTrain.Waypoint candidate = DriveTrain.Waypoint.fromArray(
                    launchPositions[index],
                    String.format("LaunchPosition%d", index + 1)
            );
            if (candidate == null) {
                continue;
            }
            double distance = Math.hypot(
                    candidate.x - robot.driveTrain.getPoseX(),
                    candidate.y - robot.driveTrain.getPoseY()
            );
            if (distance < nearestDistance) {
                nearest = candidate;
                nearestDistance = distance;
            }
        }

        if (nearest == null) {
            reportAutoDriveUnavailable(
                    "Configure the two launch poses for the current Hive orientation in RobotConstants"
            );
            return;
        }
        startAutoDrive("Driving to nearest shooting position", nearest);
    }

    private void startAutoDrive(String task, DriveTrain.Waypoint... waypoints) {
        if (!requireAutoDrive()) {
            return;
        }

        robot.driveTrain.setPositionHoldEnabled(false);
        positionHoldActive = false;
        monitor.setDriverStationExtra("Position hold", "Off");
        autoDrivePreviousSpeed = robot.driveTrain.getSpeedMultiplier();
        autoDriveSpeedSaved = true;
        robot.driveTrain.setSpeedMultiplier(
                Math.min(autoDrivePreviousSpeed, RobotConstants.SLOW_SPEED_MULTIPLIER)
        );
        if (!robot.driveTrain.driveThroughPath(waypoints)) {
            restoreAutoDriveSpeed();
            reportAutoDriveUnavailable(robot.driveTrain.getLastAutoDriveError());
            return;
        }
        monitor.setDriverStationExtra("Auto drive", null);
        monitor.setCurrentTask(task);
    }

    private boolean requireAutoDrive() {
        if (autoDriveReady) {
            return true;
        }
        reportAutoDriveUnavailable("Automatic drive unavailable: odometry/controllers not ready");
        return false;
    }

    private void reportAutoDriveUnavailable(String message) {
        monitor.setCurrentTask("Auto task not started");
        monitor.setDriverStationExtra("Auto drive", message);
    }

    private void cancelAutoDrive(String reason) {
        if (robot.driveTrain.isAutoDriveActive()) {
            robot.driveTrain.stopAutoDrive();
            monitor.setCurrentTask(reason);
        }
        restoreAutoDriveSpeed();
    }

    private void finishAutoDrive() {
        restoreAutoDriveSpeed();
        if (robot.driveTrain.getLastAutoDriveResult() == DriveTrain.AutoDriveResult.SUCCESS) {
            monitor.setDriverStationExtra("Auto drive", null);
            monitor.setCurrentTask("Auto task completed");
        } else {
            String error = robot.driveTrain.getLastAutoDriveError();
            monitor.setDriverStationExtra("Auto drive", error);
            monitor.setCurrentTask("Auto task stopped: " + error);
        }
    }

    private void restoreAutoDriveSpeed() {
        if (autoDriveSpeedSaved) {
            robot.driveTrain.setSpeedMultiplier(autoDrivePreviousSpeed);
            autoDriveSpeedSaved = false;
        }
    }

    private void cancelForegroundDriveAction() {
        if (launchSequence.isActive()) {
            cancelLaunchSequence("Launch sequence cancelled by driver (Circle/B)");
        } else if (robot.driveTrain.isAutoDriveActive()) {
            cancelAutoDrive("Auto drive cancelled by driver");
            monitor.setDriverStationExtra("Auto drive", "Cancelled by driver (Circle/B)");
        } else if (positionHoldActive || robot.driveTrain.isPositionHoldActive()) {
            robot.driveTrain.setPositionHoldEnabled(false);
            positionHoldActive = false;
            monitor.setDriverStationExtra("Position hold", "Off");
            monitor.setCurrentTask("Position hold cancelled by driver");
        } else if (headingModeActive) {
            headingModeActive = false;
            robot.driveTrain.resetHeadingController();
            monitor.setDriverStationExtra("Right stick", "Turn");
            monitor.setCurrentTask("Heading mode cancelled by driver");
        } else {
            return;
        }

        robot.driveTrain.stopImmediately();
    }

    private void requestLaunchSequence() {
        if (launchSequence.isActive()) {
            return;
        }
        if (robot.flyWheel.isEStopped()) {
            robot.flyWheel.toggle();
            monitor.setDriverStationExtra(
                    "Launch sequence",
                    "Flywheel fault reset; inspect it, then press Cross/A again"
            );
            monitor.setCurrentTask("Flywheel fault reset; launch not started");
            return;
        }
        if (!autoDriveReady) {
            String error = "Launch sequence requires working odometry/controllers";
            monitor.setDriverStationExtra("Launch sequence", error);
            reportAutoDriveUnavailable(error);
            return;
        }

        cancelAutoDrive("Launch sequence started");
        if (positionHoldActive || robot.driveTrain.isPositionHoldActive()) {
            robot.driveTrain.setPositionHoldEnabled(false);
            positionHoldActive = false;
            monitor.setDriverStationExtra("Position hold", "Off");
        }
        if (headingModeActive) {
            headingModeActive = false;
            headingTargetDegrees = robot.driveTrain.getHeadingDegrees();
            robot.driveTrain.resetHeadingController();
            monitor.setDriverStationExtra("Right stick", "Turn");
        }
        positionHoldInputBlockedLastLoop = false;
        monitor.setDriverStationExtra("Launch sequence", "Starting");
        if (!launchSequence.start(hiveTipped)) {
            monitor.setDriverStationExtra("Launch sequence", launchSequence.getErrorMessage());
        }
    }

    private void cancelLaunchSequence(String reason) {
        if (launchSequence.isActive()) {
            launchSequence.cancel();
            monitor.setDriverStationExtra("Launch sequence", reason);
            monitor.setCurrentTask(reason);
        }
    }

    private void updateLaunchSequence() {
        launchSequence.update();
        if (launchSequence.isActive()) {
            return;
        }

        switch (launchSequence.getState()) {
            case COMPLETE:
                monitor.setDriverStationExtra(
                        "Launch sequence",
                        "Complete: " + launchSequence.getShotsFired() + " shots"
                );
                monitor.setCurrentTask("Launch sequence complete");
                break;
            case ERROR:
                monitor.setDriverStationExtra("Launch sequence", launchSequence.getErrorMessage());
                monitor.setCurrentTask("Launch sequence failed");
                break;
            case CANCELLED:
                monitor.setDriverStationExtra("Launch sequence", "Cancelled");
                break;
            default:
                break;
        }
    }

    private void rumbleForBlockedMovement() {
        if (!gamepad1.isRumbling()) {
            gamepad1.rumble(
                    BLOCKED_INPUT_RUMBLE_INTENSITY,
                    BLOCKED_INPUT_RUMBLE_INTENSITY,
                    BLOCKED_INPUT_RUMBLE_DURATION_MS
            );
        }
        if (!gamepad2.isRumbling()) {
            gamepad2.rumble(
                    BLOCKED_INPUT_RUMBLE_INTENSITY,
                    BLOCKED_INPUT_RUMBLE_INTENSITY,
                    BLOCKED_INPUT_RUMBLE_DURATION_MS
            );
        }
    }

    private void alertOnNewFaults() {
        String signature = getActiveFaultSignature();
        if (!signature.isEmpty() && !signature.equals(lastFaultRumbleSignature)) {
            gamepad1.stopRumble();
            gamepad2.stopRumble();
            gamepad1.rumbleBlips(FAULT_RUMBLE_BLIPS);
            gamepad2.rumbleBlips(FAULT_RUMBLE_BLIPS);
        }
        lastFaultRumbleSignature = signature;
    }

    private String getActiveFaultSignature() {
        TreeSet<String> activeFaults = new TreeSet<>();
        EmergencyStop emergencyStop = EmergencyStop.getInstance();

        if (emergencyStop.isGlobalEStopped()) {
            activeFaults.add("global:" + emergencyStop.getGlobalReason());
        }
        for (Map.Entry<String, String> entry : emergencyStop.getActiveSubsystemEStops().entrySet()) {
            activeFaults.add("subsystem:" + entry.getKey() + ":" + entry.getValue());
        }
        for (MotorError.MotorErrorReport report : MotorErrorTracker.getInstance().getActiveErrors()) {
            TreeSet<String> activeMotorErrors = new TreeSet<>();
            for (MotorError.ErrorType error : report.getActiveErrors()) {
                activeMotorErrors.add(error.name());
            }
            activeFaults.add(
                    "motor:" + report.getSubsystem() + "/" + report.getMotorName()
                            + ":" + report.getSeverity().name()
                            + ":" + activeMotorErrors
            );
        }

        return activeFaults.toString();
    }

    private static double inches(double value) {
        return value * RobotConstants.INCHES_TO_CM;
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
                    "Robot center X=%.1fcm Y=%.1fcm, heading=%.1f°",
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