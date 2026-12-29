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

import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import java.util.TreeSet;

@TeleOp(name = "Driver Controlled")
public class DriverControlled extends LinearOpMode {

    private final RobotHardware robot = new RobotHardware(this);
    private final RobotMonitor monitor = new RobotMonitor(this, robot);
    private BallLaunchSequence launchSequence;
    private ButtonUtils pad1;
    private boolean autoDriveReady;
    private boolean headingModeActive;
    private boolean positionHoldActive;
    private boolean fieldCentricDriveActive = RobotConstants.FIELD_CENTRIC_DRIVE_DEFAULT;
    private boolean odometryBypassed;
    private boolean hiveTipped;
    private boolean autoDriveSpeedSaved;
    private boolean positionHoldInputBlockedLastLoop;
    private boolean teleopParkDeadlineActive;
    private boolean teleopParkDeadlineAttempted;
    private double headingTargetDegrees;
    private double autoDrivePreviousSpeed;
    private double teleopParkEtaSeconds = Double.NaN;
    private long nextTeleopParkEtaUpdateMillis;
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
                autoDriveReady ? "Ready (configured speed)" : "Unavailable: odometry/controllers not ready"
        );
        updateDriveFrameTelemetry();
        monitor.setDriverStationExtra("Right stick", "Turn");
        monitor.setDriverStationExtra("Position hold", "Off");
        monitor.setDriverStationExtra("Hive", "Initial orientation");

        waitForStart();
        monitor.start();

        while (opModeIsActive()) {
            pad1.update();

            boolean emergencyStopped = monitor.pollEmergencyStop();
            if (!emergencyStopped) {
                maybeStartTeleopPark();
            }
            boolean safetyModifier = pad1.isDown(ButtonUtils.Button.LEFT_TRIGGER);
            boolean squarePressed = pad1.pressed(ButtonUtils.Button.X);
            boolean crossPressed = pad1.pressed(ButtonUtils.Button.A);
            if (!emergencyStopped && safetyModifier && squarePressed) {
                toggleOdometryBypass();
            }
            if (!emergencyStopped && safetyModifier && crossPressed) {
                if (squarePressed) {
                    monitor.setDriverStationExtra(
                            "Odometry reset",
                            "Skipped: press only L2 + Cross / LT + A"
                    );
                } else {
                    resetOdometryToParkingPose();
                }
            }
            robot.driveTrain.setVirtualWallOverrideActive(false);
            updateSafetyTelemetry();

            if (emergencyStopped) {
                if (launchSequence.isActive()) {
                    launchSequence.cancel();
                    monitor.setDriverStationExtra("Launch sequence", "Stopped by emergency stop");
                }
                if (teleopParkDeadlineActive) {
                    teleopParkDeadlineActive = false;
                    monitor.setCurrentTask("Timed park interrupted by emergency stop");
                }
                positionHoldInputBlockedLastLoop = false;
            } else if (teleopParkDeadlineActive) {
                updateTeleopPark();
            } else if (pad1.pressed(ButtonUtils.Button.B)) {
                cancelForegroundDriveAction();
                positionHoldInputBlockedLastLoop = false;
            } else {
                double forward = applyDeadzone(-gamepad1.left_stick_y, RobotConstants.GAMEPAD_DEADZONE);
                double strafe = applyDeadzone(gamepad1.left_stick_x, RobotConstants.GAMEPAD_DEADZONE);
                double rightX = applyDeadzone(gamepad1.right_stick_x, RobotConstants.GAMEPAD_DEADZONE);
                double rightY = applyDeadzone(gamepad1.right_stick_y, RobotConstants.GAMEPAD_DEADZONE);
                double fieldForwardX = forward * (RobotConstants.TEAM_COLOR_BLUE
                        ? RobotConstants.DRIVER_FORWARD_FIELD_X_BLUE_SIGN
                        : RobotConstants.DRIVER_FORWARD_FIELD_X_RED_SIGN);
                double fieldStrafeY = strafe * RobotConstants.DRIVER_STRAFE_FIELD_Y_SIGN;

                if (pad1.pressed(ButtonUtils.Button.START)) {
                    cancelLaunchSequence("Launch sequence cancelled by drive-frame change");
                    if (odometryBypassed || !robot.driveTrain.isOdometryReliable()) {
                        fieldCentricDriveActive = false;
                        monitor.setDriverStationExtra(
                                "Drive frame",
                                "Field-relative unavailable: odometry bypassed or unreliable"
                        );
                    } else {
                        fieldCentricDriveActive = !fieldCentricDriveActive;
                        updateDriveFrameTelemetry();
                    }
                }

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
                if (headingModeActive && !robot.driveTrain.canControlHeading()) {
                    headingModeActive = false;
                    robot.driveTrain.resetHeadingController();
                    monitor.setDriverStationExtra("Right stick", "Turn (odometry unavailable)");
                }

                if (pad1.pressed(ButtonUtils.Button.LEFT_STICK_BUTTON)) {
                    cancelLaunchSequence("Launch sequence cancelled by position-hold change");
                    cancelAutoDrive("Position hold selected");
                    positionHoldActive = !positionHoldActive;
                    if (!robot.driveTrain.setPositionHoldEnabled(positionHoldActive)) {
                        positionHoldActive = false;
                        monitor.setDriverStationExtra(
                                "Position hold",
                                "Unavailable: odometry bypassed or pose unreliable"
                        );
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

                if (crossPressed && !safetyModifier) {
                    requestLaunchSequence();
                }

                if (squarePressed && !safetyModifier) {
                    robot.intake.toggle();
                }

                if (pad1.pressed(ButtonUtils.Button.Y)) {
                    if (safetyModifier) {
                        boolean enabled = !robot.driveTrain.isTractionControlEnabled();
                        if (!robot.driveTrain.setTractionControlEnabled(enabled)) {
                            monitor.setDriverStationExtra(
                                    "Traction control",
                                    odometryBypassed
                                            ? "Unavailable while odometry bypass is active"
                                            : "Unavailable: drive encoders or odometry missing"
                            );
                        } else {
                            monitor.setDriverStationExtra(
                                    "Traction control",
                                    enabled ? "On (76.5 mm nominal wheel diameter)" : "Off"
                            );
                        }
                    } else {
                        robot.intake.triggerReverse();
                    }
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
                        if (!fieldCentricDriveActive
                                || !robot.driveTrain.setFieldCentricPowers(fieldForwardX, fieldStrafeY, turn)) {
                            robot.driveTrain.setMecanumPowers(forward, strafe, turn);
                        }
                    } else {
                        if (!fieldCentricDriveActive
                                || !robot.driveTrain.setFieldCentricPowers(fieldForwardX, fieldStrafeY, rightX)) {
                            robot.driveTrain.setMecanumPowers(forward, strafe, rightX);
                        }
                    }
                }
            }

            if (autoDriveSpeedSaved
                    && !robot.driveTrain.isAutoDriveActive()
                    && !launchSequence.isActive()) {
                restoreAutoDriveSpeed();
            }

            String driveMode = (emergencyStopped || robot.driveTrain.isEStopped()) ? "E"
                    : teleopParkDeadlineActive ? "T"
                    : launchSequence.isActive() ? "L"
                    : robot.driveTrain.isAutoDriveActive() ? "D"
                    : positionHoldActive ? "P"
                    : headingModeActive ? "H"
                    : "M";
            robot.driveTrain.setTelemetryDriveMode(driveMode);
            monitor.update();
            if (robot.driveTrain.isAutoDriveActive()) {
                monitor.setDriverStationExtra(
                        "Drive ETA",
                        String.format("%.1f s", robot.driveTrain.getEstimatedAutoDriveTimeRemainingSeconds())
                );
            } else {
                monitor.setDriverStationExtra("Drive ETA", null);
            }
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

        List<DriveTrain.Waypoint> route = getAutoParkWaypoints();
        if (route == null) {
            reportAutoDriveUnavailable("Auto-park target is invalid");
            return;
        }

        startAutoDrive(
                "Auto-parking in alliance Loading Zone",
                route.toArray(new DriveTrain.Waypoint[0])
        );
    }

    private void updateSafetyTelemetry() {
        boolean odometryReliable = robot.driveTrain.isOdometryReliable();
        String odometryStatus = robot.driveTrain.getOdometry() == null
                    ? "unavailable"
                    : robot.driveTrain.getOdometry().getReliabilityStatus();
        monitor.setDriverStationExtra(
                "Odometry",
                odometryBypassed
                        ? "BYPASSED by driver (L2 + Square / LT + X)"
                        : odometryReliable ? "Reliable" : "Unavailable: " + odometryStatus
        );
        if (odometryBypassed) {
            monitor.setDriverStationExtra("Virtual walls", "Bypassed by odometry-functions toggle");
            monitor.setDriverStationExtra("Traction control", "Off while odometry is bypassed");
        } else if (!RobotConstants.VIRTUAL_WALLS_ENABLED) {
            monitor.setDriverStationExtra("Virtual walls", "Disabled by configuration");
        } else if (!odometryReliable) {
            monitor.setDriverStationExtra("Virtual walls", "Disabled: odometry " + odometryStatus);
        } else if (robot.driveTrain.isVirtualWallOverrideActive()) {
            monitor.setDriverStationExtra("Virtual walls", "Manually bypassed");
        } else if (robot.driveTrain.getVirtualWallScale() < 0.999) {
            monitor.setDriverStationExtra(
                    "Virtual walls",
                    String.format(
                        "Slowing near %s (%.0f%%)",
                        robot.driveTrain.getVirtualWallZone(),
                        robot.driveTrain.getVirtualWallScale() * 100.0
                    )
            );
        } else {
            monitor.setDriverStationExtra("Virtual walls", "On");
        }
        if (!odometryBypassed && robot.driveTrain.isTractionControlEnabled()) {
            String tractionStatus = !odometryReliable
                    ? "Inactive: odometry " + odometryStatus
                    : !robot.driveTrain.areTractionSensorsValid()
                    ? "Inactive: encoder data invalid"
                    : robot.driveTrain.isTractionControlSlipping()
                    ? String.format(
                        "Reducing drive power (%.0f%%)",
                        robot.driveTrain.getTractionPowerScale() * 100.0
                    )
                    : "On";
            monitor.setDriverStationExtra("Traction control", tractionStatus);
        } else if (!odometryBypassed) {
            monitor.setDriverStationExtra("Traction control", "Off");
        }
    }

    private void toggleOdometryBypass() {
        odometryBypassed = !odometryBypassed;
        if (odometryBypassed) {
            if (teleopParkDeadlineActive) {
                teleopParkDeadlineActive = false;
                teleopParkDeadlineAttempted = true;
                monitor.setDriverStationExtra("Timed park ETA", "Cancelled by odometry bypass");
            } else {
                monitor.setDriverStationExtra("Timed park ETA", "Skipped: odometry bypass is on");
            }
            cancelAutoDrive("Auto drive cancelled: odometry bypass enabled");
            robot.driveTrain.setPositionHoldEnabled(false);
            positionHoldActive = false;
            headingModeActive = false;
            positionHoldInputBlockedLastLoop = false;
            robot.driveTrain.resetHeadingController();
            fieldCentricDriveActive = false;
            robot.driveTrain.setOdometryFunctionsEnabled(false);
            if (launchSequence.isActive()) {
                launchSequence.setOdometryBypassed(true);
            }
            monitor.setDriverStationExtra("Position hold", "Off while odometry is bypassed");
            monitor.setDriverStationExtra("Right stick", "Turn");
            monitor.setDriverStationExtra("Auto drive", "Skipped: odometry bypass is on");
            monitor.setCurrentTask("Odometry-dependent assists bypassed by driver");
        } else {
            robot.driveTrain.setOdometryFunctionsEnabled(true);
            if (!launchSequence.isActive()) {
                launchSequence.setOdometryBypassed(false);
            }
            monitor.setDriverStationExtra(
                    "Auto drive",
                    robot.driveTrain.isOdometryReliable()
                            ? "Ready (configured speed)"
                            : "Waiting for reliable odometry"
            );
            monitor.setCurrentTask("Odometry-dependent assists re-enabled");
        }
        updateDriveFrameTelemetry();
    }

    private void resetOdometryToParkingPose() {
        if (robot.driveTrain.getOdometry() == null) {
            monitor.setDriverStationExtra("Odometry reset", "Unavailable: odometry is not installed");
            return;
        }
        if (Math.abs(gamepad1.left_stick_x) >= RobotConstants.GAMEPAD_DEADZONE
                || Math.abs(gamepad1.left_stick_y) >= RobotConstants.GAMEPAD_DEADZONE
                || Math.abs(gamepad1.right_stick_x) >= RobotConstants.GAMEPAD_DEADZONE
                || Math.abs(gamepad1.right_stick_y) >= RobotConstants.GAMEPAD_DEADZONE) {
            monitor.setDriverStationExtra("Odometry reset", "Skipped: release the sticks first");
            return;
        }

        DriveTrain.Waypoint parkCornerPose = DriveTrain.Waypoint.fromArray(
                RobotConstants.TEAM_COLOR_BLUE
                        ? RobotConstants.BLUE_PARK_CORNER_RESET_POSE
                        : RobotConstants.RED_PARK_CORNER_RESET_POSE,
                "TeleOpParkCornerPoseReset"
        );
        if (parkCornerPose == null) {
            monitor.setDriverStationExtra("Odometry reset", "Unavailable: alliance park-corner pose is invalid");
            return;
        }

        cancelLaunchSequence("Launch sequence cancelled for odometry reset");
        cancelAutoDrive("Auto drive cancelled for odometry reset");
        robot.driveTrain.setPositionHoldEnabled(false);
        positionHoldActive = false;
        headingModeActive = false;
        robot.driveTrain.resetHeadingController();
        if (teleopParkDeadlineActive) {
            teleopParkDeadlineActive = false;
            teleopParkDeadlineAttempted = true;
        }
        robot.driveTrain.stopImmediately();
        boolean poseSet = robot.driveTrain.setOdometryPose(
                parkCornerPose.x,
                parkCornerPose.y,
                parkCornerPose.heading
        );
        robot.driveTrain.setOdometryFunctionsEnabled(!odometryBypassed);
        if (!poseSet) {
            monitor.setDriverStationExtra("Odometry reset", "Failed: pose could not be set");
            return;
        }

        String alliance = RobotConstants.TEAM_COLOR_BLUE ? "Blue" : "Red";
        monitor.setDriverStationExtra(
                "Odometry reset",
                String.format(
                        "%s park-corner pose set (%.1f, %.1f cm, %.0f°)%s",
                        alliance,
                        parkCornerPose.x,
                        parkCornerPose.y,
                        parkCornerPose.heading,
                        odometryBypassed ? "; bypass still ON" : ""
                )
        );
        monitor.setCurrentTask(alliance + " park-corner odometry pose reset");
    }

    private List<DriveTrain.Waypoint> getAutoParkWaypoints() {
        boolean blue = RobotConstants.TEAM_COLOR_BLUE;
        DriveTrain.Waypoint parkTarget = DriveTrain.Waypoint.fromArray(
                blue ? RobotConstants.BLUE_PARK_POSE : RobotConstants.RED_PARK_POSE,
                "AllianceLoadingZone"
        );
        if (parkTarget == null) {
            return null;
        }

        List<DriveTrain.Waypoint> route = new ArrayList<>();
        double currentY = robot.driveTrain.getPoseY();
        boolean needsReturnRoute = blue
                ? currentY > -RobotConstants.AUTO_PARK_RETURN_ROUTE_Y_THRESHOLD_CM
                : currentY < RobotConstants.AUTO_PARK_RETURN_ROUTE_Y_THRESHOLD_CM;
        if (needsReturnRoute) {
            route.add(DriveTrain.Waypoint.fromArray(
                    blue ? RobotConstants.BLUE_PARK_HIVE_CLEARANCE_POSE : RobotConstants.RED_PARK_HIVE_CLEARANCE_POSE,
                    "ClearHiveApproach"
            ));
            route.add(DriveTrain.Waypoint.fromArray(
                    blue ? RobotConstants.BLUE_PARK_LOADING_LANE_POSE : RobotConstants.RED_PARK_LOADING_LANE_POSE,
                    "LoadingZoneLane"
            ));
        }
        route.add(parkTarget);
        return route;
    }

    private void maybeStartTeleopPark() {
        if (!RobotConstants.TELEOP_PARK_DEADLINE_ENABLED
                || teleopParkDeadlineActive
                || teleopParkDeadlineAttempted
                || !autoDriveReady) {
            return;
        }
        if (odometryBypassed || !robot.driveTrain.isOdometryReliable()) {
            if (getRuntime() >= RobotConstants.TELEOP_PARK_DEADLINE_SECONDS) {
                teleopParkDeadlineAttempted = true;
                monitor.setDriverStationExtra(
                        "Timed park ETA",
                        odometryBypassed
                                ? "Skipped: odometry bypass is on"
                                : "Unavailable: odometry is unreliable"
                );
            }
            return;
        }

        long now = System.currentTimeMillis();
        if (now >= nextTeleopParkEtaUpdateMillis) {
            List<DriveTrain.Waypoint> route = getAutoParkWaypoints();
            teleopParkEtaSeconds = route == null
                    ? Double.POSITIVE_INFINITY
                    : robot.driveTrain.estimateDriveThroughTimeSeconds(route);
            nextTeleopParkEtaUpdateMillis = now + RobotConstants.AUTO_DRIVE_ETA_UPDATE_INTERVAL_MS;
        }

        monitor.setDriverStationExtra(
                "Timed park ETA",
                Double.isFinite(teleopParkEtaSeconds)
                        ? String.format("%.1f s", teleopParkEtaSeconds)
                        : "Route unavailable"
        );
        double latestParkStartSeconds = RobotConstants.TELEOP_PARK_DEADLINE_SECONDS
                - teleopParkEtaSeconds
                - RobotConstants.TELEOP_PARK_DEADLINE_MARGIN_SECONDS;
        if (Double.isFinite(teleopParkEtaSeconds)
                && getRuntime() < latestParkStartSeconds) {
            return;
        }

        teleopParkDeadlineAttempted = true;
        cancelLaunchSequence("Launch sequence stopped for timed TeleOp parking");
        cancelAutoDrive("Starting timed TeleOp parking");
        robot.driveTrain.setPositionHoldEnabled(false);
        positionHoldActive = false;
        if (startTeleopParkRoute()) {
            teleopParkDeadlineActive = true;
            monitor.setCurrentTask("Timed TeleOp park route started");
        } else {
            monitor.setDriverStationExtra("Timed park ETA", "Could not start safe park route");
        }
    }

    private boolean startTeleopParkRoute() {
        startAutoPark();
        return robot.driveTrain.isAutoDriveActive();
    }

    private void updateTeleopPark() {
        if (robot.driveTrain.isAutoDriveActive()) {
            boolean wasActive = robot.driveTrain.isAutoDriveActive();
            robot.driveTrain.updateAutoDrive();
            if (wasActive && !robot.driveTrain.isAutoDriveActive()) {
                finishAutoDrive();
                if (robot.driveTrain.getLastAutoDriveResult() == DriveTrain.AutoDriveResult.SUCCESS) {
                    monitor.setCurrentTask("Parked by TeleOp deadline");
                } else {
                    teleopParkDeadlineActive = false;
                    monitor.setCurrentTask(
                            "Timed park failed; manual control restored: "
                                    + robot.driveTrain.getLastAutoDriveError()
                    );
                }
            }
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
            DriveTrain.Waypoint loadingLane = DriveTrain.Waypoint.fromArray(
                    blue ? RobotConstants.BLUE_GARDEN_LOADING_LANE_POSE : RobotConstants.RED_GARDEN_LOADING_LANE_POSE,
                    "LoadingLane"
            );
            DriveTrain.Waypoint hiveClearance = DriveTrain.Waypoint.fromArray(
                    blue ? RobotConstants.BLUE_GARDEN_HIVE_CLEARANCE_POSE : RobotConstants.RED_GARDEN_HIVE_CLEARANCE_POSE,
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
        applyAutoDriveSpeed();
        if (!robot.driveTrain.driveThroughPath(waypoints)) {
            restoreAutoDriveSpeed();
            reportAutoDriveUnavailable(robot.driveTrain.getLastAutoDriveError());
            return;
        }
        monitor.setDriverStationExtra("Auto drive", null);
        monitor.setCurrentTask(task);
    }

    private boolean requireAutoDrive() {
        if (odometryBypassed) {
            reportAutoDriveUnavailable("Automatic drive skipped: odometry bypass is on");
            return false;
        }
        if (autoDriveReady && robot.driveTrain.isOdometryReliable()) {
            return true;
        }
        reportAutoDriveUnavailable(
                autoDriveReady
                        ? "Automatic drive unavailable: odometry is unreliable"
                        : "Automatic drive unavailable: odometry/controllers not ready"
        );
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
            robot.driveTrain.setRampRates(
                    RobotConstants.DRIVETRAIN_ACCELERATION_RATE,
                    RobotConstants.DRIVETRAIN_DECELERATION_RATE
            );
            autoDriveSpeedSaved = false;
        }
    }

    private void applyAutoDriveSpeed() {
        autoDrivePreviousSpeed = robot.driveTrain.getSpeedMultiplier();
        autoDriveSpeedSaved = true;
        robot.driveTrain.setRampRates(
                RobotConstants.AUTO_DRIVE_ACCELERATION_RATE,
                RobotConstants.DRIVETRAIN_DECELERATION_RATE
        );
        robot.driveTrain.setSpeedMultiplier(RobotConstants.AUTO_DRIVE_SPEED_MULTIPLIER);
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
        robot.driveTrain.setVirtualWallOverrideActive(false);
        if (robot.flyWheel.isEStopped()) {
            robot.flyWheel.toggle();
            monitor.setDriverStationExtra(
                    "Launch sequence",
                    "Flywheel fault reset; inspect it, then press Cross/A again"
            );
            monitor.setCurrentTask("Flywheel fault reset; launch not started");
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
        monitor.setDriverStationExtra(
                "Launch sequence",
                odometryBypassed ? "Starting; automatic launch positioning skipped" : "Starting"
        );
        if (!odometryBypassed) {
            applyAutoDriveSpeed();
        }
        if (!launchSequence.start(hiveTipped, autoDriveReady, odometryBypassed)) {
            restoreAutoDriveSpeed();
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
                        "Complete: " + launchSequence.getShotsFired() + " shots, "
                                + launchSequence.getOpponentBallsRejected() + " opponent rejects"
                );
                monitor.setCurrentTask("Launch sequence complete");
                break;
            case ERROR:
                monitor.setDriverStationExtra("Launch sequence", launchSequence.getErrorMessage());
                monitor.setCurrentTask("Launch sequence failed: " + launchSequence.getErrorMessage());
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
                    RobotConstants.BLOCKED_INPUT_RUMBLE_INTENSITY,
                    RobotConstants.BLOCKED_INPUT_RUMBLE_INTENSITY,
                    RobotConstants.BLOCKED_INPUT_RUMBLE_DURATION_MS
            );
        }

        if (!gamepad2.isRumbling()) {
            gamepad2.rumble(
                    RobotConstants.BLOCKED_INPUT_RUMBLE_INTENSITY,
                    RobotConstants.BLOCKED_INPUT_RUMBLE_INTENSITY,
                    RobotConstants.BLOCKED_INPUT_RUMBLE_DURATION_MS
            );
        }
    }

    private void updateDriveFrameTelemetry() {
        String driveFrame = fieldCentricDriveActive
                ? (robot.driveTrain.canControlHeading()
                        ? "Absolute (field-relative)"
                        : "Absolute selected; relative fallback (no odometry)")
                : "Relative (robot-relative)";
        monitor.setDriverStationExtra("Drive frame", driveFrame);
    }

    private void alertOnNewFaults() {
        String signature = getActiveFaultSignature();
        if (!signature.isEmpty() && !signature.equals(lastFaultRumbleSignature)) {
            gamepad1.stopRumble();
            gamepad2.stopRumble();
            gamepad1.rumbleBlips(RobotConstants.FAULT_RUMBLE_BLIPS);
            gamepad2.rumbleBlips(RobotConstants.FAULT_RUMBLE_BLIPS);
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