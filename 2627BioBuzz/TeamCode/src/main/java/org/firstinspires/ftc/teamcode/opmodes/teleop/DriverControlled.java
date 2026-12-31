package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.config.RobotConstants;
import org.firstinspires.ftc.teamcode.robot.BallLaunchSequence;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;
import org.firstinspires.ftc.teamcode.robot.debug.RobotMonitor;
import org.firstinspires.ftc.teamcode.robot.odometry.TwoWheelOdometry;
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
    private boolean lastPoseInvalid;
    private boolean circleHoldActionSuppressed;
    private boolean circleHoldActionTriggered;
    private final TimedButtonState squareButtonState = new TimedButtonState();
    private final TimedButtonState triangleButtonState = new TimedButtonState();
    private final TimedButtonState crossButtonState = new TimedButtonState();
    private double headingTargetDegrees;
    private double autoDrivePreviousSpeed;
    private double teleopParkEtaSeconds = Double.NaN;
    private long circleHoldStartMilliseconds = -1;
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
        headingTargetDegrees = robot.driveTrain.getHeadingDegrees();
        pad1 = new ButtonUtils(gamepad1);
        String initialNav = !autoDriveReady ? "BLOCKED (ODO_FAULT)"
                : (!isStartPoseValid() ? "BLOCKED (POSE_INVALID)" : "Ready");
        monitor.setDriverStationExtra("Nav", initialNav);
        updateDriveFrameTelemetry();
        monitor.setDriverStationExtra("Right stick", "Turn");
        monitor.setDriverStationExtra("Position hold", "Off");
        monitor.setDriverStationExtra("Hive", "Initial orientation");

        waitForStart();
        monitor.start();

        while (opModeIsActive()) {
            pad1.update();

            boolean emergencyStopped = monitor.pollEmergencyStop();
            boolean circleDown = pad1.isDown(ButtonUtils.Button.B);
            boolean circlePressed = pad1.pressed(ButtonUtils.Button.B);
            updateCircleHoldAction(circleDown, circlePressed, emergencyStopped);

            boolean poseInvalidNow = robot.driveTrain.getOdometry() != null
                    && robot.driveTrain.getOdometry().isPoseInvalid();
            if (poseInvalidNow && !lastPoseInvalid) {
                headingTargetDegrees = robot.driveTrain.getHeadingDegrees();
                robot.driveTrain.resetHeadingController();
                if (positionHoldActive) {
                    robot.driveTrain.setPositionHoldEnabled(false);
                    positionHoldActive = false;
                    monitor.setDriverStationExtra("Position hold", "Blocked (POSE_INVALID)");
                }
                if (robot.driveTrain.isAutoDriveActive()) {
                    cancelAutoDrive("Nav: BLOCKED (POSE_INVALID)");
                    monitor.setDriverStationExtra("Nav", "BLOCKED (POSE_INVALID)");
                }
            }
            lastPoseInvalid = poseInvalidNow;

            if (!emergencyStopped && !robot.driveTrain.isCornerCheckActive()) {
                maybeStartTeleopPark();
            }
            boolean squarePressed = pad1.pressed(ButtonUtils.Button.X);
            boolean squareDown = pad1.isDown(ButtonUtils.Button.X);
            boolean crossPressed = pad1.pressed(ButtonUtils.Button.A);
            boolean crossDown = pad1.isDown(ButtonUtils.Button.A);
            boolean trianglePressed = pad1.pressed(ButtonUtils.Button.Y);
            boolean triangleDown = pad1.isDown(ButtonUtils.Button.Y);

            boolean normalControlsActive = !emergencyStopped
                    && !robot.driveTrain.isCornerCheckActive()
                    && !teleopParkDeadlineActive
                    && !circlePressed;
            TimedButtonAction crossAction = updateTimedButton(
                    crossDown,
                    crossPressed,
                    !emergencyStopped,
                    normalControlsActive,
                    crossButtonState
            );
            if (crossAction == TimedButtonAction.TAP) {
                requestLaunchSequence();
            } else if (crossAction == TimedButtonAction.HOLD) {
                resetOdometryToParkingPose();
            }

            TimedButtonAction squareAction = updateTimedButton(
                    squareDown,
                    squarePressed,
                    !emergencyStopped,
                    normalControlsActive,
                    squareButtonState
            );
            if (squareAction == TimedButtonAction.TAP) {
                robot.intake.toggle();
            } else if (squareAction == TimedButtonAction.HOLD) {
                toggleOdometryBypass();
            }

            TimedButtonAction triangleAction = updateTimedButton(
                    triangleDown,
                    trianglePressed,
                    normalControlsActive,
                    normalControlsActive,
                    triangleButtonState
            );
            if (triangleAction == TimedButtonAction.TAP) {
                robot.intake.triggerReverse();
            } else if (triangleAction == TimedButtonAction.HOLD) {
                toggleTractionControl();
            }
            robot.driveTrain.setVirtualWallOverrideActive(false);
            updateSafetyTelemetry();

            if (launchSequence.isActive()) {
                launchSequence.setPoseInvalid(poseInvalidNow);
            }

            if (emergencyStopped) {
                if (launchSequence.isActive()) {
                    launchSequence.cancel();
                    monitor.setDriverStationExtra("Launch sequence", "Stopped by E-STOP");
                }
                if (robot.driveTrain.isCornerCheckActive()) {
                    robot.driveTrain.cancelCornerCheck("E-STOP");
                    monitor.setDriverStationExtra("Odo reset", "Aborted (E-STOP)");
                }
                if (teleopParkDeadlineActive) {
                    teleopParkDeadlineActive = false;
                    monitor.setCurrentTask("Timed park interrupted by E-STOP");
                }
                if (headingModeActive) {
                    headingModeActive = false;
                    monitor.setDriverStationExtra("Right stick", "Turn");
                }
                if (positionHoldActive) {
                    positionHoldActive = false;
                    robot.driveTrain.setPositionHoldEnabled(false);
                    monitor.setDriverStationExtra("Position hold", "Off");
                }
                headingTargetDegrees = robot.driveTrain.getHeadingDegrees();
                robot.driveTrain.resetHeadingController();
                positionHoldInputBlockedLastLoop = false;
            } else if (robot.driveTrain.isCornerCheckActive()) {
                double forward = applyDeadzone(-gamepad1.left_stick_y, RobotConstants.GAMEPAD_DEADZONE);
                double strafe = applyDeadzone(gamepad1.left_stick_x, RobotConstants.GAMEPAD_DEADZONE);
                double rightX = applyDeadzone(gamepad1.right_stick_x, RobotConstants.GAMEPAD_DEADZONE);
                double rightY = applyDeadzone(gamepad1.right_stick_y, RobotConstants.GAMEPAD_DEADZONE);
                boolean stickMoved = Math.abs(forward) > 0.0
                        || Math.abs(strafe) > 0.0
                        || Math.abs(rightX) > 0.0
                        || Math.abs(rightY) > 0.0;
                if (circlePressed || stickMoved) {
                    robot.driveTrain.cancelCornerCheck("Cancelled");
                    monitor.setDriverStationExtra("Odo reset", "Cancelled");
                    monitor.setCurrentTask("Corner check cancelled");
                } else if (!robot.driveTrain.updateCornerCheck()) {
                    finishCornerCheck();
                }
            } else if (teleopParkDeadlineActive) {
                updateTeleopPark();
            } else if (circlePressed) {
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
                    if (odometryBypassed || !robot.driveTrain.isHeadingReliable()) {
                        fieldCentricDriveActive = false;
                        monitor.setDriverStationExtra(
                                "Drive frame",
                                odometryBypassed ? "Robot-rel (BYPASS)" : "Robot-rel (IMU fault)"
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
                        monitor.setDriverStationExtra(
                                "Right stick",
                                odometryBypassed ? "Turn (BYPASS)" : "Turn (IMU fault)"
                        );
                    }
                }
                if (headingModeActive && !robot.driveTrain.canControlHeading()) {
                    headingModeActive = false;
                    headingTargetDegrees = robot.driveTrain.getHeadingDegrees();
                    robot.driveTrain.resetHeadingController();
                    monitor.setDriverStationExtra("Right stick", "Turn (IMU fault)");
                }

                if (pad1.pressed(ButtonUtils.Button.LEFT_STICK_BUTTON)) {
                    cancelLaunchSequence("Launch sequence cancelled by position-hold change");
                    cancelAutoDrive("Position hold selected");
                    positionHoldActive = !positionHoldActive;
                    if (!robot.driveTrain.setPositionHoldEnabled(positionHoldActive)) {
                        positionHoldActive = false;
                        DriveTrain.OdometryState state = robot.driveTrain.getOdometryState();
                        monitor.setDriverStationExtra(
                                "Position hold",
                                odometryBypassed ? "Off (BYPASS)"
                                        : state == DriveTrain.OdometryState.POSE_INVALID
                                        ? "Blocked (POSE_INVALID)"
                                        : "Off (ODO_FAULT)"
                        );
                    } else {
                        monitor.setDriverStationExtra(
                                "Position hold",
                                positionHoldActive ? "Hold" : "Off"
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
                    rumbleForActionConfirmation();
                } else if (dpadLeft) {
                    startAutoPark();
                } else if (dpadRight) {
                    startGardenDrive();
                } else if (dpadUp) {
                    startNearestLaunchPosition();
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
                            double allianceOffset = RobotConstants.TEAM_COLOR_BLUE
                                    ? RobotConstants.HEADING_MODE_BLUE_OFFSET_DEGREES
                                    : RobotConstants.HEADING_MODE_RED_OFFSET_DEGREES;
                            headingTargetDegrees = TwoWheelOdometry.normalizeHeadingDegrees(
                                    Math.toDegrees(Math.atan2(-rightY, rightX)) + allianceOffset
                            );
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
                    : robot.driveTrain.isCornerCheckActive() ? "C"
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
        DriveTrain.OdometryState odoState = robot.driveTrain.getOdometryState();
        String odometryStatus = robot.driveTrain.getOdometry() == null
                ? "no hardware"
                : robot.driveTrain.getOdometry().getReliabilityStatus();
        String odoLabel;
        if (odometryBypassed) {
            odoLabel = "FAULT (BYPASS)";
        } else if (odoState == DriveTrain.OdometryState.OK) {
            odoLabel = "OK";
        } else if (odoState == DriveTrain.OdometryState.POSE_INVALID) {
            odoLabel = "POSE_INVALID (REL)";
        } else {
            odoLabel = "FAULT (" + odometryStatus + ")";
        }
        monitor.setDriverStationExtra("Odo", odoLabel);

        if (odometryBypassed) {
            monitor.setDriverStationExtra("Virtual walls", "Off (BYPASS)");
            monitor.setDriverStationExtra("Traction control", "Off (BYPASS)");
        } else if (!RobotConstants.VIRTUAL_WALLS_ENABLED) {
            monitor.setDriverStationExtra("Virtual walls", "Off (config)");
        } else if (odoState == DriveTrain.OdometryState.POSE_INVALID) {
            monitor.setDriverStationExtra("Virtual walls", "Off (POSE_INVALID)");
        } else if (odoState == DriveTrain.OdometryState.ODO_FAULT) {
            monitor.setDriverStationExtra("Virtual walls", "Off (" + odometryStatus + ")");
        } else if (robot.driveTrain.isVirtualWallOverrideActive()) {
            monitor.setDriverStationExtra("Virtual walls", "Override");
        } else if (robot.driveTrain.getVirtualWallScale() < 0.999) {
            monitor.setDriverStationExtra(
                    "Virtual walls",
                    String.format(
                            "Slow %s (%.0f%%)",
                            robot.driveTrain.getVirtualWallZone(),
                            robot.driveTrain.getVirtualWallScale() * 100.0
                    )
            );
        } else {
            monitor.setDriverStationExtra("Virtual walls", "On");
        }

        if (!odometryBypassed && robot.driveTrain.isTractionControlEnabled()) {
            String tractionStatus = !robot.driveTrain.areOdometrySensorsReliable()
                    ? "Off (" + odometryStatus + ")"
                    : !robot.driveTrain.areTractionSensorsValid()
                    ? "Off (encoders)"
                    : robot.driveTrain.isTractionControlSlipping()
                    ? String.format("Slip (%.0f%%)", robot.driveTrain.getTractionPowerScale() * 100.0)
                    : "On";
            monitor.setDriverStationExtra("Traction control", tractionStatus);
        } else if (!odometryBypassed) {
            monitor.setDriverStationExtra("Traction control", "Off");
        }

        if (!robot.driveTrain.isAutoDriveActive()) {
            String navBlock = robot.driveTrain.getNavBlockReason();
            if (!navBlock.isEmpty()) {
                monitor.setDriverStationExtra("Nav", navBlock.replace("Nav: ", ""));
            } else if (!autoDriveReady) {
                monitor.setDriverStationExtra("Nav", "BLOCKED (ODO_FAULT)");
            } else {
                monitor.setDriverStationExtra("Nav", "Ready");
            }
        }

        if (robot.driveTrain.isBrownoutActive()) {
            monitor.setDriverStationExtra(
                    "Brownout",
                    String.format("Active (%.0f%%)", robot.driveTrain.getBrownoutPowerScale() * 100.0)
            );
            monitor.setDriverStationExtra("Power limit", null);
        } else if (robot.driveTrain.isCurrentThrottleActive()) {
            monitor.setDriverStationExtra("Power limit", "Current throttle");
            monitor.setDriverStationExtra("Brownout", null);
        } else {
            monitor.setDriverStationExtra("Brownout", null);
            monitor.setDriverStationExtra("Power limit", null);
        }

        if (robot.flyWheel.isAutoRecovering()) {
            monitor.setDriverStationExtra("Flywheel", "Recovering (pulse)");
        } else if (robot.flyWheel.hasVoltageFault()) {
            monitor.setDriverStationExtra("Flywheel", "Low/no voltage");
        } else {
            monitor.setDriverStationExtra("Flywheel", null);
        }

        if (robot.intake.getRecoveryStage() > 0) {
            monitor.setDriverStationExtra(
                    "Intake",
                    "Jam retry " + (robot.intake.getJamRecoveryAttempts() + 1)
                            + "/" + RobotConstants.INTAKE_MAX_JAM_RECOVERIES
            );
        } else {
            monitor.setDriverStationExtra("Intake", null);
        }

        if (robot.aimer.hasColorSensorFault()) {
            monitor.setDriverStationExtra("Color", "FAULT (recovering)");
        } else if (robot.aimer.isColorGlareDetected()) {
            monitor.setDriverStationExtra("Color", "GLARE");
        } else {
            monitor.setDriverStationExtra("Color", null);
        }
    }

    private void toggleOdometryBypass() {
        odometryBypassed = !odometryBypassed;
        if (odometryBypassed) {
            if (robot.driveTrain.isCornerCheckActive()) {
                robot.driveTrain.cancelCornerCheck("BYPASS");
                monitor.setDriverStationExtra("Odo reset", "Aborted (BYPASS)");
            }
            if (teleopParkDeadlineActive) {
                teleopParkDeadlineActive = false;
                teleopParkDeadlineAttempted = true;
                monitor.setDriverStationExtra("Timed park ETA", "Cancelled (BYPASS)");
            } else {
                monitor.setDriverStationExtra("Timed park ETA", "Off (BYPASS)");
            }
            cancelAutoDrive("Nav: BLOCKED (BYPASS)");
            robot.driveTrain.setPositionHoldEnabled(false);
            positionHoldActive = false;
            headingModeActive = false;
            positionHoldInputBlockedLastLoop = false;
            robot.driveTrain.resetHeadingController();
            headingTargetDegrees = robot.driveTrain.getHeadingDegrees();
            fieldCentricDriveActive = false;
            // Toggle sensor/function bypass without altering POSE_INVALID.
            robot.driveTrain.setOdometryFunctionsEnabled(false);
            if (launchSequence.isActive()) {
                launchSequence.setOdometryBypassed(true);
            }
            monitor.setDriverStationExtra("Position hold", "Off (BYPASS)");
            monitor.setDriverStationExtra("Right stick", "Turn");
            monitor.setDriverStationExtra("Nav", "BLOCKED (BYPASS)");
            monitor.setCurrentTask("Odometry bypass ON");
        } else {
            robot.driveTrain.setOdometryFunctionsEnabled(true);
            headingTargetDegrees = robot.driveTrain.getHeadingDegrees();
            robot.driveTrain.resetHeadingController();
            if (!launchSequence.isActive()) {
                launchSequence.setOdometryBypassed(false);
                launchSequence.setPoseInvalid(
                        robot.driveTrain.getOdometry() != null && robot.driveTrain.getOdometry().isPoseInvalid()
                );
            }
            String navBlock = robot.driveTrain.getNavBlockReason();
            monitor.setDriverStationExtra("Nav", navBlock.isEmpty() ? "Ready" : navBlock.replace("Nav: ", ""));
            monitor.setCurrentTask("Odometry bypass OFF");
        }
        updateDriveFrameTelemetry();
        rumbleForActionConfirmation();
    }

    private enum TimedButtonAction {
        NONE,
        TAP,
        HOLD
    }

    private static class TimedButtonState {
        private long startMilliseconds = -1;
        private boolean tapPending;
        private boolean tapAllowed;
        private boolean holdTriggered;

        private void reset() {
            startMilliseconds = -1;
            tapPending = false;
            tapAllowed = false;
            holdTriggered = false;
        }
    }

    private TimedButtonAction updateTimedButton(
            boolean buttonDown,
            boolean buttonPressed,
            boolean actionAvailable,
            boolean tapAvailable,
            TimedButtonState state
    ) {
        if (!actionAvailable) {
            state.reset();
            return TimedButtonAction.NONE;
        }

        if (!buttonDown) {
            TimedButtonAction action = state.tapPending && state.tapAllowed && tapAvailable
                    ? TimedButtonAction.TAP
                    : TimedButtonAction.NONE;
            state.reset();
            return action;
        }

        long now = System.currentTimeMillis();
        if (buttonPressed || state.startMilliseconds < 0) {
            state.startMilliseconds = now;
            state.tapPending = true;
            state.tapAllowed = tapAvailable;
            state.holdTriggered = false;
        }

        if (!state.holdTriggered
                && now - state.startMilliseconds >= RobotConstants.GAMEPAD_SECOND_FUNCTION_HOLD_MS) {
            state.holdTriggered = true;
            state.tapPending = false;
            return TimedButtonAction.HOLD;
        }
        return TimedButtonAction.NONE;
    }

    private void updateCircleHoldAction(
            boolean circleDown,
            boolean circlePressed,
            boolean emergencyStopped
    ) {
        if (!circleDown || emergencyStopped) {
            circleHoldStartMilliseconds = -1;
            circleHoldActionSuppressed = false;
            circleHoldActionTriggered = false;
            return;
        }

        long now = System.currentTimeMillis();
        if (circlePressed || circleHoldStartMilliseconds < 0) {
            circleHoldStartMilliseconds = now;
            circleHoldActionSuppressed = robot.driveTrain.isCornerCheckActive();
            circleHoldActionTriggered = false;
        }

        if (!circleHoldActionTriggered
                && !circleHoldActionSuppressed
                && now - circleHoldStartMilliseconds >= RobotConstants.GAMEPAD_SECOND_FUNCTION_HOLD_MS) {
            circleHoldActionTriggered = true;
            invalidateCurrentPose();
        }
    }

    private void invalidateCurrentPose() {
        if (robot.driveTrain.getOdometry() == null) {
            monitor.setDriverStationExtra("Odo reset", "Skipped: no odometry");
            return;
        }

        boolean poseWasValid = robot.driveTrain.isPoseValid();
        robot.driveTrain.markPoseInvalid();
        monitor.setDriverStationExtra("Odo reset", "Pose marked POSE_INVALID");
        monitor.setCurrentTask("Pose invalidated; hold Cross/A to verify the corner");
        if (poseWasValid) {
            rumbleForActionConfirmation();
        }
    }

    private void toggleTractionControl() {
        boolean enabled = !robot.driveTrain.isTractionControlEnabled();
        if (!robot.driveTrain.setTractionControlEnabled(enabled)) {
            monitor.setDriverStationExtra(
                    "Traction control",
                    odometryBypassed ? "Off (BYPASS)" : "Off (encoders/odo)"
            );
        } else {
            monitor.setDriverStationExtra("Traction control", enabled ? "On" : "Off");
            rumbleForActionConfirmation();
        }
    }

    private void resetOdometryToParkingPose() {
        if (robot.driveTrain.getOdometry() == null) {
            monitor.setDriverStationExtra("Odo reset", "Skipped: no odometry");
            return;
        }
        if (robot.driveTrain.isEStopped()) {
            monitor.setDriverStationExtra("Odo reset", "Skipped: E-STOP");
            return;
        }
        if (odometryBypassed) {
            monitor.setDriverStationExtra("Odo reset", "Skipped: bypass ON");
            return;
        }
        if (!robot.driveTrain.areOdometrySensorsReliable()) {
            monitor.setDriverStationExtra("Odo reset", "Skipped: ODO_FAULT");
            return;
        }
        if (launchSequence.isActive()) {
            monitor.setDriverStationExtra("Odo reset", "Skipped: busy (launch)");
            return;
        }
        if (robot.driveTrain.isAutoDriveActive() || teleopParkDeadlineActive) {
            monitor.setDriverStationExtra("Odo reset", "Skipped: busy (auto-drive)");
            return;
        }
        if (robot.driveTrain.isCornerCheckActive()) {
            return;
        }
        if (Math.abs(gamepad1.left_stick_x) >= RobotConstants.GAMEPAD_DEADZONE
                || Math.abs(gamepad1.left_stick_y) >= RobotConstants.GAMEPAD_DEADZONE
                || Math.abs(gamepad1.right_stick_x) >= RobotConstants.GAMEPAD_DEADZONE
                || Math.abs(gamepad1.right_stick_y) >= RobotConstants.GAMEPAD_DEADZONE) {
            monitor.setDriverStationExtra("Odo reset", "Skipped: release sticks");
            return;
        }

        DriveTrain.Waypoint parkCornerPose = DriveTrain.Waypoint.fromArray(
                RobotConstants.TEAM_COLOR_BLUE
                        ? RobotConstants.BLUE_PARK_CORNER_RESET_POSE
                        : RobotConstants.RED_PARK_CORNER_RESET_POSE,
                "TeleOpParkCornerPoseReset"
        );
        if (parkCornerPose == null) {
            monitor.setDriverStationExtra("Odo reset", "Skipped: invalid corner pose");
            return;
        }

        robot.driveTrain.setPositionHoldEnabled(false);
        positionHoldActive = false;
        headingModeActive = false;
        robot.driveTrain.resetHeadingController();
        monitor.setDriverStationExtra("Position hold", "Off");
        monitor.setDriverStationExtra("Right stick", "Turn");

        if (!robot.driveTrain.startCornerCheck(parkCornerPose)) {
            monitor.setDriverStationExtra("Odo reset", "Skipped: check unavailable");
            return;
        }
        monitor.setDriverStationExtra("Odo reset", "Checking corner...");
        monitor.setCurrentTask("Corner check started");
        rumbleForActionConfirmation();
    }

    private void finishCornerCheck() {
        headingTargetDegrees = robot.driveTrain.getHeadingDegrees();
        robot.driveTrain.resetHeadingController();
        lastPoseInvalid = robot.driveTrain.getOdometry() != null
                && robot.driveTrain.getOdometry().isPoseInvalid();
        if (robot.driveTrain.wasCornerCheckClean()) {
            monitor.setDriverStationExtra("Odo reset", "OK (corner verified)");
            monitor.setCurrentTask("Corner pose verified");
        } else {
            String reason = robot.driveTrain.getCornerCheckMessage();
            monitor.setDriverStationExtra("Odo reset", "POSE_INVALID (" + reason + ")");
            monitor.setCurrentTask("Corner check inconclusive: " + reason);
        }
        rumbleForActionConfirmation();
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
                String blockReason = robot.driveTrain.getNavBlockReason();
                monitor.setDriverStationExtra(
                        "Timed park ETA",
                        blockReason.isEmpty() ? "BLOCKED (ODO_FAULT)" : blockReason.replace("Nav: ", "")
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
        monitor.setDriverStationExtra("Nav", null);
        monitor.setCurrentTask(task);
    }

    private boolean requireAutoDrive() {
        String navBlock = robot.driveTrain.getNavBlockReason();
        if (!navBlock.isEmpty()) {
            reportAutoDriveUnavailable(navBlock.replace("Nav: ", ""));
            return false;
        }
        if (autoDriveReady && robot.driveTrain.isOdometryReliable()) {
            return true;
        }
        reportAutoDriveUnavailable("BLOCKED (ODO_FAULT)");
        return false;
    }

    private void reportAutoDriveUnavailable(String message) {
        monitor.setCurrentTask("Auto task blocked");
        monitor.setDriverStationExtra("Nav", message);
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
            monitor.setDriverStationExtra("Nav", "Ready");
            monitor.setCurrentTask("Auto task completed");
        } else {
            String error = robot.driveTrain.getLastAutoDriveError();
            monitor.setDriverStationExtra("Nav", error.replace("Nav: ", ""));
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
        boolean poseInvalid = robot.driveTrain.getOdometry() != null
                && robot.driveTrain.getOdometry().isPoseInvalid();
        boolean skipAutoNav = odometryBypassed || poseInvalid;
        positionHoldInputBlockedLastLoop = false;
        if (poseInvalid && !odometryBypassed) {
            monitor.setDriverStationExtra("Nav", "BLOCKED (POSE_INVALID)");
            monitor.setDriverStationExtra("Launch sequence", "Starting (stationary; POSE_INVALID)");
        } else if (odometryBypassed) {
            monitor.setDriverStationExtra("Nav", "BLOCKED (BYPASS)");
            monitor.setDriverStationExtra("Launch sequence", "Starting (stationary; BYPASS)");
        } else {
            monitor.setDriverStationExtra("Launch sequence", "Starting");
        }
        if (!skipAutoNav) {
            applyAutoDriveSpeed();
        }
        if (!launchSequence.start(hiveTipped, autoDriveReady, odometryBypassed, poseInvalid)) {
            restoreAutoDriveSpeed();
            monitor.setDriverStationExtra("Launch sequence", launchSequence.getErrorMessage());
        } else {
            rumbleForActionConfirmation();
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

    private void rumbleForActionConfirmation() {
        if (!gamepad1.isRumbling()) {
            gamepad1.rumble(
                    RobotConstants.ACTION_CONFIRMATION_RUMBLE_INTENSITY,
                    RobotConstants.ACTION_CONFIRMATION_RUMBLE_INTENSITY,
                    RobotConstants.ACTION_CONFIRMATION_RUMBLE_DURATION_MS
            );
        }
    }

    private void updateDriveFrameTelemetry() {
        String driveFrame = fieldCentricDriveActive
                ? (robot.driveTrain.canControlHeading()
                        ? "Field-rel"
                        : "Field-rel (robot fallback)")
                : "Robot-rel";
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
        boolean poseValid = isStartPoseValid();
        if (startPose == null) {
            if (!poseValid && robot.driveTrain.getOdometry() != null) {
                robot.driveTrain.markPoseInvalid();
                lastPoseInvalid = true;
                monitor.setDriverStationExtra("StartPose", "REL_ONLY (POSE_INVALID)");
                telemetry.addLine("Start pose: REL_ONLY (POSE_INVALID)");
                telemetry.update();
            }
            return;
        }
        if (startPose.length < RobotConstants.FIELD_POSE_COORDINATE_COUNT) {
            throw new IllegalStateException("Configured TeleOp start pose must contain X, Y, and heading");
        }

        if (robot.driveTrain.getOdometry() == null) {
            monitor.setDriverStationExtra("StartPose", "Not applied: odometry is disabled");
            telemetry.addLine("Start pose not applied: odometry is disabled.");
        } else {
            robot.driveTrain.getOdometry().setPose(startPose[0], startPose[1], startPose[2], poseValid);
            lastPoseInvalid = !poseValid;
            String pose = String.format(
                    "X=%.1fcm Y=%.1fcm, Hdg=%.1f\u00B0%s",
                    startPose[0],
                    startPose[1],
                    startPose[2],
                    poseValid ? "" : " (REL_ONLY)"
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

    /** Returns false for OpModes that start in POSE_INVALID (REL_ONLY) until a clean corner check. */
    protected boolean isStartPoseValid() {
        return true;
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