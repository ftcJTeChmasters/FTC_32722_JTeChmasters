package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.config.RobotConstants;
import org.firstinspires.ftc.teamcode.robot.debug.TelemetryServer;
import org.firstinspires.ftc.teamcode.robot.subsystems.Aimer;
import org.firstinspires.ftc.teamcode.robot.subsystems.BallFeeder;
import org.firstinspires.ftc.teamcode.robot.subsystems.DriveTrain;
import org.firstinspires.ftc.teamcode.robot.subsystems.FlyWheel;

/**
 * Nonblocking controller for aiming, positioning, scoring, and rejecting balls.
 * <p>
 * Servo position commands do not report the mechanism's physical position. The
 * configured settle times protect the sequence timing, but detecting a physical
 * aimer jam requires position-feedback hardware that this robot does not expose.
 */
public class BallLaunchSequence {
    public enum State {
        IDLE,
        CHECK_INITIAL_BALL,
        WAIT_FOR_FLYWHEEL,
        DRIVE_TO_LAUNCH_POSITION,
        STAGE_PUSHER,
        WAIT_FOR_PUSHER_STAGE,
        OPEN_EARLY_STOPPER,
        WAIT_FOR_STOPPER_OPEN,
        PUSH_BALL,
        WAIT_FOR_OPPONENT_EJECT,
        WAIT_FOR_FLYWHEEL_DROP,
        WAIT_AFTER_SHOT,
        RETRACT_PUSHER,
        WAIT_FOR_PUSHER_RETRACT,
        CLOSE_EARLY_STOPPER,
        WAIT_FOR_STOPPER_CLOSED,
        CHECK_NEXT_BALL,
        SLOW_FLYWHEEL,
        WAIT_FOR_MINIMUM_SPEED,
        COMPLETE,
        ERROR,
        CANCELLED
    }

    private final Aimer aimer;
    private final BallFeeder ballFeeder;
    private final DriveTrain driveTrain;
    private final FlyWheel flyWheel;
    private final ElapsedTime stateTimer = new ElapsedTime();

    private State state = State.IDLE;
    private Aimer.BallType currentBallType = Aimer.BallType.UNKNOWN;
    private DriveTrain.Waypoint targetWaypoint;
    private double currentShotTargetSpeed;
    private double currentShotAimerPosition;
    private int shotsFired;
    private int ballsProcessed;
    private int opponentBallsRejected;
    private String errorMessage = "";
    private boolean hiveTipped;
    private boolean autoDriveReady;
    private boolean odometryBypassed;
    private boolean poseInvalid;
    private boolean rejectingOpponentBall;

    public BallLaunchSequence(
            Aimer aimer,
            BallFeeder ballFeeder,
            DriveTrain driveTrain,
            FlyWheel flyWheel
    ) {
        this.aimer = aimer;
        this.ballFeeder = ballFeeder;
        this.driveTrain = driveTrain;
        this.flyWheel = flyWheel;
    }

    /**
     * Starts a new launch sequence for the current HIVE orientation.
     *
     * @param hiveTipped whether the driver has confirmed a HIVE tip
     */
    public boolean start(boolean hiveTipped, boolean autoDriveReady) {
        return start(hiveTipped, autoDriveReady, false);
    }

    public boolean start(boolean hiveTipped, boolean autoDriveReady, boolean odometryBypassed) {
        return start(hiveTipped, autoDriveReady, odometryBypassed, false);
    }

    public boolean start(
            boolean hiveTipped,
            boolean autoDriveReady,
            boolean odometryBypassed,
            boolean poseInvalid
    ) {
        if (isActive()) {
            return false;
        }

        String configurationError = getServoConfigurationError();
        if (!configurationError.isEmpty()) {
            fail(configurationError);
            return false;
        }

        errorMessage = "";
        shotsFired = 0;
        ballsProcessed = 0;
        opponentBallsRejected = 0;
        currentBallType = Aimer.BallType.UNKNOWN;
        targetWaypoint = null;
        currentShotTargetSpeed = 0.0;
        currentShotAimerPosition = 0.0;
        this.hiveTipped = hiveTipped;
        this.autoDriveReady = autoDriveReady;
        this.odometryBypassed = odometryBypassed;
        this.poseInvalid = poseInvalid;
        rejectingOpponentBall = false;
        if (driveTrain.isAutoDriveActive()) {
            driveTrain.stopAutoDrive();
        }
        driveTrain.stopImmediately();
        ballFeeder.reset();
        flyWheel.start(RobotConstants.LAUNCH_MINIMUM_FLYWHEEL_SPEED_TICKS_PER_SECOND);
        enterState(State.CHECK_INITIAL_BALL);
        reportTelemetry();
        return true;
    }

    public void setOdometryBypassed(boolean odometryBypassed) {
        this.odometryBypassed = odometryBypassed;
    }

    public void setPoseInvalid(boolean poseInvalid) {
        this.poseInvalid = poseInvalid;
    }

    private boolean shouldSkipAutoNavigation() {
        return odometryBypassed || poseInvalid;
    }

    /** Advances the sequence by one control-loop iteration. */
    public void update() {
        if (!isActive()) {
            reportTelemetry();
            return;
        }

        if (flyWheel.isEStopped()) {
            fail("Flywheel emergency stop is active.");
            return;
        }

        switch (state) {
            case CHECK_INITIAL_BALL: {
                Aimer.BallType initialBallType = aimer.getLastDetectedBallType();
                if (initialBallType != Aimer.BallType.UNKNOWN) {
                    configureShot(initialBallType);
                } else if (hasWaited(RobotConstants.LAUNCH_INITIAL_BALL_DETECTION_TIMEOUT_MS)) {
                    fail("No initial ball detected by the color sensor within "
                            + RobotConstants.LAUNCH_INITIAL_BALL_DETECTION_TIMEOUT_MS + " ms.");
                }
                break;
            }

            case WAIT_FOR_FLYWHEEL:
                waitForShotReadiness();
                break;

            case DRIVE_TO_LAUNCH_POSITION:
                updateDriveToLaunchPosition();
                break;

            case STAGE_PUSHER:
                ballFeeder.stagePusher();
                enterState(State.WAIT_FOR_PUSHER_STAGE);
                break;

            case WAIT_FOR_PUSHER_STAGE:
                if (hasWaited(RobotConstants.LAUNCH_PUSHER_STAGE_SETTLE_TIME_MS)) {
                    enterState(State.OPEN_EARLY_STOPPER);
                }
                break;

            case OPEN_EARLY_STOPPER:
                ballFeeder.releaseEarlyStopper();
                enterState(State.WAIT_FOR_STOPPER_OPEN);
                break;

            case WAIT_FOR_STOPPER_OPEN:
                if (hasWaited(RobotConstants.LAUNCH_STOPPER_OPEN_SETTLE_TIME_MS)) {
                    enterState(State.PUSH_BALL);
                }
                break;

            case PUSH_BALL:
                ballFeeder.pushBall();
                ballsProcessed++;
                enterState(rejectingOpponentBall
                        ? State.WAIT_FOR_OPPONENT_EJECT
                        : State.WAIT_FOR_FLYWHEEL_DROP);
                break;

            case WAIT_FOR_OPPONENT_EJECT:
                if (hasWaited(RobotConstants.LAUNCH_OPPONENT_BALL_EJECT_FEED_TIME_MS)) {
                    opponentBallsRejected++;
                    enterState(State.RETRACT_PUSHER);
                }
                break;

            case WAIT_FOR_FLYWHEEL_DROP:
                waitForBallToReachFlywheel();
                break;

            case WAIT_AFTER_SHOT:
                if (hasWaited(RobotConstants.LAUNCH_POST_SHOT_DELAY_MS)) {
                    enterState(State.RETRACT_PUSHER);
                }
                break;

            case RETRACT_PUSHER:
                ballFeeder.retractPusher();
                enterState(State.WAIT_FOR_PUSHER_RETRACT);
                break;

            case WAIT_FOR_PUSHER_RETRACT:
                if (hasWaited(RobotConstants.LAUNCH_PUSHER_RETRACT_SETTLE_TIME_MS)) {
                    enterState(State.CLOSE_EARLY_STOPPER);
                }
                break;

            case CLOSE_EARLY_STOPPER:
                ballFeeder.closeEarlyStopper();
                enterState(State.WAIT_FOR_STOPPER_CLOSED);
                break;

            case WAIT_FOR_STOPPER_CLOSED:
                if (hasWaited(RobotConstants.LAUNCH_STOPPER_CLOSE_SETTLE_TIME_MS)) {
                    if (ballsProcessed >= RobotConstants.LAUNCH_MAXIMUM_BALLS_PER_SEQUENCE) {
                        enterState(State.SLOW_FLYWHEEL);
                    } else {
                        enterState(State.CHECK_NEXT_BALL);
                    }
                }
                break;

            case CHECK_NEXT_BALL:
                checkForNextBall();
                break;

            case SLOW_FLYWHEEL:
                flyWheel.setTargetSpeed(RobotConstants.LAUNCH_MINIMUM_FLYWHEEL_SPEED_TICKS_PER_SECOND);
                enterState(State.WAIT_FOR_MINIMUM_SPEED);
                break;

            case WAIT_FOR_MINIMUM_SPEED:
                waitForMinimumFlywheelSpeed();
                break;

            case IDLE:
            case COMPLETE:
            case ERROR:
            case CANCELLED:
            default:
                break;
        }

        reportTelemetry();
    }

    /** Cancels an active sequence and leaves the feed mechanism in its safe pose. */
    public void cancel() {
        if (!isActive()) {
            return;
        }
        if (driveTrain.isAutoDriveActive()) {
            driveTrain.stopAutoDrive();
        }
        driveTrain.stopImmediately();
        flyWheel.stop();
        ballFeeder.reset();
        errorMessage = "Launch sequence cancelled.";
        enterState(State.CANCELLED);
        reportTelemetry();
    }

    /** Returns whether the sequence is between its start and terminal states. */
    public boolean isActive() {
        return state != State.IDLE
                && state != State.COMPLETE
                && state != State.ERROR
                && state != State.CANCELLED;
    }

    /** Returns true while odometry is correcting the robot's launch position. */
    public boolean isDrivingToLaunchPosition() {
        return state == State.DRIVE_TO_LAUNCH_POSITION;
    }

    public State getState() {
        return state;
    }

    public int getShotsFired() {
        return shotsFired;
    }

    public int getOpponentBallsRejected() {
        return opponentBallsRejected;
    }

    public String getErrorMessage() {
        return errorMessage;
    }

    private void waitForShotReadiness() {
        if (hasFlywheelFault()) {
            fail(getFlywheelFaultMessage());
            return;
        }

        double allowedSpeedError = currentShotTargetSpeed
                * RobotConstants.LAUNCH_FLYWHEEL_READY_TOLERANCE_FRACTION;
        double actualSpeed = Math.abs(flyWheel.getCurrentSpeed());
        boolean flywheelReady = Math.abs(actualSpeed - currentShotTargetSpeed) <= allowedSpeedError;
        boolean aimerSettled = hasWaited(RobotConstants.LAUNCH_AIMER_SETTLE_TIME_MS);
        if (flywheelReady && aimerSettled) {
            if (rejectingOpponentBall) {
                driveTrain.stopImmediately();
                enterState(State.STAGE_PUSHER);
            } else {
                checkLaunchPosition();
            }
        } else if (hasWaited(RobotConstants.LAUNCH_FLYWHEEL_READY_TIMEOUT_MS)) {
            fail("Flywheel did not reach the configured target speed before timeout.");
        }
    }

    private void checkLaunchPosition() {
        if (shouldSkipAutoNavigation()) {
            driveTrain.stopImmediately();
            enterState(State.STAGE_PUSHER);
            return;
        }

        if (driveTrain.getOdometry() == null) {
            fail("Nav: BLOCKED (ODO_FAULT)");
            return;
        }

        targetWaypoint = findNearestLaunchWaypoint();
        if (targetWaypoint == null) {
            if (errorMessage.isEmpty()) {
                errorMessage = "Configure at least one valid alliance launch position in RobotConstants.";
            }
            fail(errorMessage);
            return;
        }

        if (isWithinWaypointTolerance(targetWaypoint)) {
            driveTrain.stopImmediately();
            enterState(State.STAGE_PUSHER);
            return;
        }

        if (!driveTrain.driveTo(targetWaypoint)) {
            fail(driveTrain.getLastAutoDriveError());
            return;
        }
        enterState(State.DRIVE_TO_LAUNCH_POSITION);
    }

    private void updateDriveToLaunchPosition() {
        if (driveTrain.isEStopped()) {
            fail("Drivetrain emergency stop interrupted launch-position correction.");
            return;
        }
        if (odometryBypassed) {
            driveTrain.stopImmediately();
            enterState(State.STAGE_PUSHER);
            return;
        }
        if (poseInvalid || driveTrain.getOdometryState() == DriveTrain.OdometryState.POSE_INVALID) {
            fail("Nav: BLOCKED (POSE_INVALID)");
            return;
        }

        if (driveTrain.isAutoDriveActive()) {
            driveTrain.updateAutoDrive();
        }
        if (driveTrain.isAutoDriveActive()) {
            return;
        }

        if (driveTrain.getLastAutoDriveResult() != DriveTrain.AutoDriveResult.SUCCESS) {
            fail("Launch-position correction failed: " + driveTrain.getLastAutoDriveError());
            return;
        }
        driveTrain.stopImmediately();
        enterState(State.STAGE_PUSHER);
    }

    private void waitForBallToReachFlywheel() {
        if (hasFlywheelFault()) {
            fail(getFlywheelFaultMessage());
            return;
        }

        double minimumExpectedSpeed = currentShotTargetSpeed
                * (1.0 - RobotConstants.LAUNCH_FLYWHEEL_SPEED_DROP_FRACTION);
        if (Math.abs(flyWheel.getCurrentSpeed()) <= minimumExpectedSpeed) {
            shotsFired++;
            enterState(State.WAIT_AFTER_SHOT);
        } else if (hasWaited(RobotConstants.LAUNCH_FLYWHEEL_DROP_TIMEOUT_MS)) {
            fail("Flywheel speed did not drop enough to confirm the ball feed.");
        }
    }

    private void checkForNextBall() {
        Aimer.BallType detectedBallType = aimer.getLastDetectedBallType();
        if (detectedBallType != Aimer.BallType.UNKNOWN) {
            configureShot(detectedBallType);
        } else if (hasWaited(RobotConstants.LAUNCH_NEXT_BALL_DETECTION_TIMEOUT_MS)) {
            enterState(State.SLOW_FLYWHEEL);
        }
    }

    private void waitForMinimumFlywheelSpeed() {
        double maximumExpectedSpeed = RobotConstants.LAUNCH_MINIMUM_FLYWHEEL_SPEED_TICKS_PER_SECOND
                * (1.0 + RobotConstants.LAUNCH_SHUTDOWN_SPEED_TOLERANCE_FRACTION);
        if (Math.abs(flyWheel.getCurrentSpeed()) <= maximumExpectedSpeed) {
            flyWheel.stop();
            ballFeeder.reset();
            errorMessage = "";
            enterState(State.COMPLETE);
        } else if (hasWaited(RobotConstants.LAUNCH_FLYWHEEL_SHUTDOWN_TIMEOUT_MS)) {
            fail("Flywheel did not slow to the configured minimum speed before timeout.");
        }
    }

    private void configureShot(Aimer.BallType ballType) {
        if (ballType == Aimer.BallType.UNKNOWN) {
            fail("No ball detected by the color sensor.");
            return;
        }

        rejectingOpponentBall = isOpponentBall(ballType);
        if (!rejectingOpponentBall) {
            if (shouldSkipAutoNavigation()) {
                targetWaypoint = null;
            } else if (!autoDriveReady || !driveTrain.isOdometryReliable()) {
                fail(driveTrain.getNavBlockReason().isEmpty()
                        ? "Nav: BLOCKED (ODO_FAULT)"
                        : driveTrain.getNavBlockReason());
                return;
            } else {
                targetWaypoint = findNearestLaunchWaypoint();
                if (targetWaypoint == null) {
                    if (errorMessage.isEmpty()) {
                        errorMessage = "Configure at least one launch pose for the current HIVE orientation in RobotConstants.";
                    }
                    fail(errorMessage);
                    return;
                }
            }
        }

        currentBallType = ballType;
        if (rejectingOpponentBall) {
            currentShotTargetSpeed = RobotConstants.OPPONENT_BALL_EJECT_TARGET_SPEED_TICKS_PER_SECOND;
            currentShotAimerPosition = RobotConstants.AIMER_POSITION_LARGE_BALLS;
        } else if (ballType == Aimer.BallType.SMALL_YELLOW) {
            currentShotTargetSpeed = RobotConstants.FLYWHEEL_SMALL_BALL_TARGET_SPEED;
            currentShotAimerPosition = RobotConstants.AIMER_POSITION_SMALL_BALLS;
        } else {
            currentShotTargetSpeed = RobotConstants.FLYWHEEL_LARGE_BALL_TARGET_SPEED;
            currentShotAimerPosition = RobotConstants.AIMER_POSITION_LARGE_BALLS;
        }

        if (currentShotTargetSpeed <= 0.0 || !Double.isFinite(currentShotTargetSpeed)) {
            fail("Configured flywheel target speed must be a positive finite value.");
            return;
        }

        aimer.setPosition(currentShotAimerPosition);
        flyWheel.setTargetSpeed(currentShotTargetSpeed);
        enterState(State.WAIT_FOR_FLYWHEEL);
    }

    private boolean isOpponentBall(Aimer.BallType ballType) {
        return (RobotConstants.TEAM_COLOR_BLUE && ballType == Aimer.BallType.LARGE_RED)
                || (!RobotConstants.TEAM_COLOR_BLUE && ballType == Aimer.BallType.LARGE_BLUE);
    }

    private boolean hasFlywheelFault() {
        return flyWheel.isEStopped() || flyWheel.isStallDetected() || flyWheel.isEncoderFault();
    }

    private String getFlywheelFaultMessage() {
        if (flyWheel.isEStopped()) {
            return "Flywheel emergency stop is active.";
        }
        if (flyWheel.isStallDetected()) {
            return "Flywheel jam detected by motor stall monitoring.";
        }
        return "Flywheel encoder fault detected.";
    }

    private DriveTrain.Waypoint findNearestLaunchWaypoint() {
        // Launch positions are robot-center field poses, matching odometry and driveTo().
        double[][] positions = RobotConstants.TEAM_COLOR_BLUE
                ? RobotConstants.BLUE_LAUNCH_POSITIONS
                : RobotConstants.RED_LAUNCH_POSITIONS;
        String allianceName = RobotConstants.TEAM_COLOR_BLUE ? "Blue" : "Red";
        double nearestDistance = Double.POSITIVE_INFINITY;
        DriveTrain.Waypoint nearestWaypoint = null;

        int firstIndex = hiveTipped ? 2 : 0;
        for (int index = firstIndex; index < firstIndex + 2; index++) {
            double[] position = positions[index];
            if (position == null || position.length < RobotConstants.LAUNCH_POSITION_COORDINATE_COUNT) {
                errorMessage = allianceName + " launch position " + (index + 1) + " needs X, Y, and heading.";
                return null;
            }

            boolean isUnconfigured = Double.isNaN(position[0])
                    && Double.isNaN(position[1])
                    && Double.isNaN(position[2]);
            if (isUnconfigured) {
                continue;
            }
            if (!Double.isFinite(position[0]) || !Double.isFinite(position[1]) || !Double.isFinite(position[2])) {
                errorMessage = allianceName + " launch position " + (index + 1) + " contains invalid coordinates.";
                return null;
            }

            double distance = Math.hypot(
                    position[0] - driveTrain.getPoseX(),
                    position[1] - driveTrain.getPoseY()
            );
            if (distance < nearestDistance) {
                nearestDistance = distance;
                nearestWaypoint = new DriveTrain.Waypoint(
                        position[0],
                        position[1],
                        position[2],
                        allianceName + "LaunchPosition" + (index + 1)
                );
            }
        }
        return nearestWaypoint;
    }

    private boolean isWithinWaypointTolerance(DriveTrain.Waypoint waypoint) {
        double distance = Math.hypot(
                waypoint.x - driveTrain.getPoseX(),
                waypoint.y - driveTrain.getPoseY()
        );
        double headingDifferenceRadians = Math.toRadians(waypoint.heading - driveTrain.getHeadingDegrees());
        double headingErrorDegrees = Math.abs(Math.toDegrees(Math.atan2(
                Math.sin(headingDifferenceRadians),
                Math.cos(headingDifferenceRadians)
        )));
        return distance <= RobotConstants.AUTO_DRIVE_POS_TOLERANCE_CM
                && headingErrorDegrees <= RobotConstants.AUTO_DRIVE_HEADING_TOLERANCE_DEGREES;
    }

    private String getServoConfigurationError() {
        if (!isValidServoPosition(RobotConstants.BALL_PUSHER_START_POSITION)
                || !isValidServoPosition(RobotConstants.BALL_PUSHER_STAGE_POSITION)
                || !isValidServoPosition(RobotConstants.BALL_PUSHER_FULL_POSITION)
                || !isValidServoPosition(RobotConstants.EARLY_STOPPER_CLOSED_POSITION)
                || !isValidServoPosition(RobotConstants.EARLY_STOPPER_OPEN_POSITION)) {
            return "Launcher servo positions must be finite values from 0.0 to 1.0 in RobotConstants.";
        }
        if (Math.abs(RobotConstants.BALL_PUSHER_START_POSITION - RobotConstants.BALL_PUSHER_STAGE_POSITION) < 0.01
                || Math.abs(RobotConstants.BALL_PUSHER_STAGE_POSITION - RobotConstants.BALL_PUSHER_FULL_POSITION) < 0.01
                || Math.abs(RobotConstants.EARLY_STOPPER_CLOSED_POSITION - RobotConstants.EARLY_STOPPER_OPEN_POSITION) < 0.01) {
            return "Pusher start/stage/full and stopper open/closed positions must differ in RobotConstants.";
        }
        if (RobotConstants.LAUNCH_MAXIMUM_BALLS_PER_SEQUENCE < 1) {
            return "Launch maximum ball count must be at least one.";
        }
        if (RobotConstants.LAUNCH_FLYWHEEL_SPEED_DROP_FRACTION <= 0.0
                || RobotConstants.LAUNCH_FLYWHEEL_SPEED_DROP_FRACTION >= 1.0) {
            return "Flywheel speed-drop fraction must be greater than zero and less than one.";
        }
        double opponentEjectSpeed = RobotConstants.OPPONENT_BALL_EJECT_TARGET_SPEED_TICKS_PER_SECOND;
        if (!Double.isFinite(opponentEjectSpeed)
                || opponentEjectSpeed <= RobotConstants.LAUNCH_MINIMUM_FLYWHEEL_SPEED_TICKS_PER_SECOND
                || opponentEjectSpeed >= Math.min(
                        RobotConstants.FLYWHEEL_SMALL_BALL_TARGET_SPEED,
                        RobotConstants.FLYWHEEL_LARGE_BALL_TARGET_SPEED
                )) {
            return "Opponent-ball eject speed must be above spin-down speed and below scoring speeds.";
        }
        if (RobotConstants.LAUNCH_OPPONENT_BALL_EJECT_FEED_TIME_MS <= 0) {
            return "Opponent-ball eject feed time must be greater than zero.";
        }
        return "";
    }

    private boolean isValidServoPosition(double position) {
        return Double.isFinite(position)
                && position >= RobotConstants.SERVO_POSITION_MINIMUM
                && position <= RobotConstants.SERVO_POSITION_MAXIMUM;
    }

    private boolean hasWaited(long milliseconds) {
        return stateTimer.milliseconds() >= milliseconds;
    }

    private void enterState(State nextState) {
        state = nextState;
        stateTimer.reset();
    }

    private void fail(String message) {
        errorMessage = message;
        if (driveTrain.isAutoDriveActive()) {
            driveTrain.stopAutoDrive();
        }
        driveTrain.stopImmediately();
        flyWheel.stop();
        ballFeeder.reset();
        enterState(State.ERROR);
        reportTelemetry();
    }

    private void reportTelemetry() {
        TelemetryServer server = TelemetryServer.getInstance();
        server.setSubsystemTelemetry("launchSequence", "state", state.name());
        server.setSubsystemTelemetry("launchSequence", "ballType", currentBallType.name());
        server.setSubsystemTelemetry("launchSequence", "shotsFired", shotsFired);
        server.setSubsystemTelemetry("launchSequence", "ballsProcessed", ballsProcessed);
        server.setSubsystemTelemetry("launchSequence", "opponentBallsRejected", opponentBallsRejected);
        server.setSubsystemTelemetry("launchSequence", "rejectingOpponentBall", rejectingOpponentBall);
        server.setSubsystemTelemetry("launchSequence", "targetSpeed", currentShotTargetSpeed);
        server.setSubsystemTelemetry("launchSequence", "targetWaypoint",
                targetWaypoint == null ? "none" : targetWaypoint.name);
        server.setSubsystemTelemetry("launchSequence", "error", errorMessage);

        if (isActive()) {
            server.setCurrentTask("Launch sequence: " + state.name());
        } else if (state == State.ERROR) {
            server.setCurrentTask("Launch sequence failed: " + errorMessage);
        } else if (state == State.COMPLETE) {
            server.setCurrentTask("Launch sequence complete");
        }
    }
}
