package org.firstinspires.ftc.teamcode.robot.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.config.HardwareNames;
import org.firstinspires.ftc.teamcode.config.RobotConstants;
import org.firstinspires.ftc.teamcode.robot.debug.TelemetryServer;
import org.firstinspires.ftc.teamcode.robot.odometry.TwoWheelOdometry;
import org.firstinspires.ftc.teamcode.util.EmergencyStop;
import org.firstinspires.ftc.teamcode.util.MotorErrorTracker;
import org.firstinspires.ftc.teamcode.util.MotorFaultDetector;
import org.firstinspires.ftc.teamcode.util.MotorUtils;
import org.firstinspires.ftc.teamcode.util.PIDController;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.Comparator;
import java.util.List;
import java.util.PriorityQueue;

/**
 * Mecanum drive subsystem with optional two-pod IMU odometry.
 * <p>
 * Provides robot-centric mecanum power mixing, smooth acceleration/deceleration
 * ramping, BRAKE zero-power behavior, odometry-based waypoint auto-drive, and
 * centralized motor error monitoring via {@link MotorFaultDetector} and
 * {@link MotorErrorTracker}.
 */
public class DriveTrain {
    private static final double ROUTE_GRID_SPACING_CM = 5.0;

    private double accelerationRate = RobotConstants.DRIVETRAIN_ACCELERATION_RATE;
    private double decelerationRate = RobotConstants.DRIVETRAIN_DECELERATION_RATE;

    private static final double MAX_DELTA_TIME = RobotConstants.DRIVETRAIN_MAX_DELTA_TIME_SECONDS;

    private final DcMotor frontLeftMotor;
    private final DcMotor frontRightMotor;
    private final DcMotor backLeftMotor;
    private final DcMotor backRightMotor;
    private final MotorFaultDetector frontLeftFaultDetector;
    private final MotorFaultDetector frontRightFaultDetector;
    private final MotorFaultDetector backLeftFaultDetector;
    private final MotorFaultDetector backRightFaultDetector;
    private final TwoWheelOdometry odometry;

    /** Scale factor for precision driving (0.0 to 1.0). */
    public double speedMultiplier = 1.0;

    private final ElapsedTime timer = new ElapsedTime();
    private double lastTimeSeconds = 0.0;

    private double targetFrontLeftPower = 0.0;
    private double targetFrontRightPower = 0.0;
    private double targetBackLeftPower = 0.0;
    private double targetBackRightPower = 0.0;
    private double currentFrontLeftPower = 0.0;
    private double currentFrontRightPower = 0.0;
    private double currentBackLeftPower = 0.0;
    private double currentBackRightPower = 0.0;

    public DriveTrain(HardwareMap hardwareMap) {
        frontLeftMotor = configureMecanumMotor(
                hardwareMap,
                HardwareNames.FRONT_LEFT_DRIVE_MOTOR,
                RobotConstants.MECANUM_REVERSE_FRONT_LEFT
        );
        frontRightMotor = configureMecanumMotor(
                hardwareMap,
                HardwareNames.FRONT_RIGHT_DRIVE_MOTOR,
                RobotConstants.MECANUM_REVERSE_FRONT_RIGHT
        );
        backLeftMotor = configureMecanumMotor(
                hardwareMap,
                HardwareNames.BACK_LEFT_DRIVE_MOTOR,
                RobotConstants.MECANUM_REVERSE_BACK_LEFT
        );
        backRightMotor = configureMecanumMotor(
                hardwareMap,
                HardwareNames.BACK_RIGHT_DRIVE_MOTOR,
                RobotConstants.MECANUM_REVERSE_BACK_RIGHT
        );

        frontLeftFaultDetector = createDriveFaultDetector(frontLeftMotor, "frontLeft");
        frontRightFaultDetector = createDriveFaultDetector(frontRightMotor, "frontRight");
        backLeftFaultDetector = createDriveFaultDetector(backLeftMotor, "backLeft");
        backRightFaultDetector = createDriveFaultDetector(backRightMotor, "backRight");

        odometry = RobotConstants.ODOMETRY_INSTALLED
                ? new TwoWheelOdometry(hardwareMap)
                : null;

        timer.reset();
    }

    private DcMotor configureMecanumMotor(HardwareMap hardwareMap, String name, boolean reverse) {
        DcMotor motor = hardwareMap.get(DcMotor.class, name);
        motor.setDirection(reverse ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        MotorUtils.clearMotorState(motor);
        return motor;
    }

    private MotorFaultDetector createDriveFaultDetector(DcMotor motor, String motorName) {
        MotorFaultDetector detector = new MotorFaultDetector(motor, "driveTrain", motorName);
        detector.setPresetThresholds("drivetrain");
        detector.setEncoderCheckEnabled(RobotConstants.MECANUM_MOTORS_HAVE_ENCODERS);
        MotorErrorTracker.getInstance().register(detector);
        return detector;
    }

    /** Tune ramp speeds (power change per second). */
    public void setRampRates(double accelerationPerSec, double decelerationPerSec) {
        this.accelerationRate = Math.max(RobotConstants.DRIVETRAIN_MIN_RAMP_RATE, accelerationPerSec);
        this.decelerationRate = Math.max(RobotConstants.DRIVETRAIN_MIN_RAMP_RATE, decelerationPerSec);
    }

    public void setSpeedMultiplier(double multiplier) {
        speedMultiplier = Math.max(0.0, multiplier);
    }

    public double getSpeedMultiplier() {
        return speedMultiplier;
    }

    /**
     * Sets robot-centric mecanum target powers.
     *
     * @param forward forward velocity (-1.0 to 1.0, positive = forward)
     * @param strafe  strafe velocity (-1.0 to 1.0, positive = right)
     * @param turn    rotation velocity (-1.0 to 1.0, positive = clockwise/right)
     */
    public void setMecanumPowers(double forward, double strafe, double turn) {
        double frontLeftPower = forward + strafe + turn;
        double frontRightPower = forward - strafe - turn;
        double backLeftPower = forward - strafe + turn;
        double backRightPower = forward + strafe - turn;

        double maximumMagnitude = Math.max(
                1.0,
                Math.max(
                        Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower)),
                        Math.max(Math.abs(backLeftPower), Math.abs(backRightPower))
                )
        );

        targetFrontLeftPower = clip((frontLeftPower / maximumMagnitude) * speedMultiplier);
        targetFrontRightPower = clip((frontRightPower / maximumMagnitude) * speedMultiplier);
        targetBackLeftPower = clip((backLeftPower / maximumMagnitude) * speedMultiplier);
        targetBackRightPower = clip((backRightPower / maximumMagnitude) * speedMultiplier);
    }

    /** Eased stop: ramps all motors down to 0 using the decel rate, then brakes. */
    public void stop() {
        targetFrontLeftPower = 0.0;
        targetFrontRightPower = 0.0;
        targetBackLeftPower = 0.0;
        targetBackRightPower = 0.0;
    }

    /** Immediate stop, bypasses easing. Use for emergencies / end of OpMode. */
    public void stopImmediately() {
        stop();
        autoDriveActive = false;
        currentPath.clear();
        positionHoldActive = false;
        currentFrontLeftPower = 0.0;
        currentFrontRightPower = 0.0;
        currentBackLeftPower = 0.0;
        currentBackRightPower = 0.0;
        frontLeftMotor.setPower(0.0);
        frontRightMotor.setPower(0.0);
        backLeftMotor.setPower(0.0);
        backRightMotor.setPower(0.0);
    }

    // ---- Sensors & Pose ----

    public TwoWheelOdometry getOdometry() {
        return odometry;
    }

    public void resetOdometry() {
        if (odometry != null) {
            odometry.resetPose();
        }
    }

    public double getPoseX() {
        return odometry != null ? odometry.getXPositionCentimeters() : 0.0;
    }

    public double getPoseY() {
        return odometry != null ? odometry.getYPositionCentimeters() : 0.0;
    }

    public double getHeadingDegrees() {
        return odometry != null ? odometry.getHeadingDegrees() : 0.0;
    }

    /** Returns whether odometry and the heading controller are ready for heading mode. */
    public boolean canControlHeading() {
        return odometry != null && headingController != null;
    }

    /** Calculates a bounded turn correction toward a field-relative heading target. */
    public double calculateHeadingHoldTurn(double targetHeadingDegrees) {
        if (!canControlHeading()) {
            return 0.0;
        }
        return headingController.calculate(normalizeAngle(targetHeadingDegrees), getHeadingDegrees());
    }

    /** Clears accumulated heading-controller state after changing drive modes. */
    public void resetHeadingController() {
        if (headingController != null) {
            headingController.reset();
        }
    }

    /**
     * Enables active position/heading hold at the current odometry pose.
     * Returns false when odometry is unavailable.
     */
    public boolean setPositionHoldEnabled(boolean enabled) {
        if (!enabled) {
            positionHoldActive = false;
            return true;
        }
        if (odometry == null) {
            return false;
        }

        positionHoldTargetX = odometry.getXPositionCentimeters();
        positionHoldTargetY = odometry.getYPositionCentimeters();
        positionHoldTargetHeading = odometry.getHeadingDegrees();
        lastPositionHoldX = positionHoldTargetX;
        lastPositionHoldY = positionHoldTargetY;
        lastPositionHoldHeading = positionHoldTargetHeading;
        lastPositionHoldTimeNanos = System.nanoTime();
        positionHoldActive = true;
        return true;
    }

    public boolean isPositionHoldActive() {
        return positionHoldActive;
    }

    /**
     * Applies disturbance-aware PD corrections to return to the captured pose.
     * The position reference stays fixed until hold is disabled.
     */
    public boolean updatePositionHold() {
        if (!positionHoldActive || odometry == null) {
            return false;
        }

        long nowNanos = System.nanoTime();
        double deltaTime = (nowNanos - lastPositionHoldTimeNanos) / 1_000_000_000.0;
        deltaTime = Math.max(0.005, Math.min(0.1, deltaTime));

        double currentX = odometry.getXPositionCentimeters();
        double currentY = odometry.getYPositionCentimeters();
        double currentHeading = odometry.getHeadingDegrees();
        double velocityX = (currentX - lastPositionHoldX) / deltaTime;
        double velocityY = (currentY - lastPositionHoldY) / deltaTime;
        double headingRate = normalizeAngle(currentHeading - lastPositionHoldHeading) / deltaTime;

        lastPositionHoldX = currentX;
        lastPositionHoldY = currentY;
        lastPositionHoldHeading = currentHeading;
        lastPositionHoldTimeNanos = nowNanos;

        double errorX = positionHoldTargetX - currentX;
        double errorY = positionHoldTargetY - currentY;
        double errorDistance = Math.hypot(errorX, errorY);
        double stiffness = errorDistance > RobotConstants.POSITION_HOLD_PUSH_THRESHOLD_CM
                ? Math.min(2.0, errorDistance / RobotConstants.POSITION_HOLD_PUSH_THRESHOLD_CM)
                : 1.0;

        double fieldForward = errorDistance <= RobotConstants.POSITION_HOLD_DEADBAND_CM
                ? 0.0
                : limit(
                        errorX * RobotConstants.POSITION_HOLD_KP * stiffness
                                - velocityX * RobotConstants.POSITION_HOLD_KD,
                        RobotConstants.POSITION_HOLD_MAX_POWER
                );
        double fieldStrafe = errorDistance <= RobotConstants.POSITION_HOLD_DEADBAND_CM
                ? 0.0
                : limit(
                        errorY * RobotConstants.POSITION_HOLD_KP * stiffness
                                - velocityY * RobotConstants.POSITION_HOLD_KD,
                        RobotConstants.POSITION_HOLD_MAX_POWER
                );

        double headingError = normalizeAngle(positionHoldTargetHeading - currentHeading);
        double turnCorrection = limit(
                headingError * RobotConstants.POSITION_HOLD_HEADING_KP
                        - headingRate * RobotConstants.POSITION_HOLD_HEADING_KD,
                RobotConstants.POSITION_HOLD_MAX_TURN
        );

        double headingRadians = Math.toRadians(currentHeading);
        double robotForward = fieldForward * Math.cos(headingRadians)
                + fieldStrafe * Math.sin(headingRadians);
        double robotStrafe = -fieldForward * Math.sin(headingRadians)
                + fieldStrafe * Math.cos(headingRadians);
        setMecanumPowers(robotForward, -robotStrafe, -turnCorrection);
        return true;
    }

    public double getFrontLeftPower() {
        return currentFrontLeftPower;
    }

    public double getFrontRightPower() {
        return currentFrontRightPower;
    }

    public double getBackLeftPower() {
        return currentBackLeftPower;
    }

    public double getBackRightPower() {
        return currentBackRightPower;
    }

    public boolean isLeftStallDetected() {
        return frontLeftFaultDetector.isStallDetected() || backLeftFaultDetector.isStallDetected();
    }

    public boolean isRightStallDetected() {
        return frontRightFaultDetector.isStallDetected() || backRightFaultDetector.isStallDetected();
    }

    public boolean isLeftEncoderFault() {
        return frontLeftFaultDetector.isEncoderFault() || backLeftFaultDetector.isEncoderFault();
    }

    public boolean isRightEncoderFault() {
        return frontRightFaultDetector.isEncoderFault() || backRightFaultDetector.isEncoderFault();
    }

    public static final String SUBSYSTEM_KEY = "driveTrain";

    /** Returns true if the drivetrain is currently locked by global or auto E-Stop. */
    public boolean isEStopped() {
        return EmergencyStop.getInstance().isSubsystemStopped(SUBSYSTEM_KEY);
    }

    /** Clears an active Auto E-Stop on the drivetrain and resets drive fault detectors. */
    public void clearAutoEStop() {
        EmergencyStop.getInstance().clearSubsystem(SUBSYSTEM_KEY);
        frontLeftFaultDetector.reset();
        frontRightFaultDetector.reset();
        backLeftFaultDetector.reset();
        backRightFaultDetector.reset();
    }

    // ---- Continuous control ----

    /** Call this once per loop from the OpMode. */
    public void update() {
        double now = timer.seconds();
        double dt = Math.min(Math.max(0.0, now - lastTimeSeconds), MAX_DELTA_TIME);
        lastTimeSeconds = now;

        EmergencyStop emergencyStop = EmergencyStop.getInstance();
        if (emergencyStop.isSubsystemStopped(SUBSYSTEM_KEY)) {
            stopImmediately();
            if (odometry != null) {
                odometry.update();
            }
            reportTelemetry();
            return;
        }

        currentFrontLeftPower = ramp(currentFrontLeftPower, targetFrontLeftPower, dt);
        currentFrontRightPower = ramp(currentFrontRightPower, targetFrontRightPower, dt);
        currentBackLeftPower = ramp(currentBackLeftPower, targetBackLeftPower, dt);
        currentBackRightPower = ramp(currentBackRightPower, targetBackRightPower, dt);

        frontLeftMotor.setPower(currentFrontLeftPower);
        frontRightMotor.setPower(currentFrontRightPower);
        backLeftMotor.setPower(currentBackLeftPower);
        backRightMotor.setPower(currentBackRightPower);

        double flSpeed = RobotConstants.MECANUM_MOTORS_HAVE_ENCODERS
                ? MotorUtils.getMotorVelocityTicksPerSec(frontLeftMotor) : 0.0;
        double frSpeed = RobotConstants.MECANUM_MOTORS_HAVE_ENCODERS
                ? MotorUtils.getMotorVelocityTicksPerSec(frontRightMotor) : 0.0;
        double blSpeed = RobotConstants.MECANUM_MOTORS_HAVE_ENCODERS
                ? MotorUtils.getMotorVelocityTicksPerSec(backLeftMotor) : 0.0;
        double brSpeed = RobotConstants.MECANUM_MOTORS_HAVE_ENCODERS
                ? MotorUtils.getMotorVelocityTicksPerSec(backRightMotor) : 0.0;

        frontLeftFaultDetector.update(currentFrontLeftPower, frontLeftMotor.getCurrentPosition(), flSpeed);
        frontRightFaultDetector.update(currentFrontRightPower, frontRightMotor.getCurrentPosition(), frSpeed);
        backLeftFaultDetector.update(currentBackLeftPower, backLeftMotor.getCurrentPosition(), blSpeed);
        backRightFaultDetector.update(currentBackRightPower, backRightMotor.getCurrentPosition(), brSpeed);

        checkDriveAutoEStop(emergencyStop, frontLeftFaultDetector, frontRightFaultDetector,
                backLeftFaultDetector, backRightFaultDetector);

        if (odometry != null) {
            odometry.update();
        }

        reportTelemetry();
    }

    private void checkDriveAutoEStop(EmergencyStop emergencyStop, MotorFaultDetector... detectors) {
        for (MotorFaultDetector detector : detectors) {
            if (detector == null) continue;
            boolean trigger = (RobotConstants.AUTO_ESTOP_DRIVETRAIN_ON_OVERCURRENT
                    && detector.isOvercurrentDetected())
                    || (RobotConstants.AUTO_ESTOP_DRIVETRAIN_ON_STALL && detector.isStallDetected());
            if (trigger) {
                String reason = detector.getName() + " " + detector.getPrimaryError().getShortLabel()
                        + ": " + detector.getErrorMessage();
                emergencyStop.triggerSubsystem(SUBSYSTEM_KEY, reason);
                stopImmediately();
                return;
            }
        }
    }

    private double ramp(double current, double target, double dt) {
        boolean decelerating = Math.abs(target) < Math.abs(current)
                || (Math.signum(target) != Math.signum(current) && current != 0.0);

        double maxStep = (decelerating ? decelerationRate : accelerationRate) * dt;
        double error = target - current;

        if (Math.abs(error) <= maxStep) {
            return target;
        }
        return current + Math.copySign(maxStep, error);
    }

    private double clip(double power) {
        return Math.max(
                RobotConstants.DRIVETRAIN_OUTPUT_MIN,
                Math.min(RobotConstants.DRIVETRAIN_OUTPUT_MAX, power)
        );
    }

    private void reportTelemetry() {
        TelemetryServer server = TelemetryServer.getInstance();
        server.setSubsystemTelemetry("driveTrain", "mode", odometry != null ? "mecanum+odo" : "mecanum");
        server.setSubsystemTelemetry("driveTrain", "speedMultiplier", speedMultiplier);
        server.setSubsystemTelemetry("driveTrain", "frontLeftPower", currentFrontLeftPower);
        server.setSubsystemTelemetry("driveTrain", "frontRightPower", currentFrontRightPower);
        server.setSubsystemTelemetry("driveTrain", "backLeftPower", currentBackLeftPower);
        server.setSubsystemTelemetry("driveTrain", "backRightPower", currentBackRightPower);
        server.setSubsystemTelemetry("driveTrain", "leftStall", isLeftStallDetected());
        server.setSubsystemTelemetry("driveTrain", "rightStall", isRightStallDetected());
        server.setSubsystemTelemetry("driveTrain", "leftEncoderFault", isLeftEncoderFault());
        server.setSubsystemTelemetry("driveTrain", "rightEncoderFault", isRightEncoderFault());
        server.setSubsystemTelemetry("driveTrain", "emergencyStopped", isEStopped());
        server.setSubsystemTelemetry("driveTrain", "positionHoldActive", positionHoldActive);
    }

    private static double limit(double value, double maximumMagnitude) {
        return Math.max(-maximumMagnitude, Math.min(maximumMagnitude, value));
    }

    // =========================================================================
    // Odometry-Based Auto-Drive with Obstacle Avoidance
    // =========================================================================

    /**
     * Auto-drive waypoint representing the robot-center field position and heading.
     */
    public static class Waypoint {
        public final double x, y, heading;
        public final String name;

        public Waypoint(double x, double y, double heading) {
            this(x, y, heading, String.format("WP(%.0f,%.0f,%.0f\u00B0)", x, y, heading));
        }

        public Waypoint(double x, double y, double heading, String name) {
            this.x = x;
            this.y = y;
            this.heading = heading;
            this.name = name == null ? String.format("WP(%.0f,%.0f,%.0f\u00B0)", x, y, heading) : name;
        }

        public static Waypoint fromArray(double[] poseCoordinates, String name) {
            if (poseCoordinates == null
                    || poseCoordinates.length < RobotConstants.FIELD_POSE_COORDINATE_COUNT
                    || !Double.isFinite(poseCoordinates[0])
                    || !Double.isFinite(poseCoordinates[1])
                    || !Double.isFinite(poseCoordinates[2])) {
                return null;
            }
            return new Waypoint(
                    poseCoordinates[0],
                    poseCoordinates[1],
                    poseCoordinates[2],
                    name
            );
        }

        public static Waypoint fromArray(double[] poseCoordinates) {
            return fromArray(poseCoordinates, null);
        }
    }

    private static final class RouteSearchEntry {
        private final int index;
        private final double cost;
        private final double estimatedTotalCost;

        private RouteSearchEntry(int index, double cost, double estimatedTotalCost) {
            this.index = index;
            this.cost = cost;
            this.estimatedTotalCost = estimatedTotalCost;
        }
    }

    private static boolean isValidWaypoint(Waypoint waypoint) {
        return waypoint != null
                && Double.isFinite(waypoint.x)
                && Double.isFinite(waypoint.y)
                && Double.isFinite(waypoint.heading);
    }

    /**
     * Result of an auto-drive operation.
     */
    public enum AutoDriveResult {
        SUCCESS,
        TIMEOUT,
        OBSTACLE_DETECTED,
        ODOMETRY_FAULT,
        E_STOP_TRIGGERED,
        WAYPOINT_UNREACHABLE
    }

    // Auto-drive state
    private PIDController xPositionController;
    private PIDController yPositionController;
    private PIDController headingController;
    private List<Waypoint> currentPath = new ArrayList<>();
    private int currentWaypointIndex = 0;
    private long waypointStartTime = 0;
    private double lastOdometryX = 0, lastOdometryY = 0;
    private double lastOdometryHeading = 0.0;
    private long lastOdometryChangeTime = 0;
    private boolean autoDriveActive = false;
    private AutoDriveResult lastResult = AutoDriveResult.SUCCESS;
    private String lastErrorMessage = "";
    private boolean positionHoldActive = false;
    private double positionHoldTargetX;
    private double positionHoldTargetY;
    private double positionHoldTargetHeading;
    private double lastPositionHoldX;
    private double lastPositionHoldY;
    private double lastPositionHoldHeading;
    private long lastPositionHoldTimeNanos;

    /**
     * Initializes the auto-drive controllers. Call once after robot initialization.
     */
    public boolean initAutoDrive() {
        if (odometry == null) {
            lastResult = AutoDriveResult.WAYPOINT_UNREACHABLE;
            lastErrorMessage = "Odometry is not installed";
            return false;
        }

        xPositionController = new PIDController(
                RobotConstants.AUTO_DRIVE_POS_KP,
                RobotConstants.AUTO_DRIVE_POS_KI,
                RobotConstants.AUTO_DRIVE_POS_KD,
                0.0
        );
        xPositionController.setOutputBounds(-RobotConstants.AUTO_DRIVE_MAX_SPEED, RobotConstants.AUTO_DRIVE_MAX_SPEED);
        xPositionController.setIntegralLimit(RobotConstants.AUTO_DRIVE_POSITION_INTEGRAL_LIMIT);

        yPositionController = new PIDController(
                RobotConstants.AUTO_DRIVE_POS_KP,
                RobotConstants.AUTO_DRIVE_POS_KI,
                RobotConstants.AUTO_DRIVE_POS_KD,
                0.0
        );
        yPositionController.setOutputBounds(-RobotConstants.AUTO_DRIVE_MAX_SPEED, RobotConstants.AUTO_DRIVE_MAX_SPEED);
        yPositionController.setIntegralLimit(RobotConstants.AUTO_DRIVE_POSITION_INTEGRAL_LIMIT);

        headingController = new PIDController(
                RobotConstants.AUTO_DRIVE_HEADING_KP,
                RobotConstants.AUTO_DRIVE_HEADING_KI,
                RobotConstants.AUTO_DRIVE_HEADING_KD,
                0.0
        );
        headingController.setOutputBounds(-RobotConstants.AUTO_TURN_MAX_SPEED, RobotConstants.AUTO_TURN_MAX_SPEED);
        headingController.setIntegralLimit(RobotConstants.AUTO_DRIVE_HEADING_INTEGRAL_LIMIT);
        headingController.setContinuousInput(-180, 180);
        lastErrorMessage = "";
        return true;
    }

    /**
     * Starts driving to a single waypoint using odometry.
     *
     * @param targetX      target robot-center field X position in centimeters
     * @param targetY      target robot-center field Y position in centimeters
     * @param targetHeading target heading in degrees
     * @return true if auto-drive started, false if not available
     */
    public boolean driveTo(double targetX, double targetY, double targetHeading) {
        return driveTo(new Waypoint(targetX, targetY, targetHeading));
    }

    /**
     * Starts driving to a waypoint using odometry.
     *
     * @param waypoint the target robot-center field waypoint
     * @return true if auto-drive started, false if not available
     */
    public boolean driveTo(Waypoint waypoint) {
        if (!isValidWaypoint(waypoint)) {
            lastResult = AutoDriveResult.WAYPOINT_UNREACHABLE;
            lastErrorMessage = "Waypoint is missing or contains invalid coordinates";
            return false;
        }
        if (odometry == null || xPositionController == null
                || yPositionController == null || headingController == null) {
            lastResult = AutoDriveResult.WAYPOINT_UNREACHABLE;
            lastErrorMessage = "Odometry or auto-drive controllers are not initialized";
            return false;
        }
        if (isEStopped()) {
            lastResult = AutoDriveResult.E_STOP_TRIGGERED;
            lastErrorMessage = "Drivetrain E-Stopped";
            return false;
        }

        List<Waypoint> plannedPath = planRouteToWaypoint(
                odometry.getXPositionCentimeters(),
                odometry.getYPositionCentimeters(),
                odometry.getHeadingDegrees(),
                waypoint
        );
        if (plannedPath == null) {
            lastResult = AutoDriveResult.WAYPOINT_UNREACHABLE;
            lastErrorMessage = "No safe route to waypoint (" + waypoint.name + ")";
            return false;
        }
        return startAutoDrive(plannedPath);
    }

    /**
     * Starts driving through a sequence of waypoints.
     *
     * @param waypoints list of waypoints to follow in order
     * @return true if auto-drive started, false if not available
     */
    public boolean driveThrough(List<Waypoint> waypoints) {
        if (odometry == null || xPositionController == null
                || yPositionController == null || headingController == null) {
            lastResult = AutoDriveResult.WAYPOINT_UNREACHABLE;
            lastErrorMessage = "Odometry or auto-drive controllers are not initialized";
            return false;
        }
        if (isEStopped()) {
            lastResult = AutoDriveResult.E_STOP_TRIGGERED;
            lastErrorMessage = "Drivetrain E-Stopped";
            return false;
        }
        if (waypoints == null || waypoints.isEmpty()) {
            lastResult = AutoDriveResult.WAYPOINT_UNREACHABLE;
            lastErrorMessage = "Empty waypoint list";
            return false;
        }
        for (Waypoint waypoint : waypoints) {
            if (!isValidWaypoint(waypoint)) {
                lastResult = AutoDriveResult.WAYPOINT_UNREACHABLE;
                lastErrorMessage = "Path contains a missing or invalid waypoint";
                return false;
            }
        }

        List<Waypoint> plannedPath = new ArrayList<>();
        double routeStartX = odometry.getXPositionCentimeters();
        double routeStartY = odometry.getYPositionCentimeters();
        double routeStartHeading = odometry.getHeadingDegrees();
        for (Waypoint waypoint : waypoints) {
            List<Waypoint> segment = planRouteToWaypoint(
                    routeStartX,
                    routeStartY,
                    routeStartHeading,
                    waypoint
            );
            if (segment == null) {
                lastResult = AutoDriveResult.WAYPOINT_UNREACHABLE;
                lastErrorMessage = "No safe route to waypoint (" + waypoint.name + ")";
                return false;
            }
            plannedPath.addAll(segment);
            routeStartX = waypoint.x;
            routeStartY = waypoint.y;
            routeStartHeading = waypoint.heading;
        }
        return startAutoDrive(plannedPath);
    }

    private boolean startAutoDrive(List<Waypoint> path) {
        currentPath = new ArrayList<>(path);
        currentWaypointIndex = 0;
        waypointStartTime = System.currentTimeMillis();
        lastOdometryX = odometry.getXPositionCentimeters();
        lastOdometryY = odometry.getYPositionCentimeters();
        lastOdometryHeading = odometry.getHeadingDegrees();
        lastOdometryChangeTime = System.currentTimeMillis();

        xPositionController.reset();
        yPositionController.reset();
        headingController.reset();
        autoDriveActive = true;
        lastResult = AutoDriveResult.SUCCESS;
        lastErrorMessage = "";
        return true;
    }

    private List<Waypoint> planRouteToWaypoint(
            double startX,
            double startY,
            double startHeading,
            Waypoint target
    ) {
        if (!isRoutePointClear(startX, startY, startHeading)
                || !isRoutePointClear(target.x, target.y, target.heading)) {
            return null;
        }

        if (!checkPathObstacle(
                startX, startY, startHeading,
                target.x, target.y, target.heading
        )) {
            return Collections.singletonList(target);
        }

        int gridWidth = (int) Math.floor(
                RobotConstants.FIELD_LENGTH_CM / ROUTE_GRID_SPACING_CM
        ) + 1;
        int gridHeight = (int) Math.floor(
                RobotConstants.FIELD_WIDTH_CM / ROUTE_GRID_SPACING_CM
        ) + 1;
        int gridSize = gridWidth * gridHeight;
        int startIndex = gridSize;
        int goalIndex = gridSize + 1;
        double[] gridX = new double[gridSize];
        double[] gridY = new double[gridSize];
        boolean[] traversable = new boolean[gridSize];
        boolean[] connectsToGoal = new boolean[gridSize];
        List<Integer> startConnections = new ArrayList<>();
        double gridOriginX = -RobotConstants.HALF_FIELD_LENGTH_CM;
        double gridOriginY = -RobotConstants.HALF_FIELD_WIDTH_CM;
        double maximumConnectionDistance = ROUTE_GRID_SPACING_CM * 2.0;

        for (int row = 0; row < gridHeight; row++) {
            for (int column = 0; column < gridWidth; column++) {
                int index = row * gridWidth + column;
                double x = gridOriginX + column * ROUTE_GRID_SPACING_CM;
                double y = gridOriginY + row * ROUTE_GRID_SPACING_CM;
                gridX[index] = x;
                gridY[index] = y;
                if (!isRoutePointClear(x, y, target.heading)) {
                    continue;
                }

                traversable[index] = true;
                if (Math.hypot(x - startX, y - startY) <= maximumConnectionDistance
                        && !checkPathObstacle(
                        startX, startY, startHeading, x, y, target.heading
                )) {
                    startConnections.add(index);
                }
                if (Math.hypot(x - target.x, y - target.y) <= maximumConnectionDistance
                        && !checkPathObstacle(
                        x, y, target.heading, target.x, target.y, target.heading
                )) {
                    connectsToGoal[index] = true;
                }
            }
        }

        double[] bestCost = new double[gridSize + 2];
        int[] parent = new int[gridSize + 2];
        boolean[] visited = new boolean[gridSize + 2];
        Arrays.fill(bestCost, Double.POSITIVE_INFINITY);
        Arrays.fill(parent, -1);
        Comparator<RouteSearchEntry> entryComparator =
                (left, right) -> Double.compare(left.estimatedTotalCost, right.estimatedTotalCost);
        PriorityQueue<RouteSearchEntry> openSet = new PriorityQueue<>(entryComparator);

        for (int index : startConnections) {
            double cost = Math.hypot(gridX[index] - startX, gridY[index] - startY);
            bestCost[index] = cost;
            parent[index] = startIndex;
            openSet.add(new RouteSearchEntry(
                    index,
                    cost,
                    cost + Math.hypot(gridX[index] - target.x, gridY[index] - target.y)
            ));
        }

        while (!openSet.isEmpty()) {
            RouteSearchEntry entry = openSet.poll();
            int currentIndex = entry.index;
            if (entry.cost > bestCost[currentIndex] || visited[currentIndex]) {
                continue;
            }
            visited[currentIndex] = true;
            if (currentIndex == goalIndex) {
                break;
            }
            if (connectsToGoal[currentIndex]) {
                double goalCost = bestCost[currentIndex]
                        + Math.hypot(gridX[currentIndex] - target.x, gridY[currentIndex] - target.y);
                if (goalCost < bestCost[goalIndex]) {
                    bestCost[goalIndex] = goalCost;
                    parent[goalIndex] = currentIndex;
                    openSet.add(new RouteSearchEntry(
                            goalIndex,
                            goalCost,
                            goalCost
                    ));
                }
            }

            int currentColumn = currentIndex % gridWidth;
            int currentRow = currentIndex / gridWidth;
            for (int rowOffset = -1; rowOffset <= 1; rowOffset++) {
                for (int columnOffset = -1; columnOffset <= 1; columnOffset++) {
                    if (rowOffset == 0 && columnOffset == 0) {
                        continue;
                    }
                    int column = currentColumn + columnOffset;
                    int row = currentRow + rowOffset;
                    if (column < 0 || column >= gridWidth || row < 0 || row >= gridHeight) {
                        continue;
                    }
                    int neighborIndex = row * gridWidth + column;
                    if (!traversable[neighborIndex] || visited[neighborIndex]
                            || checkPathObstacle(
                            gridX[currentIndex], gridY[currentIndex], target.heading,
                            gridX[neighborIndex], gridY[neighborIndex], target.heading
                    )) {
                        continue;
                    }

                    double newCost = bestCost[currentIndex]
                            + Math.hypot(
                            gridX[neighborIndex] - gridX[currentIndex],
                            gridY[neighborIndex] - gridY[currentIndex]
                    );
                    if (newCost >= bestCost[neighborIndex]) {
                        continue;
                    }
                    bestCost[neighborIndex] = newCost;
                    parent[neighborIndex] = currentIndex;
                    openSet.add(new RouteSearchEntry(
                            neighborIndex,
                            newCost,
                            newCost + Math.hypot(
                                    gridX[neighborIndex] - target.x,
                                    gridY[neighborIndex] - target.y
                            )
                    ));
                }
            }
        }

        if (parent[goalIndex] < 0) {
            return null;
        }

        List<Waypoint> rawPath = new ArrayList<>();
        for (int index = parent[goalIndex]; index != startIndex; index = parent[index]) {
            if (index < 0 || index >= gridSize) {
                return null;
            }
            rawPath.add(new Waypoint(
                    gridX[index],
                    gridY[index],
                    target.heading,
                    "Route to " + target.name
            ));
        }
        Collections.reverse(rawPath);
        rawPath.add(target);

        List<Waypoint> simplifiedPath = new ArrayList<>();
        double segmentStartX = startX;
        double segmentStartY = startY;
        double segmentStartHeading = startHeading;
        int pathIndex = 0;
        while (pathIndex < rawPath.size()) {
            int furthestVisibleIndex = -1;
            for (int candidateIndex = pathIndex; candidateIndex < rawPath.size(); candidateIndex++) {
                Waypoint candidate = rawPath.get(candidateIndex);
                if (!checkPathObstacle(
                        segmentStartX, segmentStartY, segmentStartHeading,
                        candidate.x, candidate.y, candidate.heading
                )) {
                    furthestVisibleIndex = candidateIndex;
                }
            }
            if (furthestVisibleIndex < pathIndex) {
                return null;
            }
            Waypoint next = rawPath.get(furthestVisibleIndex);
            simplifiedPath.add(next);
            segmentStartX = next.x;
            segmentStartY = next.y;
            segmentStartHeading = next.heading;
            pathIndex = furthestVisibleIndex + 1;
        }
        return simplifiedPath;
    }

    private boolean isRoutePointClear(double x, double y, double heading) {
        return !checkPathObstacle(x, y, heading, x, y, heading);
    }

    /**
     * Stops the current auto-drive operation.
     */
    public void stopAutoDrive() {
        autoDriveActive = false;
        currentPath.clear();
        currentWaypointIndex = 0;
        stop();
    }

    /**
     * Updates the auto-drive control loop. Call once per OpMode loop.
     * Handles waypoint following, obstacle avoidance, and fault detection.
     *
     * @return true if auto-drive is still active, false if completed or failed
     */
    public boolean updateAutoDrive() {
        if (!autoDriveActive || odometry == null) {
            return false;
        }

        // Check E-Stop
        if (isEStopped()) {
            lastResult = AutoDriveResult.E_STOP_TRIGGERED;
            lastErrorMessage = "E-Stop triggered during auto-drive";
            stopAutoDrive();
            return false;
        }

        // Check waypoint timeout
        if (System.currentTimeMillis() - waypointStartTime > RobotConstants.AUTO_DRIVE_WAYPOINT_TIMEOUT_MS) {
            lastResult = AutoDriveResult.TIMEOUT;
            lastErrorMessage = String.format("Timeout at waypoint %d (%s)",
                    currentWaypointIndex,
                    currentWaypointIndex < currentPath.size() ? currentPath.get(currentWaypointIndex).name : "unknown");
            stopAutoDrive();
            return false;
        }

        // Get current pose
        double currentX = odometry.getXPositionCentimeters();
        double currentY = odometry.getYPositionCentimeters();
        double currentHeading = odometry.getHeadingDegrees();

        // Check odometry fault (motors powered but no position change)
        double distanceMoved = Math.hypot(currentX - lastOdometryX, currentY - lastOdometryY);
        double headingMoved = Math.abs(normalizeAngle(currentHeading - lastOdometryHeading));
        double motorPower = Math.max(
                Math.abs(currentFrontLeftPower),
                Math.max(Math.abs(currentFrontRightPower),
                        Math.max(Math.abs(currentBackLeftPower), Math.abs(currentBackRightPower)))
        );

        if (motorPower > RobotConstants.AUTO_DRIVE_ODOMETRY_FAULT_POWER_THRESHOLD
                && distanceMoved < RobotConstants.AUTO_DRIVE_ODOMETRY_FAULT_MINIMUM_MOVEMENT_CM
                && headingMoved < RobotConstants.AUTO_DRIVE_ODOMETRY_FAULT_MINIMUM_HEADING_CHANGE_DEGREES) {
            if (System.currentTimeMillis() - lastOdometryChangeTime > RobotConstants.AUTO_DRIVE_ODOMETRY_FAULT_TIMEOUT_MS) {
                lastResult = AutoDriveResult.ODOMETRY_FAULT;
                lastErrorMessage = String.format("Odometry fault: motors powered (%.2f) but no position change for %dms",
                        motorPower, RobotConstants.AUTO_DRIVE_ODOMETRY_FAULT_TIMEOUT_MS);
                stopAutoDrive();
                return false;
            }
        } else if (distanceMoved >= RobotConstants.AUTO_DRIVE_ODOMETRY_FAULT_MINIMUM_MOVEMENT_CM
                || headingMoved >= RobotConstants.AUTO_DRIVE_ODOMETRY_FAULT_MINIMUM_HEADING_CHANGE_DEGREES) {
            lastOdometryX = currentX;
            lastOdometryY = currentY;
            lastOdometryHeading = currentHeading;
            lastOdometryChangeTime = System.currentTimeMillis();
        }

        // Get current waypoint
        if (currentWaypointIndex >= currentPath.size()) {
            // All waypoints reached
            lastResult = AutoDriveResult.SUCCESS;
            lastErrorMessage = "Path completed";
            stopAutoDrive();
            return false;
        }

        Waypoint target = currentPath.get(currentWaypointIndex);

        // Check for obstacles on path to waypoint
        if (checkPathObstacle(
                currentX,
                currentY,
                currentHeading,
                target.x,
                target.y,
                target.heading
        )) {
            // lastResult = AutoDriveResult.OBSTACLE_DETECTED;
            // lastErrorMessage = String.format("Obstacle detected on path to waypoint %d (%s)",
            //         currentWaypointIndex, target.name);
            // stopAutoDrive();
            // return false;
        }

        // Calculate position errors
        double errorX = target.x - currentX;
        double errorY = target.y - currentY;
        double distanceToTarget = Math.hypot(errorX, errorY);

        // Calculate heading error (shortest angular distance)
        double targetHeading = target.heading;
        double headingError = normalizeAngle(targetHeading - currentHeading);

        // Check if waypoint reached
        if (distanceToTarget <= RobotConstants.AUTO_DRIVE_POS_TOLERANCE_CM
                && Math.abs(headingError) <= RobotConstants.AUTO_DRIVE_HEADING_TOLERANCE_DEGREES) {
            // Waypoint reached, advance to next
            currentWaypointIndex++;
            if (currentWaypointIndex >= currentPath.size()) {
                // All waypoints completed
                lastResult = AutoDriveResult.SUCCESS;
                lastErrorMessage = "Path completed";
                stopAutoDrive();
                return false;
            }
            // Reset controllers for next waypoint
            waypointStartTime = System.currentTimeMillis();
            xPositionController.reset();
            yPositionController.reset();
            headingController.reset();
            target = currentPath.get(currentWaypointIndex);
            targetHeading = target.heading;
        }

        // Calculate PID outputs
        double forwardOutput = xPositionController.calculate(target.x, currentX);
        double strafeOutput = yPositionController.calculate(target.y, currentY);
        double turnOutput = headingController.calculate(targetHeading, currentHeading);

        // Apply field-centric correction: transform robot-frame outputs to field frame
        double cosHeading = Math.cos(Math.toRadians(currentHeading));
        double sinHeading = Math.sin(Math.toRadians(currentHeading));

        // Robot-frame forward/strafe from field-frame PID outputs
        double robotForward = forwardOutput * cosHeading + strafeOutput * sinHeading;
        double robotStrafe = -forwardOutput * sinHeading + strafeOutput * cosHeading;

        // Set mecanum powers
        setMecanumPowers(robotForward, -robotStrafe, -turnOutput);

        return true;
    }

    /**
     * Checks if the straight-line path from (x1,y1) to (x2,y2) intersects any field obstacle.
     *
     * @param x1 start X
     * @param y1 start Y
     * @param x2 end X
     * @param y2 end Y
     * @return true if obstacle detected, false if clear
     */
    private boolean checkPathObstacle(
            double x1,
            double y1,
            double heading1,
            double x2,
            double y2,
            double heading2
    ) {
        double robotRadius = RobotConstants.ROBOT_COLLISION_RADIUS_CM
                + RobotConstants.OBSTACLE_CLEARANCE_CM;
        double hiveCollisionRadius = robotRadius
                + RobotConstants.HIVE_SUPPORT_COLLISION_RADIUS_CM;
        for (double supportSign : new double[]{-1.0, 1.0}) {
            double supportX = supportSign * RobotConstants.HIVE_SUPPORT_CENTER_X_CM;
            if (lineCapsuleIntersection(
                    x1,
                    y1,
                    x2,
                    y2,
                    supportX,
                    -RobotConstants.HIVE_SUPPORT_HALF_LENGTH_CM,
                    supportX,
                    RobotConstants.HIVE_SUPPORT_HALF_LENGTH_CM,
                    hiveCollisionRadius
            )) {
                return true;
            }
        }

        double[][] obstacles = {
                RobotConstants.OBSTACLE_BLUE_FLOWER,
                RobotConstants.OBSTACLE_RED_FLOWER,
                RobotConstants.OBSTACLE_AUDIENCE_FLOWER,
                RobotConstants.OBSTACLE_FAR_WALL_FLOWER
        };

        for (double[] obstacleCoordinates : obstacles) {
            double obstacleX = obstacleCoordinates[0];
            double obstacleY = obstacleCoordinates[1];
            double obstacleRadius = obstacleCoordinates[2] + robotRadius;
            if (lineCircleIntersection(
                    x1,
                    y1,
                    x2,
                    y2,
                    obstacleX,
                    obstacleY,
                    obstacleRadius
            )) {
                return true;
            }
        }

        if (!isInsideField(x1, y1, heading1) || !isInsideField(x2, y2, heading2)) {
            return true;
        }

        return false;
    }

    private boolean isInsideField(double x, double y, double headingDegrees) {
        double headingRadians = Math.toRadians(headingDegrees);
        double halfExtentX = Math.abs(Math.cos(headingRadians)) * RobotConstants.ROBOT_HALF_LENGTH_CM
                + Math.abs(Math.sin(headingRadians)) * RobotConstants.ROBOT_HALF_WIDTH_CM;
        double halfExtentY = Math.abs(Math.sin(headingRadians)) * RobotConstants.ROBOT_HALF_LENGTH_CM
                + Math.abs(Math.cos(headingRadians)) * RobotConstants.ROBOT_HALF_WIDTH_CM;
        return Math.abs(x) + halfExtentX
                <= RobotConstants.HALF_FIELD_LENGTH_CM + RobotConstants.FIELD_EDGE_TOLERANCE_CM
                && Math.abs(y) + halfExtentY
                <= RobotConstants.HALF_FIELD_WIDTH_CM + RobotConstants.FIELD_EDGE_TOLERANCE_CM;
    }

    /**
     * Checks if a line segment intersects a circle.
     */
    private boolean lineCircleIntersection(double x1, double y1, double x2, double y2,
                                           double centerX, double centerY, double radius) {
        double dx = x2 - x1;
        double dy = y2 - y1;
        double fx = x1 - centerX;
        double fy = y1 - centerY;
        double endX = x2 - centerX;
        double endY = y2 - centerY;

        if (fx * fx + fy * fy <= radius * radius
                || endX * endX + endY * endY <= radius * radius) {
            return true;
        }

        double a = dx * dx + dy * dy;
        if (a == 0.0) {
            return fx * fx + fy * fy <= radius * radius;
        }
        double b = 2 * (fx * dx + fy * dy);
        double c = (fx * fx + fy * fy) - radius * radius;

        double discriminant = b * b - 4 * a * c;
        if (discriminant < 0) return false;

        discriminant = Math.sqrt(discriminant);
        double t1 = (-b - discriminant) / (2 * a);
        double t2 = (-b + discriminant) / (2 * a);

        return (t1 >= 0 && t1 <= 1) || (t2 >= 0 && t2 <= 1);
    }

    private static boolean lineCapsuleIntersection(
            double pathX1,
            double pathY1,
            double pathX2,
            double pathY2,
            double capsuleX1,
            double capsuleY1,
            double capsuleX2,
            double capsuleY2,
            double radius
    ) {
        if (lineSegmentsIntersect(
                pathX1, pathY1, pathX2, pathY2,
                capsuleX1, capsuleY1, capsuleX2, capsuleY2
        )) {
            return true;
        }

        double minimumDistanceSquared = Math.min(
                Math.min(
                        pointSegmentDistanceSquared(
                                pathX1, pathY1, capsuleX1, capsuleY1, capsuleX2, capsuleY2
                        ),
                        pointSegmentDistanceSquared(
                                pathX2, pathY2, capsuleX1, capsuleY1, capsuleX2, capsuleY2
                        )
                ),
                Math.min(
                        pointSegmentDistanceSquared(
                                capsuleX1, capsuleY1, pathX1, pathY1, pathX2, pathY2
                        ),
                        pointSegmentDistanceSquared(
                                capsuleX2, capsuleY2, pathX1, pathY1, pathX2, pathY2
                        )
                )
        );
        return minimumDistanceSquared <= radius * radius;
    }

    private static boolean lineSegmentsIntersect(
            double x1, double y1, double x2, double y2,
            double x3, double y3, double x4, double y4
    ) {
        double denominator = (x2 - x1) * (y4 - y3) - (y2 - y1) * (x4 - x3);
        double numeratorPath = (x3 - x1) * (y4 - y3) - (y3 - y1) * (x4 - x3);
        double numeratorCapsule = (x3 - x1) * (y2 - y1) - (y3 - y1) * (x2 - x1);

        if (Math.abs(denominator) < 1e-9) {
            return pointSegmentDistanceSquared(x1, y1, x3, y3, x4, y4) < 1e-12
                    || pointSegmentDistanceSquared(x2, y2, x3, y3, x4, y4) < 1e-12
                    || pointSegmentDistanceSquared(x3, y3, x1, y1, x2, y2) < 1e-12
                    || pointSegmentDistanceSquared(x4, y4, x1, y1, x2, y2) < 1e-12;
        }

        double pathFraction = numeratorPath / denominator;
        double capsuleFraction = numeratorCapsule / denominator;
        return pathFraction >= 0.0 && pathFraction <= 1.0
                && capsuleFraction >= 0.0 && capsuleFraction <= 1.0;
    }

    private static double pointSegmentDistanceSquared(
            double pointX,
            double pointY,
            double segmentX1,
            double segmentY1,
            double segmentX2,
            double segmentY2
    ) {
        double segmentX = segmentX2 - segmentX1;
        double segmentY = segmentY2 - segmentY1;
        double segmentLengthSquared = segmentX * segmentX + segmentY * segmentY;
        if (segmentLengthSquared == 0.0) {
            double dx = pointX - segmentX1;
            double dy = pointY - segmentY1;
            return dx * dx + dy * dy;
        }

        double fraction = ((pointX - segmentX1) * segmentX
                + (pointY - segmentY1) * segmentY) / segmentLengthSquared;
        fraction = Math.max(0.0, Math.min(1.0, fraction));
        double closestX = segmentX1 + fraction * segmentX;
        double closestY = segmentY1 + fraction * segmentY;
        double dx = pointX - closestX;
        double dy = pointY - closestY;
        return dx * dx + dy * dy;
    }

    /**
     * Normalizes angle to [-180, 180) degrees.
     */
    private static double normalizeAngle(double angle) {
        while (angle <= -180) angle += 360;
        while (angle > 180) angle -= 360;
        return angle;
    }

    // ---- Key Point Auto-Drive Methods (Easily Callable) ----

    public boolean driveToBlueHiveApproach() {
        return driveTo(Waypoint.fromArray(RobotConstants.BLUE_HIVE_APPROACH_POSE, "BlueHiveApproach"));
    }

    public boolean driveToRedHiveApproach() {
        return driveTo(Waypoint.fromArray(RobotConstants.RED_HIVE_APPROACH_POSE, "RedHiveApproach"));
    }

    public boolean driveToBlueFlowerApproach() {
        return driveTo(Waypoint.fromArray(RobotConstants.BLUE_FLOWER_APPROACH_POSE, "BlueFlowerApproach"));
    }

    public boolean driveToRedFlowerApproach() {
        return driveTo(Waypoint.fromArray(RobotConstants.RED_FLOWER_APPROACH_POSE, "RedFlowerApproach"));
    }

    public boolean driveToAudienceFlowerApproach() {
        return driveTo(Waypoint.fromArray(
                RobotConstants.AUDIENCE_FLOWER_APPROACH_POSE,
                "AudienceFlowerApproach"
        ));
    }

    public boolean driveToFarWallFlowerApproach() {
        return driveTo(Waypoint.fromArray(
                RobotConstants.FAR_WALL_FLOWER_APPROACH_POSE,
                "FarWallFlowerApproach"
        ));
    }

    public boolean driveToBlueGardenApproach() {
        return driveTo(Waypoint.fromArray(RobotConstants.BLUE_GARDEN_APPROACH_POSE, "BlueGardenApproach"));
    }

    public boolean driveToRedGardenApproach() {
        return driveTo(Waypoint.fromArray(RobotConstants.RED_GARDEN_APPROACH_POSE, "RedGardenApproach"));
    }

    /**
     * Drives to a blue alliance start position.
     *
     * @param position 1, 2, 3, or -1 for unknown
     */
    public boolean driveToBlueStartPosition(int position) {
        switch (position) {
            case 1: return driveTo(Waypoint.fromArray(RobotConstants.BLUE_START_POS_1, "BlueStartPos1"));
            case 2: return driveTo(Waypoint.fromArray(RobotConstants.BLUE_START_POS_2, "BlueStartPos2"));
            case 3: return driveTo(Waypoint.fromArray(RobotConstants.BLUE_START_POS_3, "BlueStartPos3"));
            default: return driveTo(Waypoint.fromArray(RobotConstants.BLUE_START_POS_UNK, "BlueStartPosUnk"));
        }
    }

    /**
     * Drives to a red alliance start position.
     *
     * @param position 1, 2, 3, or -1 for unknown
     */
    public boolean driveToRedStartPosition(int position) {
        switch (position) {
            case 1: return driveTo(Waypoint.fromArray(RobotConstants.RED_START_POS_1, "RedStartPos1"));
            case 2: return driveTo(Waypoint.fromArray(RobotConstants.RED_START_POS_2, "RedStartPos2"));
            case 3: return driveTo(Waypoint.fromArray(RobotConstants.RED_START_POS_3, "RedStartPos3"));
            default: return driveTo(Waypoint.fromArray(RobotConstants.RED_START_POS_UNK, "RedStartPosUnk"));
        }
    }

    public boolean driveThroughPath(Waypoint... waypoints) {
        if (waypoints == null) {
            return driveThrough(null);
        }
        List<Waypoint> list = new ArrayList<>();
        for (Waypoint wp : waypoints) {
            if (wp != null) list.add(wp);
        }
        return driveThrough(list);
    }

    // ---- Status Getters ----

    /** Returns true if auto-drive is currently active. */
    public boolean isAutoDriveActive() {
        return autoDriveActive;
    }

    /** Returns the result of the last auto-drive operation. */
    public AutoDriveResult getLastAutoDriveResult() {
        return lastResult;
    }

    /** Returns the error message from the last auto-drive operation. */
    public String getLastAutoDriveError() {
        return lastErrorMessage;
    }

    /** Returns the current waypoint index being pursued. */
    public int getCurrentWaypointIndex() {
        return currentWaypointIndex;
    }

    /** Returns the total number of waypoints in the current path. */
    public int getTotalWaypoints() {
        return currentPath.size();
    }

    /** Returns the name of the current target waypoint. */
    public String getCurrentWaypointName() {
        if (currentWaypointIndex < currentPath.size()) {
            return currentPath.get(currentWaypointIndex).name;
        }
        return "none";
    }
}
