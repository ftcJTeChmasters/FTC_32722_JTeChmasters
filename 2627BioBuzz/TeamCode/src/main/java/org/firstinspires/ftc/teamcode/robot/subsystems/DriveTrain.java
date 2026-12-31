package org.firstinspires.ftc.teamcode.robot.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.config.HardwareNames;
import org.firstinspires.ftc.teamcode.config.RobotConstants;
import org.firstinspires.ftc.teamcode.robot.debug.TelemetryServer;
import org.firstinspires.ftc.teamcode.robot.odometry.TwoWheelOdometry;
import org.firstinspires.ftc.teamcode.robot.control.TractionControl;
import org.firstinspires.ftc.teamcode.robot.control.VirtualWallController;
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
    private final VoltageSensor voltageSensor;
    private final TractionControl tractionControl = new TractionControl();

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
    private double frontLeftSpeedTicksPerSec = 0.0;
    private double frontRightSpeedTicksPerSec = 0.0;
    private double backLeftSpeedTicksPerSec = 0.0;
    private double backRightSpeedTicksPerSec = 0.0;
    public enum OdometryState {
        OK,
        POSE_INVALID,
        ODO_FAULT
    }

    public enum CornerCheckPhase {
        IDLE,
        PUSH_X_WALL,
        PAUSE,
        PUSH_Y_WALL,
        DONE,
        CANCELLED
    }

    private boolean odometryFunctionsEnabled = true;
    private boolean virtualWallOverrideActive;
    private double virtualWallScale = 1.0;
    private String virtualWallZone = "";
    private volatile String telemetryDriveMode = "";

    private boolean cornerCheckActive;
    private CornerCheckPhase cornerCheckPhase = CornerCheckPhase.IDLE;
    private Waypoint cornerCheckTargetPose;
    private double cornerCheckStartHeading;
    private long cornerCheckPhaseStartMs;
    private int cornerCheckAxisStartForwardTicks;
    private int cornerCheckAxisStartStrafeTicks;
    private int cornerCheckLastSampleForwardTicks;
    private int cornerCheckLastSampleStrafeTicks;
    private double cornerCheckAxisStartHeading;
    private long cornerCheckLowMoveSinceMs;
    private double cornerCheckAxisMaxWheelSpeed;
    private boolean cornerCheckXOk;
    private boolean cornerCheckYOk;
    private boolean cornerCheckLastClean;
    private String cornerCheckMessage = "";

    private boolean brownoutActive;
    private double brownoutPowerScale = 1.0;
    private boolean currentThrottleActive;
    private int lastPodCheckForwardTicks;
    private int lastPodCheckStrafeTicks;
    private long frozenPodSinceMs = -1L;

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
        voltageSensor = findVoltageSensor(hardwareMap);
        if (odometry != null) {
            lastPodCheckForwardTicks = odometry.getForwardTicks();
            lastPodCheckStrafeTicks = odometry.getStrafeTicks();
        }

        timer.reset();
    }

    private static VoltageSensor findVoltageSensor(HardwareMap hardwareMap) {
        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            return sensor;
        }
        return null;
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

    public void setVirtualWallOverrideActive(boolean active) {
        virtualWallOverrideActive = !odometryFunctionsEnabled || active;
    }

    public boolean isVirtualWallOverrideActive() {
        return virtualWallOverrideActive;
    }

    public void setOdometryFunctionsEnabled(boolean enabled) {
        odometryFunctionsEnabled = enabled;
        if (!enabled) {
            stopAutoDrive();
            cancelCornerCheck("BYPASS");
            setPositionHoldEnabled(false);
            tractionControl.setEnabled(false);
        }
        virtualWallOverrideActive = !enabled;
        virtualWallScale = 1.0;
        virtualWallZone = "";
    }

    public boolean areOdometryFunctionsEnabled() {
        return odometryFunctionsEnabled;
    }

    public double getVirtualWallScale() {
        return virtualWallScale;
    }

    public String getVirtualWallZone() {
        return virtualWallZone;
    }

    /**
     * Records the active control mode code for match replay:
     * M=manual, A=auto opmode, D=auto-drive, T=timed park,
     * L=launch sequence, P=position hold, H=heading hold, E=e-stop.
     */
    public void setTelemetryDriveMode(String modeCode) {
        telemetryDriveMode = modeCode == null ? "" : modeCode;
    }

    public String getTelemetryDriveMode() {
        return telemetryDriveMode;
    }

    public boolean isOdometryReliable() {
        return odometry != null && odometry.isReliable();
    }

    public boolean isHeadingReliable() {
        return odometry != null && odometry.isHeadingReliable();
    }

    public boolean areOdometrySensorsReliable() {
        return odometry != null && odometry.areSensorsReliable();
    }

    public boolean isPoseValid() {
        return odometry != null && !odometry.isPoseInvalid();
    }

    public void markPoseInvalid() {
        if (odometry != null) {
            odometry.markPoseInvalid();
        }
    }

    public void setPoseValid(boolean valid) {
        if (odometry != null) {
            odometry.setPoseValid(valid);
        }
    }

    public OdometryState getOdometryState() {
        if (!odometryFunctionsEnabled || odometry == null || !odometry.areSensorsReliable()) {
            return OdometryState.ODO_FAULT;
        }
        return odometry.isPoseInvalid() ? OdometryState.POSE_INVALID : OdometryState.OK;
    }

    public String getNavBlockReason() {
        if (!odometryFunctionsEnabled) {
            return "Nav: BLOCKED (BYPASS)";
        }
        if (odometry == null || !odometry.areSensorsReliable()) {
            return "Nav: BLOCKED (ODO_FAULT)";
        }
        if (odometry.isPoseInvalid()) {
            return "Nav: BLOCKED (POSE_INVALID)";
        }
        if (xPositionController == null || yPositionController == null || headingController == null) {
            return "Nav: BLOCKED (ODO_FAULT)";
        }
        return "";
    }

    public boolean setTractionControlEnabled(boolean enabled) {
        if (enabled && (!odometryFunctionsEnabled
                || !RobotConstants.TRACTION_CONTROL_AVAILABLE
                || !RobotConstants.MECANUM_MOTORS_HAVE_ENCODERS
                || odometry == null)) {
            return false;
        }
        tractionControl.setEnabled(enabled);
        return true;
    }

    public boolean isTractionControlEnabled() {
        return tractionControl.isEnabled();
    }

    public boolean isTractionControlSlipping() {
        return tractionControl.isSlipping();
    }

    public double getTractionPowerScale() {
        return tractionControl.getPowerScale();
    }

    public double getTractionSlipRatio() {
        return tractionControl.getSlipRatio();
    }

    public boolean areTractionSensorsValid() {
        return tractionControl.isSensorDataValid();
    }

    /**
     * Sets robot-centric mecanum target powers.
     *
     * @param forward forward velocity (-1.0 to 1.0, positive = forward)
     * @param strafe  strafe velocity (-1.0 to 1.0, positive = right)
     * @param turn    rotation velocity (-1.0 to 1.0, positive = clockwise/right)
     */
    public void setMecanumPowers(double forward, double strafe, double turn) {
        if (odometryFunctionsEnabled && odometry != null && RobotConstants.VIRTUAL_WALLS_ENABLED
                && !virtualWallOverrideActive && !cornerCheckActive && odometry.isReliable()) {
            double headingRadians = odometry.getHeadingRadians();
            double fieldX = forward * Math.cos(headingRadians) + strafe * Math.sin(headingRadians);
            double fieldY = forward * Math.sin(headingRadians) - strafe * Math.cos(headingRadians);
            VirtualWallController.Result result = VirtualWallController.constrain(
                    fieldX,
                    fieldY,
                    odometry.getXPositionCentimeters(),
                    odometry.getYPositionCentimeters(),
                    headingRadians,
                    odometry.getVelocityXCentimetersPerSecond(),
                    odometry.getVelocityYCentimetersPerSecond(),
                    turn,
                    Math.min(1.0, speedMultiplier)
            );
            virtualWallScale = result.scale;
            virtualWallZone = result.zoneId;
            forward = result.fieldX * Math.cos(headingRadians) + result.fieldY * Math.sin(headingRadians);
            strafe = result.fieldX * Math.sin(headingRadians) - result.fieldY * Math.cos(headingRadians);
            turn = result.turn;
        } else {
            virtualWallScale = 1.0;
            virtualWallZone = "";
        }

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

    /**
     * Sets field-relative translation powers while keeping turn robot-relative.
     * Uses IMU heading independently of absolute (X, Y) pose validity.
     *
     * @return false when odometry functions are bypassed or IMU heading is unavailable
     */
    public boolean setFieldCentricPowers(double fieldX, double fieldY, double turn) {
        if (!odometryFunctionsEnabled || !isHeadingReliable()) {
            return false;
        }

        double headingRadians = odometry.getHeadingRadians();
        double robotForward = fieldX * Math.cos(headingRadians) + fieldY * Math.sin(headingRadians);
        double robotStrafe = -fieldX * Math.sin(headingRadians) + fieldY * Math.cos(headingRadians);
        setMecanumPowers(robotForward, -robotStrafe, turn);
        return true;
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
        cornerCheckActive = false;
        currentPath.clear();
        positionHoldActive = false;
        virtualWallOverrideActive = !odometryFunctionsEnabled;
        virtualWallScale = 1.0;
        virtualWallZone = "";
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
            resetHeadingController();
        }
    }

    public boolean setOdometryPose(double xPositionCentimeters, double yPositionCentimeters, double headingDegrees) {
        return setOdometryPose(xPositionCentimeters, yPositionCentimeters, headingDegrees, true);
    }

    public boolean setOdometryPose(
            double xPositionCentimeters,
            double yPositionCentimeters,
            double headingDegrees,
            boolean markPoseValid
    ) {
        if (odometry == null
                || !Double.isFinite(xPositionCentimeters)
                || !Double.isFinite(yPositionCentimeters)
                || !Double.isFinite(headingDegrees)) {
            return false;
        }
        odometry.setPose(xPositionCentimeters, yPositionCentimeters, headingDegrees, markPoseValid);
        resetHeadingController();
        return true;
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

    /** Returns whether IMU heading and the heading controller are ready for heading mode. */
    public boolean canControlHeading() {
        return odometryFunctionsEnabled && isHeadingReliable() && headingController != null;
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
        if (!odometryFunctionsEnabled || !isOdometryReliable()) {
            return false;
        }

        virtualWallOverrideActive = false;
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
        if (!positionHoldActive || !odometryFunctionsEnabled || !isOdometryReliable()) {
            positionHoldActive = false;
            stop();
            return false;
        }

        long nowNanos = System.nanoTime();
        double deltaTime = (nowNanos - lastPositionHoldTimeNanos) / 1_000_000_000.0;
        deltaTime = Math.max(
                RobotConstants.POSITION_HOLD_MIN_DELTA_TIME_SECONDS,
                Math.min(RobotConstants.DRIVETRAIN_MAX_DELTA_TIME_SECONDS, deltaTime)
        );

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

    public double[] getDriveMotorCurrentsAmps() {
        return new double[]{
                frontLeftFaultDetector.getLastCurrentAmps(),
                frontRightFaultDetector.getLastCurrentAmps(),
                backLeftFaultDetector.getLastCurrentAmps(),
                backRightFaultDetector.getLastCurrentAmps()
        };
    }

    /** Returns the most recently sampled drive motor speeds in encoder ticks per second. */
    public double[] getDriveMotorSpeedsTicksPerSec() {
        if (!RobotConstants.MECANUM_MOTORS_HAVE_ENCODERS) {
            return new double[]{Double.NaN, Double.NaN, Double.NaN, Double.NaN};
        }
        return new double[]{
                frontLeftSpeedTicksPerSec,
                frontRightSpeedTicksPerSec,
                backLeftSpeedTicksPerSec,
                backRightSpeedTicksPerSec
        };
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

        updateBrownoutProtection(dt);
        double maxCurrent = maxAbsFinite(getDriveMotorCurrentsAmps());
        currentThrottleActive = !cornerCheckActive
                && maxCurrent >= RobotConstants.DRIVETRAIN_CURRENT_WARN_AMPS;
        double currentScale = currentThrottleActive
                ? RobotConstants.DRIVETRAIN_CURRENT_THROTTLE_SCALE
                : 1.0;
        double tractionScale = (odometryFunctionsEnabled && !cornerCheckActive)
                ? tractionControl.getPowerScale()
                : 1.0;
        double powerScale = cornerCheckActive
                ? 1.0
                : Math.min(tractionScale, Math.min(brownoutPowerScale, currentScale));
        currentFrontLeftPower = ramp(currentFrontLeftPower, targetFrontLeftPower * powerScale, dt);
        currentFrontRightPower = ramp(currentFrontRightPower, targetFrontRightPower * powerScale, dt);
        currentBackLeftPower = ramp(currentBackLeftPower, targetBackLeftPower * powerScale, dt);
        currentBackRightPower = ramp(currentBackRightPower, targetBackRightPower * powerScale, dt);

        frontLeftMotor.setPower(currentFrontLeftPower);
        frontRightMotor.setPower(currentFrontRightPower);
        backLeftMotor.setPower(currentBackLeftPower);
        backRightMotor.setPower(currentBackRightPower);

        double frontLeftSpeed = RobotConstants.MECANUM_MOTORS_HAVE_ENCODERS
                ? MotorUtils.getMotorVelocityTicksPerSec(frontLeftMotor) : 0.0;
        double frontRightSpeed = RobotConstants.MECANUM_MOTORS_HAVE_ENCODERS
                ? MotorUtils.getMotorVelocityTicksPerSec(frontRightMotor) : 0.0;
        double backLeftSpeed = RobotConstants.MECANUM_MOTORS_HAVE_ENCODERS
                ? MotorUtils.getMotorVelocityTicksPerSec(backLeftMotor) : 0.0;
        double backRightSpeed = RobotConstants.MECANUM_MOTORS_HAVE_ENCODERS
                ? MotorUtils.getMotorVelocityTicksPerSec(backRightMotor) : 0.0;
        frontLeftSpeedTicksPerSec = frontLeftSpeed;
        frontRightSpeedTicksPerSec = frontRightSpeed;
        backLeftSpeedTicksPerSec = backLeftSpeed;
        backRightSpeedTicksPerSec = backRightSpeed;

        frontLeftFaultDetector.update(currentFrontLeftPower, frontLeftMotor.getCurrentPosition(), frontLeftSpeed);
        frontRightFaultDetector.update(currentFrontRightPower, frontRightMotor.getCurrentPosition(), frontRightSpeed);
        backLeftFaultDetector.update(currentBackLeftPower, backLeftMotor.getCurrentPosition(), backLeftSpeed);
        backRightFaultDetector.update(currentBackRightPower, backRightMotor.getCurrentPosition(), backRightSpeed);

        checkDriveAutoEStop(emergencyStop, frontLeftFaultDetector, frontRightFaultDetector,
                backLeftFaultDetector, backRightFaultDetector);

        if (odometry != null) {
            odometry.update();
            checkFrozenPods(frontLeftSpeed, frontRightSpeed, backLeftSpeed, backRightSpeed);
            updateTractionControl(
                    frontLeftSpeed,
                    frontRightSpeed,
                    backLeftSpeed,
                    backRightSpeed,
                    dt
            );
        }

        reportTelemetry();
    }

    private void updateBrownoutProtection(double dt) {
        if (voltageSensor == null) {
            brownoutActive = false;
            brownoutPowerScale = 1.0;
            return;
        }
        double voltage = voltageSensor.getVoltage();
        if (!Double.isFinite(voltage) || voltage <= 0.0) {
            return;
        }
        if (voltage < RobotConstants.BROWNOUT_VOLTAGE_THRESHOLD) {
            brownoutActive = true;
        } else if (voltage >= RobotConstants.BROWNOUT_RECOVERY_VOLTAGE) {
            brownoutActive = false;
        }
        double targetScale = brownoutActive ? RobotConstants.BROWNOUT_POWER_SCALE : 1.0;
        double maxStep = RobotConstants.BROWNOUT_SCALE_RATE_PER_SECOND * Math.max(0.0, dt);
        if (Math.abs(targetScale - brownoutPowerScale) <= maxStep) {
            brownoutPowerScale = targetScale;
        } else {
            brownoutPowerScale += Math.copySign(maxStep, targetScale - brownoutPowerScale);
        }
    }

    private void checkFrozenPods(
            double frontLeftSpeed,
            double frontRightSpeed,
            double backLeftSpeed,
            double backRightSpeed
    ) {
        if (!odometryFunctionsEnabled || cornerCheckActive || !odometry.areSensorsReliable()) {
            frozenPodSinceMs = -1L;
            lastPodCheckForwardTicks = odometry.getForwardTicks();
            lastPodCheckStrafeTicks = odometry.getStrafeTicks();
            return;
        }

        int fwdTicks = odometry.getForwardTicks();
        int strafeTicks = odometry.getStrafeTicks();
        if (fwdTicks != lastPodCheckForwardTicks || strafeTicks != lastPodCheckStrafeTicks) {
            lastPodCheckForwardTicks = fwdTicks;
            lastPodCheckStrafeTicks = strafeTicks;
            frozenPodSinceMs = -1L;
            return;
        }

        double avgWheelSpeed = (Math.abs(frontLeftSpeed) + Math.abs(frontRightSpeed)
                + Math.abs(backLeftSpeed) + Math.abs(backRightSpeed)) / 4.0;
        boolean wheelsMoving = RobotConstants.MECANUM_MOTORS_HAVE_ENCODERS
                && !hasDriveEncoderFault()
                && avgWheelSpeed >= RobotConstants.ODOMETRY_POD_CHECK_WHEEL_SPEED_TICKS_PER_SEC;
        boolean imuTurning = Math.abs(odometry.getAngularVelocityRadiansPerSecond())
                >= RobotConstants.ODOMETRY_POD_CHECK_MIN_TURN_RAD_PER_SEC;
        if (!wheelsMoving && !imuTurning) {
            frozenPodSinceMs = -1L;
            return;
        }

        long nowMs = System.currentTimeMillis();
        if (frozenPodSinceMs < 0L) {
            frozenPodSinceMs = nowMs;
        } else if (nowMs - frozenPodSinceMs >= RobotConstants.ODOMETRY_FROZEN_POD_TIMEOUT_MS) {
            odometry.markPoseInvalid("pod stuck");
        }
    }

    public boolean hasDriveEncoderFault() {
        return isLeftEncoderFault() || isRightEncoderFault();
    }

    public boolean isBrownoutActive() {
        return brownoutActive;
    }

    public double getBrownoutPowerScale() {
        return brownoutPowerScale;
    }

    public boolean isCurrentThrottleActive() {
        return currentThrottleActive;
    }

    private void updateTractionControl(
            double frontLeftSpeed,
            double frontRightSpeed,
            double backLeftSpeed,
            double backRightSpeed,
            double deltaTimeSeconds
    ) {
        double headingRadians = odometry.getHeadingRadians();
        double velocityX = odometry.getVelocityXCentimetersPerSecond();
        double velocityY = odometry.getVelocityYCentimetersPerSecond();
        double forwardVelocity = velocityX * Math.cos(headingRadians)
                + velocityY * Math.sin(headingRadians);
        double leftVelocity = -velocityX * Math.sin(headingRadians)
                + velocityY * Math.cos(headingRadians);
        double turnVelocity = odometry.getAngularVelocityRadiansPerSecond()
                * (RobotConstants.DRIVE_WHEELBASE_CM + RobotConstants.DRIVE_TRACK_WIDTH_CM) / 2.0;
        double ticksPerCentimeter = RobotConstants.DRIVE_WHEEL_TICKS_PER_REVOLUTION
                / (Math.PI * RobotConstants.DRIVE_WHEEL_DIAMETER_CM);
        double[] expectedWheelSpeeds = {
                (forwardVelocity - leftVelocity - turnVelocity) * ticksPerCentimeter,
                (forwardVelocity + leftVelocity + turnVelocity) * ticksPerCentimeter,
                (forwardVelocity + leftVelocity - turnVelocity) * ticksPerCentimeter,
                (forwardVelocity - leftVelocity + turnVelocity) * ticksPerCentimeter
        };
        double[] measuredWheelSpeeds = {
                frontLeftSpeed, frontRightSpeed, backLeftSpeed, backRightSpeed
        };
        double commandedPower = Math.max(
                Math.max(Math.abs(targetFrontLeftPower), Math.abs(targetFrontRightPower)),
                Math.max(Math.abs(targetBackLeftPower), Math.abs(targetBackRightPower))
        );
        tractionControl.update(
                measuredWheelSpeeds,
                expectedWheelSpeeds,
                commandedPower,
                odometry.areSensorsReliable()
                        && RobotConstants.MECANUM_MOTORS_HAVE_ENCODERS
                        && !hasDriveEncoderFault(),
                deltaTimeSeconds,
                System.nanoTime() / 1_000_000L
        );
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
        server.setSubsystemTelemetry("driveTrain", "virtualWallScale", virtualWallScale);
        server.setSubsystemTelemetry("driveTrain", "virtualWallZone", virtualWallZone);
        server.setSubsystemTelemetry("driveTrain", "wallOverride", virtualWallOverrideActive);
        server.setSubsystemTelemetry("driveTrain", "tractionEnabled", tractionControl.isEnabled());
        server.setSubsystemTelemetry("driveTrain", "tractionSlipping", tractionControl.isSlipping());
        server.setSubsystemTelemetry("driveTrain", "tractionScale", tractionControl.getPowerScale());
        server.setSubsystemTelemetry("driveTrain", "tractionSensorsValid", tractionControl.isSensorDataValid());
        server.setSubsystemTelemetry("driveTrain", "odometryState", getOdometryState().name());
        server.setSubsystemTelemetry("driveTrain", "cornerCheckActive", cornerCheckActive);
        server.setSubsystemTelemetry("driveTrain", "brownoutActive", brownoutActive);
        server.setSubsystemTelemetry("driveTrain", "brownoutScale", brownoutPowerScale);
        server.setSubsystemTelemetry("driveTrain", "currentThrottle", currentThrottleActive);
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
    private double autoDriveStartX;
    private double autoDriveStartY;
    private double lastAutoDriveSampleX;
    private double lastAutoDriveSampleY;
    private double autoDriveDistanceTravelledCm;
    private long autoDriveStartTime;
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
        if (!odometryFunctionsEnabled || !isOdometryReliable()) {
            lastResult = AutoDriveResult.ODOMETRY_FAULT;
            lastErrorMessage = getNavBlockReason();
            return false;
        }
        if (odometry == null || xPositionController == null
                || yPositionController == null || headingController == null) {
            lastResult = AutoDriveResult.WAYPOINT_UNREACHABLE;
            lastErrorMessage = "Nav: BLOCKED (ODO_FAULT)";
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
        if (!odometryFunctionsEnabled || !isOdometryReliable()) {
            lastResult = AutoDriveResult.ODOMETRY_FAULT;
            lastErrorMessage = getNavBlockReason();
            return false;
        }
        if (odometry == null || xPositionController == null
                || yPositionController == null || headingController == null) {
            lastResult = AutoDriveResult.WAYPOINT_UNREACHABLE;
            lastErrorMessage = "Nav: BLOCKED (ODO_FAULT)";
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

    /**
     * Estimates the time to drive from the current pose to a target. The configured
     * speed is used before movement; active-drive ETA adapts to measured odometry.
     */
    public double estimateDriveTimeSeconds(Waypoint target) {
        return estimateDriveThroughTimeSeconds(
                target == null ? null : Collections.singletonList(target)
        );
    }

    /** Estimates a multi-waypoint route using the same obstacle planner as {@link #driveThrough(List)}. */
    public double estimateDriveThroughTimeSeconds(List<Waypoint> waypoints) {
        if (!odometryFunctionsEnabled || !isOdometryReliable()
                || waypoints == null || waypoints.isEmpty() || odometry == null
                || xPositionController == null || yPositionController == null || headingController == null) {
            return Double.POSITIVE_INFINITY;
        }

        double startX = odometry.getXPositionCentimeters();
        double startY = odometry.getYPositionCentimeters();
        double startHeading = odometry.getHeadingDegrees();
        double routeDistance = 0.0;
        double turnDegrees = 0.0;
        for (Waypoint waypoint : waypoints) {
            if (!isValidWaypoint(waypoint)) {
                return Double.POSITIVE_INFINITY;
            }
            List<Waypoint> segment = planRouteToWaypoint(startX, startY, startHeading, waypoint);
            if (segment == null) {
                return Double.POSITIVE_INFINITY;
            }
            routeDistance += getPathDistance(startX, startY, segment);
            turnDegrees += getPathTurnDegrees(startHeading, segment);
            startX = waypoint.x;
            startY = waypoint.y;
            startHeading = waypoint.heading;
        }

        return routeDistance / RobotConstants.AUTO_DRIVE_ESTIMATED_SPEED_CM_PER_SECOND
                + turnDegrees / RobotConstants.AUTO_DRIVE_ESTIMATED_TURN_RATE_DEGREES_PER_SECOND
                + RobotConstants.AUTO_DRIVE_ESTIMATED_STARTUP_SECONDS;
    }

    /** Returns the current route ETA, using observed average speed once the robot is moving. */
    public double getEstimatedAutoDriveTimeRemainingSeconds() {
        if (!autoDriveActive || odometry == null || currentWaypointIndex >= currentPath.size()) {
            return 0.0;
        }

        double currentX = odometry.getXPositionCentimeters();
        double currentY = odometry.getYPositionCentimeters();
        double remainingDistance = getPathDistance(
                currentX,
                currentY,
                currentPath.subList(currentWaypointIndex, currentPath.size())
        );
        double elapsedSeconds = Math.max(
                0.001,
                (System.currentTimeMillis() - autoDriveStartTime) / 1000.0
        );
        double estimatedSpeed = RobotConstants.AUTO_DRIVE_ESTIMATED_SPEED_CM_PER_SECOND;
        if (autoDriveDistanceTravelledCm >= RobotConstants.AUTO_DRIVE_WAYPOINT_PASS_TOLERANCE_CM) {
            estimatedSpeed = autoDriveDistanceTravelledCm / elapsedSeconds;
        }
        double remainingTurn = getPathTurnDegrees(getHeadingDegrees(), currentPath.subList(
                currentWaypointIndex,
                currentPath.size()
        ));
        return remainingDistance / Math.max(1.0, estimatedSpeed)
                + remainingTurn / RobotConstants.AUTO_DRIVE_ESTIMATED_TURN_RATE_DEGREES_PER_SECOND;
    }

    private double getPathDistance(double startX, double startY, List<Waypoint> path) {
        double distance = 0.0;
        double previousX = startX;
        double previousY = startY;
        for (Waypoint waypoint : path) {
            distance += Math.hypot(waypoint.x - previousX, waypoint.y - previousY);
            previousX = waypoint.x;
            previousY = waypoint.y;
        }
        return distance;
    }

    private double getPathTurnDegrees(double startHeading, List<Waypoint> path) {
        double totalTurn = 0.0;
        double previousHeading = startHeading;
        for (Waypoint waypoint : path) {
            totalTurn += Math.abs(normalizeAngle(waypoint.heading - previousHeading));
            previousHeading = waypoint.heading;
        }
        return totalTurn;
    }

    private boolean startAutoDrive(List<Waypoint> path) {
        virtualWallOverrideActive = false;
        currentPath = new ArrayList<>(path);
        currentWaypointIndex = 0;
        waypointStartTime = System.currentTimeMillis();
        lastOdometryX = odometry.getXPositionCentimeters();
        lastOdometryY = odometry.getYPositionCentimeters();
        lastOdometryHeading = odometry.getHeadingDegrees();
        lastOdometryChangeTime = System.currentTimeMillis();
        autoDriveStartX = lastOdometryX;
        autoDriveStartY = lastOdometryY;
        lastAutoDriveSampleX = lastOdometryX;
        lastAutoDriveSampleY = lastOdometryY;
        autoDriveDistanceTravelledCm = 0.0;
        autoDriveStartTime = System.currentTimeMillis();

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
                RobotConstants.FIELD_LENGTH_CM / RobotConstants.AUTO_ROUTE_GRID_SPACING_CM
        ) + 1;
        int gridHeight = (int) Math.floor(
                RobotConstants.FIELD_WIDTH_CM / RobotConstants.AUTO_ROUTE_GRID_SPACING_CM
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
        double maximumConnectionDistance = RobotConstants.AUTO_ROUTE_GRID_SPACING_CM
                * RobotConstants.AUTO_ROUTE_MAX_GRID_CONNECTION_STEPS;

        for (int row = 0; row < gridHeight; row++) {
            for (int column = 0; column < gridWidth; column++) {
                int index = row * gridWidth + column;
                double x = gridOriginX + column * RobotConstants.AUTO_ROUTE_GRID_SPACING_CM;
                double y = gridOriginY + row * RobotConstants.AUTO_ROUTE_GRID_SPACING_CM;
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
        if (!autoDriveActive) {
            return false;
        }
        if (!odometryFunctionsEnabled || !isOdometryReliable()) {
            lastResult = AutoDriveResult.ODOMETRY_FAULT;
            lastErrorMessage = getNavBlockReason();
            stopAutoDrive();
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
        autoDriveDistanceTravelledCm += Math.hypot(
                currentX - lastAutoDriveSampleX,
                currentY - lastAutoDriveSampleY
        );
        lastAutoDriveSampleX = currentX;
        lastAutoDriveSampleY = currentY;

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
            lastResult = AutoDriveResult.OBSTACLE_DETECTED;
            lastErrorMessage = String.format("Obstacle detected on path to waypoint %d (%s)",
                    currentWaypointIndex, target.name);
            stopAutoDrive();
            return false;
        }

        while (currentWaypointIndex < currentPath.size() - 1) {
            target = currentPath.get(currentWaypointIndex);
            double distanceToTarget = Math.hypot(target.x - currentX, target.y - currentY);
            if (distanceToTarget > RobotConstants.AUTO_DRIVE_WAYPOINT_PASS_TOLERANCE_CM
                    && !hasPassedWaypoint(currentWaypointIndex, currentX, currentY)) {
                break;
            }
            currentWaypointIndex++;
            waypointStartTime = System.currentTimeMillis();
        }
        target = currentPath.get(currentWaypointIndex);
        double targetHeading = target.heading;
        double headingError = normalizeAngle(targetHeading - currentHeading);
        double distanceToTarget = Math.hypot(target.x - currentX, target.y - currentY);
        if (currentWaypointIndex == currentPath.size() - 1
                && distanceToTarget <= RobotConstants.AUTO_DRIVE_POS_TOLERANCE_CM
                && Math.abs(headingError) <= RobotConstants.AUTO_DRIVE_HEADING_TOLERANCE_DEGREES) {
            lastResult = AutoDriveResult.SUCCESS;
            lastErrorMessage = "Path completed";
            stopAutoDrive();
            return false;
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

    private boolean hasPassedWaypoint(int waypointIndex, double currentX, double currentY) {
        Waypoint waypoint = currentPath.get(waypointIndex);
        double previousX = waypointIndex == 0 ? autoDriveStartX : currentPath.get(waypointIndex - 1).x;
        double previousY = waypointIndex == 0 ? autoDriveStartY : currentPath.get(waypointIndex - 1).y;
        double segmentX = waypoint.x - previousX;
        double segmentY = waypoint.y - previousY;
        double segmentLength = Math.hypot(segmentX, segmentY);
        if (segmentLength == 0.0) {
            return true;
        }

        double passedDistance = ((currentX - waypoint.x) * segmentX
                + (currentY - waypoint.y) * segmentY) / segmentLength;
        double crossTrackDistance = Math.abs((currentX - previousX) * segmentY
                - (currentY - previousY) * segmentX) / segmentLength;
        return passedDistance >= 0.0
                && crossTrackDistance <= RobotConstants.AUTO_DRIVE_WAYPOINT_PASS_TOLERANCE_CM;
    }

    /** Checks whether a straight-line path intersects any modeled field obstacle. */
    private boolean checkPathObstacle(
            double startX,
            double startY,
            double startHeading,
            double endX,
            double endY,
            double endHeading
    ) {
        double robotRadius = RobotConstants.ROBOT_COLLISION_RADIUS_CM
                + RobotConstants.OBSTACLE_CLEARANCE_CM;
        double hiveCollisionRadius = robotRadius
                + RobotConstants.HIVE_SUPPORT_COLLISION_RADIUS_CM;
        for (double supportSign : new double[]{-1.0, 1.0}) {
            double supportX = supportSign * RobotConstants.HIVE_SUPPORT_CENTER_X_CM;
            if (lineCapsuleIntersection(
                    startX,
                    startY,
                    endX,
                    endY,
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
                    startX,
                    startY,
                    endX,
                    endY,
                    obstacleX,
                    obstacleY,
                    obstacleRadius
            )) {
                return true;
            }
        }

        if (!isInsideField(startX, startY, startHeading) || !isInsideField(endX, endY, endHeading)) {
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
    private boolean lineCircleIntersection(double startX, double startY, double endX, double endY,
                                           double centerX, double centerY, double radius) {
        double deltaX = endX - startX;
        double deltaY = endY - startY;
        double startOffsetX = startX - centerX;
        double startOffsetY = startY - centerY;
        double endOffsetX = endX - centerX;
        double endOffsetY = endY - centerY;

        if (startOffsetX * startOffsetX + startOffsetY * startOffsetY <= radius * radius
                || endOffsetX * endOffsetX + endOffsetY * endOffsetY <= radius * radius) {
            return true;
        }

        double quadraticCoefficient = deltaX * deltaX + deltaY * deltaY;
        if (quadraticCoefficient == 0.0) {
            return startOffsetX * startOffsetX + startOffsetY * startOffsetY <= radius * radius;
        }
        double linearCoefficient = 2.0 * (startOffsetX * deltaX + startOffsetY * deltaY);
        double constantCoefficient =
                (startOffsetX * startOffsetX + startOffsetY * startOffsetY) - radius * radius;

        double discriminant = linearCoefficient * linearCoefficient
                - 4.0 * quadraticCoefficient * constantCoefficient;
        if (discriminant < 0) return false;

        discriminant = Math.sqrt(discriminant);
        double entryFraction = (-linearCoefficient - discriminant) / (2.0 * quadraticCoefficient);
        double exitFraction = (-linearCoefficient + discriminant) / (2.0 * quadraticCoefficient);

        return (entryFraction >= 0 && entryFraction <= 1) || (exitFraction >= 0 && exitFraction <= 1);
    }

    private static boolean lineCapsuleIntersection(
            double pathStartX,
            double pathStartY,
            double pathEndX,
            double pathEndY,
            double capsuleStartX,
            double capsuleStartY,
            double capsuleEndX,
            double capsuleEndY,
            double radius
    ) {
        if (lineSegmentsIntersect(
                pathStartX, pathStartY, pathEndX, pathEndY,
                capsuleStartX, capsuleStartY, capsuleEndX, capsuleEndY
        )) {
            return true;
        }

        double minimumDistanceSquared = Math.min(
                Math.min(
                        pointSegmentDistanceSquared(
                                pathStartX, pathStartY, capsuleStartX, capsuleStartY, capsuleEndX, capsuleEndY
                        ),
                        pointSegmentDistanceSquared(
                                pathEndX, pathEndY, capsuleStartX, capsuleStartY, capsuleEndX, capsuleEndY
                        )
                ),
                Math.min(
                        pointSegmentDistanceSquared(
                                capsuleStartX, capsuleStartY, pathStartX, pathStartY, pathEndX, pathEndY
                        ),
                        pointSegmentDistanceSquared(
                                capsuleEndX, capsuleEndY, pathStartX, pathStartY, pathEndX, pathEndY
                        )
                )
        );
        return minimumDistanceSquared <= radius * radius;
    }

    private static boolean lineSegmentsIntersect(
            double firstStartX, double firstStartY, double firstEndX, double firstEndY,
            double secondStartX, double secondStartY, double secondEndX, double secondEndY
    ) {
        double denominator = (firstEndX - firstStartX) * (secondEndY - secondStartY)
                - (firstEndY - firstStartY) * (secondEndX - secondStartX);
        double firstIntersectionNumerator = (secondStartX - firstStartX) * (secondEndY - secondStartY)
                - (secondStartY - firstStartY) * (secondEndX - secondStartX);
        double secondIntersectionNumerator = (secondStartX - firstStartX) * (firstEndY - firstStartY)
                - (secondStartY - firstStartY) * (firstEndX - firstStartX);

        if (Math.abs(denominator) < 1e-9) {
            return pointSegmentDistanceSquared(
                    firstStartX, firstStartY, secondStartX, secondStartY, secondEndX, secondEndY
            ) < 1e-12
                    || pointSegmentDistanceSquared(
                    firstEndX, firstEndY, secondStartX, secondStartY, secondEndX, secondEndY
            ) < 1e-12
                    || pointSegmentDistanceSquared(
                    secondStartX, secondStartY, firstStartX, firstStartY, firstEndX, firstEndY
            ) < 1e-12
                    || pointSegmentDistanceSquared(
                    secondEndX, secondEndY, firstStartX, firstStartY, firstEndX, firstEndY
            ) < 1e-12;
        }

        double firstSegmentFraction = firstIntersectionNumerator / denominator;
        double secondSegmentFraction = secondIntersectionNumerator / denominator;
        return firstSegmentFraction >= 0.0 && firstSegmentFraction <= 1.0
                && secondSegmentFraction >= 0.0 && secondSegmentFraction <= 1.0;
    }

    private static double pointSegmentDistanceSquared(
            double pointX,
            double pointY,
            double segmentStartX,
            double segmentStartY,
            double segmentEndX,
            double segmentEndY
    ) {
        double segmentX = segmentEndX - segmentStartX;
        double segmentY = segmentEndY - segmentStartY;
        double segmentLengthSquared = segmentX * segmentX + segmentY * segmentY;
        if (segmentLengthSquared == 0.0) {
            double dx = pointX - segmentStartX;
            double dy = pointY - segmentStartY;
            return dx * dx + dy * dy;
        }

        double fraction = ((pointX - segmentStartX) * segmentX
                + (pointY - segmentStartY) * segmentY) / segmentLengthSquared;
        fraction = Math.max(0.0, Math.min(1.0, fraction));
        double closestX = segmentStartX + fraction * segmentX;
        double closestY = segmentStartY + fraction * segmentY;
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

    // ---- Two-Axis Corner Check ----

    /** Starts a bounded low-power push into the alliance corner walls (bypasses virtual walls and traction control). */
    public boolean startCornerCheck(Waypoint targetPose) {
        if (!isValidWaypoint(targetPose) || odometry == null || !odometryFunctionsEnabled
                || !odometry.areSensorsReliable() || isEStopped()) {
            return false;
        }
        stopAutoDrive();
        setPositionHoldEnabled(false);
        cornerCheckTargetPose = targetPose;
        cornerCheckStartHeading = getHeadingDegrees();
        cornerCheckXOk = false;
        cornerCheckYOk = false;
        cornerCheckLastClean = false;
        cornerCheckMessage = "Checking corner";
        cornerCheckActive = true;
        beginCornerCheckAxis(CornerCheckPhase.PUSH_X_WALL);
        return true;
    }

    /** Advances the corner check by one loop iteration. Returns true while active. */
    public boolean updateCornerCheck() {
        if (!cornerCheckActive) {
            return false;
        }
        if (isEStopped()) {
            cancelCornerCheck("E-STOP");
            return false;
        }
        if (!odometryFunctionsEnabled || odometry == null || !odometry.areSensorsReliable()) {
            cancelCornerCheck("ODO_FAULT");
            return false;
        }

        long nowMs = System.currentTimeMillis();
        long elapsedMs = nowMs - cornerCheckPhaseStartMs;

        if (cornerCheckPhase == CornerCheckPhase.PAUSE) {
            setRawCornerCheckPowers(0.0, 0.0);
            if (elapsedMs >= RobotConstants.CORNER_CHECK_PAUSE_BETWEEN_AXES_MS) {
                beginCornerCheckAxis(CornerCheckPhase.PUSH_Y_WALL);
            }
            return true;
        }

        double power = RobotConstants.CORNER_CHECK_POWER;
        if (cornerCheckPhase == CornerCheckPhase.PUSH_X_WALL) {
            setRawCornerCheckPowers(-power, 0.0);
        } else {
            setRawCornerCheckPowers(0.0, -power);
        }

        int fwdTicks = odometry.getForwardTicks();
        int strafeTicks = odometry.getStrafeTicks();
        double totalFwdCm = Math.abs((fwdTicks - cornerCheckAxisStartForwardTicks) * RobotConstants.ODOMETRY_FORWARD_CM_PER_TICK);
        double totalStrafeCm = Math.abs((strafeTicks - cornerCheckAxisStartStrafeTicks) * RobotConstants.ODOMETRY_STRAFE_CM_PER_TICK);
        double totalTravelCm = Math.hypot(totalFwdCm, totalStrafeCm);

        double stepFwdCm = Math.abs((fwdTicks - cornerCheckLastSampleForwardTicks) * RobotConstants.ODOMETRY_FORWARD_CM_PER_TICK);
        double stepStrafeCm = Math.abs((strafeTicks - cornerCheckLastSampleStrafeTicks) * RobotConstants.ODOMETRY_STRAFE_CM_PER_TICK);
        double stepCm = Math.hypot(stepFwdCm, stepStrafeCm);

        double headingDriftDeg = Math.abs(normalizeAngle(getHeadingDegrees() - cornerCheckAxisStartHeading));
        double maxCurrent = maxAbsFinite(getDriveMotorCurrentsAmps());
        double maxWheelSpeed = maxAbsFinite(getDriveMotorSpeedsTicksPerSec());
        cornerCheckAxisMaxWheelSpeed = Math.max(cornerCheckAxisMaxWheelSpeed, maxWheelSpeed);

        boolean currentStop = elapsedMs >= RobotConstants.CORNER_CHECK_SETTLE_IGNORE_MS
                && maxCurrent >= RobotConstants.CORNER_CHECK_CURRENT_STOP_AMPS;
        boolean stallStop = false;
        if (elapsedMs >= RobotConstants.CORNER_CHECK_SETTLE_IGNORE_MS) {
            if (stepCm <= RobotConstants.CORNER_CHECK_STALL_DELTA_CM) {
                if (cornerCheckLowMoveSinceMs == 0L) {
                    cornerCheckLowMoveSinceMs = nowMs;
                }
                stallStop = (nowMs - cornerCheckLowMoveSinceMs) >= RobotConstants.CORNER_CHECK_STALL_CONFIRM_MS;
            } else {
                cornerCheckLastSampleForwardTicks = fwdTicks;
                cornerCheckLastSampleStrafeTicks = strafeTicks;
                cornerCheckLowMoveSinceMs = 0L;
            }
        }
        boolean timeoutStop = elapsedMs >= RobotConstants.CORNER_CHECK_AXIS_TIMEOUT_MS;
        boolean driftAbort = headingDriftDeg > RobotConstants.CORNER_CHECK_MAX_HEADING_DRIFT_DEGREES;
        boolean travelAbort = totalTravelCm > RobotConstants.CORNER_CHECK_MAX_DELTA_CM;

        if (!currentStop && !stallStop && !timeoutStop && !driftAbort && !travelAbort) {
            return true;
        }

        String axis = cornerCheckPhase == CornerCheckPhase.PUSH_X_WALL ? "X" : "Y";
        boolean wheelsSpinningFree = RobotConstants.MECANUM_MOTORS_HAVE_ENCODERS
                && cornerCheckAxisMaxWheelSpeed >= RobotConstants.CORNER_CHECK_STALL_WHEEL_SPEED_TICKS_PER_SEC
                && totalTravelCm <= RobotConstants.CORNER_CHECK_STALL_DELTA_CM;
        boolean axisOk = !driftAbort && !travelAbort && !wheelsSpinningFree && (currentStop || stallStop);
        String axisReason = "";
        if (travelAbort) {
            axisReason = String.format("%s moved %.1fcm", axis, totalTravelCm);
        } else if (driftAbort) {
            axisReason = String.format("%s yaw %.1f\u00B0", axis, headingDriftDeg);
        } else if (wheelsSpinningFree) {
            axisReason = axis + " slip/blocks";
        } else if (!currentStop && !stallStop) {
            axisReason = axis + " timeout";
        }

        stopCornerCheckMotorsImmediate();

        if (cornerCheckPhase == CornerCheckPhase.PUSH_X_WALL) {
            cornerCheckXOk = axisOk;
            if (!axisOk) {
                finishCornerCheck(false, axisReason);
                return false;
            }
            cornerCheckPhase = CornerCheckPhase.PAUSE;
            cornerCheckPhaseStartMs = nowMs;
            return true;
        }

        cornerCheckYOk = axisOk;
        double startHeadingError = Math.abs(normalizeAngle(cornerCheckStartHeading - cornerCheckTargetPose.heading));
        boolean headingAligned = startHeadingError <= RobotConstants.CORNER_CHECK_MAX_START_HEADING_ERROR_DEGREES;
        boolean clean = cornerCheckXOk && cornerCheckYOk && headingAligned;
        String finalReason = !axisOk ? axisReason
                : (!headingAligned ? String.format("hdg off %.0f\u00B0", startHeadingError) : "OK");
        finishCornerCheck(clean, finalReason);
        return false;
    }

    public void cancelCornerCheck(String reason) {
        if (!cornerCheckActive) {
            return;
        }
        stopCornerCheckMotorsImmediate();
        cornerCheckActive = false;
        cornerCheckPhase = CornerCheckPhase.CANCELLED;
        cornerCheckLastClean = false;
        cornerCheckMessage = reason == null ? "Cancelled" : reason;
    }

    public boolean isCornerCheckActive() {
        return cornerCheckActive;
    }

    public CornerCheckPhase getCornerCheckPhase() {
        return cornerCheckPhase;
    }

    public boolean wasCornerCheckClean() {
        return cornerCheckLastClean;
    }

    public String getCornerCheckMessage() {
        return cornerCheckMessage;
    }

    private void beginCornerCheckAxis(CornerCheckPhase phase) {
        cornerCheckPhase = phase;
        cornerCheckPhaseStartMs = System.currentTimeMillis();
        cornerCheckAxisStartForwardTicks = odometry.getForwardTicks();
        cornerCheckAxisStartStrafeTicks = odometry.getStrafeTicks();
        cornerCheckLastSampleForwardTicks = cornerCheckAxisStartForwardTicks;
        cornerCheckLastSampleStrafeTicks = cornerCheckAxisStartStrafeTicks;
        cornerCheckAxisStartHeading = getHeadingDegrees();
        cornerCheckLowMoveSinceMs = 0L;
        cornerCheckAxisMaxWheelSpeed = 0.0;
    }

    private void finishCornerCheck(boolean clean, String reason) {
        stopCornerCheckMotorsImmediate();
        cornerCheckActive = false;
        cornerCheckPhase = CornerCheckPhase.DONE;
        cornerCheckLastClean = clean;
        cornerCheckMessage = reason;
        if (cornerCheckTargetPose != null) {
            setOdometryPose(
                    cornerCheckTargetPose.x,
                    cornerCheckTargetPose.y,
                    cornerCheckTargetPose.heading,
                    clean
            );
        }
    }

    private void setRawCornerCheckPowers(double forward, double strafe) {
        double frontLeftPower = forward + strafe;
        double frontRightPower = forward - strafe;
        double backLeftPower = forward - strafe;
        double backRightPower = forward + strafe;
        double maxMag = Math.max(1.0, Math.max(
                Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower)),
                Math.max(Math.abs(backLeftPower), Math.abs(backRightPower))
        ));
        targetFrontLeftPower = clip(frontLeftPower / maxMag);
        targetFrontRightPower = clip(frontRightPower / maxMag);
        targetBackLeftPower = clip(backLeftPower / maxMag);
        targetBackRightPower = clip(backRightPower / maxMag);
    }

    private void stopCornerCheckMotorsImmediate() {
        stop();
        currentFrontLeftPower = 0.0;
        currentFrontRightPower = 0.0;
        currentBackLeftPower = 0.0;
        currentBackRightPower = 0.0;
        frontLeftMotor.setPower(0.0);
        frontRightMotor.setPower(0.0);
        backLeftMotor.setPower(0.0);
        backRightMotor.setPower(0.0);
    }

    private static double maxAbsFinite(double[] values) {
        double max = 0.0;
        for (double value : values) {
            if (Double.isFinite(value)) {
                max = Math.max(max, Math.abs(value));
            }
        }
        return max;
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
