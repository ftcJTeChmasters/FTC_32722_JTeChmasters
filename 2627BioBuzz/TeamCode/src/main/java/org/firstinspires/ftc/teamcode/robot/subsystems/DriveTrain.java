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
import java.util.List;

/**
 * DriveTrain subsystem supporting both:
 * <ul>
 *   <li>Legacy 2-motor tank drive or 4-motor mecanum drive, selected by {@link RobotConstants#MECANUM_DRIVE_INSTALLED}</li>
 *   <li>Optional 2-pod IMU odometry, selected independently by {@link RobotConstants#ODOMETRY_INSTALLED}</li>
 * </ul>
 * <p>
 * Provides smooth acceleration/deceleration ramping, BRAKE zero-power behavior,
 * and centralized motor error monitoring via {@link MotorFaultDetector} and
 * {@link MotorErrorTracker}.
 */
public class DriveTrain {
    private double accelerationRate = RobotConstants.DRIVETRAIN_ACCELERATION_RATE;
    private double decelerationRate = RobotConstants.DRIVETRAIN_DECELERATION_RATE;

    private static final double MAX_DELTA_TIME = RobotConstants.DRIVETRAIN_MAX_DELTA_TIME_SECONDS;

    private final boolean mecanumInstalled = RobotConstants.MECANUM_DRIVE_INSTALLED;

    // Legacy 2-motor tank hardware
    private final DcMotor leftDriveMotor;
    private final DcMotor rightDriveMotor;
    private final MotorFaultDetector leftFaultDetector;
    private final MotorFaultDetector rightFaultDetector;

    // New 4-motor mecanum + odometry hardware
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

    // Legacy tank powers
    private double targetLeftPower = 0.0;
    private double targetRightPower = 0.0;
    private double currentLeftPower = 0.0;
    private double currentRightPower = 0.0;
    private double lastLeftSpeed = 0.0;
    private double lastRightSpeed = 0.0;

    // Mecanum powers
    private double targetFrontLeftPower = 0.0;
    private double targetFrontRightPower = 0.0;
    private double targetBackLeftPower = 0.0;
    private double targetBackRightPower = 0.0;
    private double currentFrontLeftPower = 0.0;
    private double currentFrontRightPower = 0.0;
    private double currentBackLeftPower = 0.0;
    private double currentBackRightPower = 0.0;

    public DriveTrain(HardwareMap hardwareMap) {
        if (mecanumInstalled) {
            leftDriveMotor = null;
            rightDriveMotor = null;
            leftFaultDetector = null;
            rightFaultDetector = null;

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
        } else {
            frontLeftMotor = null;
            frontRightMotor = null;
            backLeftMotor = null;
            backRightMotor = null;
            frontLeftFaultDetector = null;
            frontRightFaultDetector = null;
            backLeftFaultDetector = null;
            backRightFaultDetector = null;
            odometry = RobotConstants.ODOMETRY_INSTALLED
                    ? new TwoWheelOdometry(hardwareMap)
                    : null;

            leftDriveMotor = hardwareMap.get(DcMotor.class, HardwareNames.LEFT_DRIVE_MOTOR);
            rightDriveMotor = hardwareMap.get(DcMotor.class, HardwareNames.RIGHT_DRIVE_MOTOR);
            leftDriveMotor.setDirection(DcMotorSimple.Direction.REVERSE);
            rightDriveMotor.setDirection(DcMotorSimple.Direction.FORWARD);
            leftDriveMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            rightDriveMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            MotorUtils.clearMotorState(leftDriveMotor);
            MotorUtils.clearMotorState(rightDriveMotor);

            leftFaultDetector = createDriveFaultDetector(leftDriveMotor, "leftDrive");
            rightFaultDetector = createDriveFaultDetector(rightDriveMotor, "rightDrive");
            leftFaultDetector.setEncoderCheckEnabled(true);
            rightFaultDetector.setEncoderCheckEnabled(true);
        }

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
        detector.setEncoderCheckEnabled(!mecanumInstalled || RobotConstants.MECANUM_MOTORS_HAVE_ENCODERS);
        MotorErrorTracker.getInstance().register(detector);
        return detector;
    }

    /** Returns true if the new 4-motor mecanum + odometry drivetrain is enabled. */
    public boolean isMecanumInstalled() {
        return mecanumInstalled;
    }

    /** Tune ramp speeds (power change per second). */
    public void setRampRates(double accelerationPerSec, double decelerationPerSec) {
        this.accelerationRate = Math.max(RobotConstants.DRIVETRAIN_MIN_RAMP_RATE, accelerationPerSec);
        this.decelerationRate = Math.max(RobotConstants.DRIVETRAIN_MIN_RAMP_RATE, decelerationPerSec);
    }

    // ---- Targets (eased) ----

    public void setSpeedMultiplier(double multiplier) {
        speedMultiplier = Math.max(0.0, multiplier);
    }

    public double getSpeedMultiplier() {
        return speedMultiplier;
    }

    public void setLeftPower(double power) {
        double scaled = clip(power * speedMultiplier);
        if (mecanumInstalled) {
            targetFrontLeftPower = scaled;
            targetBackLeftPower = scaled;
        } else {
            targetLeftPower = scaled;
        }
    }

    public void setRightPower(double power) {
        double scaled = clip(power * speedMultiplier);
        if (mecanumInstalled) {
            targetFrontRightPower = scaled;
            targetBackRightPower = scaled;
        } else {
            targetRightPower = scaled;
        }
    }

    /**
     * Sets tank-style left and right target powers (works in both legacy tank
     * and mecanum modes so autonomous routines like AutoLeave stay compatible).
     */
    public void setPowers(double leftPower, double rightPower) {
        double scaledLeft = clip(leftPower * speedMultiplier);
        double scaledRight = clip(rightPower * speedMultiplier);
        if (mecanumInstalled) {
            targetFrontLeftPower = scaledLeft;
            targetBackLeftPower = scaledLeft;
            targetFrontRightPower = scaledRight;
            targetBackRightPower = scaledRight;
        } else {
            targetLeftPower = scaledLeft;
            targetRightPower = scaledRight;
        }
    }

    /**
     * Sets robot-centric mecanum target powers.
     * <p>
     * When running in legacy 2-motor mode, falls back to arcade drive
     * ({@code forward + turn} / {@code forward - turn}).
     *
     * @param forward forward velocity (-1.0 to 1.0, positive = forward)
     * @param strafe  strafe velocity (-1.0 to 1.0, positive = right)
     * @param turn    rotation velocity (-1.0 to 1.0, positive = clockwise/right)
     */
    public void setMecanumPowers(double forward, double strafe, double turn) {
        if (!mecanumInstalled) {
            double left = forward + turn;
            double right = forward - turn;
            double maximumMagnitude = Math.max(1.0, Math.max(Math.abs(left), Math.abs(right)));
            setPowers(left / maximumMagnitude, right / maximumMagnitude);
            return;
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

    /** Eased stop: ramps down to 0 using decelRate, then brakes. */
    public void stop() {
        targetLeftPower = 0.0;
        targetRightPower = 0.0;
        targetFrontLeftPower = 0.0;
        targetFrontRightPower = 0.0;
        targetBackLeftPower = 0.0;
        targetBackRightPower = 0.0;
    }

    /** Immediate stop, bypasses easing. Use for emergencies / end of OpMode. */
    public void stopImmediately() {
        stop();
        currentLeftPower = 0.0;
        currentRightPower = 0.0;
        currentFrontLeftPower = 0.0;
        currentFrontRightPower = 0.0;
        currentBackLeftPower = 0.0;
        currentBackRightPower = 0.0;
        if (mecanumInstalled) {
            frontLeftMotor.setPower(0.0);
            frontRightMotor.setPower(0.0);
            backLeftMotor.setPower(0.0);
            backRightMotor.setPower(0.0);
        } else {
            leftDriveMotor.setPower(0.0);
            rightDriveMotor.setPower(0.0);
        }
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

    public double getLeftPower() {
        return mecanumInstalled ? 0.5 * (currentFrontLeftPower + currentBackLeftPower) : currentLeftPower;
    }

    public double getRightPower() {
        return mecanumInstalled ? 0.5 * (currentFrontRightPower + currentBackRightPower) : currentRightPower;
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

    public double getLeftSpeed() {
        if (mecanumInstalled) {
            return 0.5 * (MotorUtils.getMotorVelocityTicksPerSec(frontLeftMotor)
                    + MotorUtils.getMotorVelocityTicksPerSec(backLeftMotor));
        }
        return MotorUtils.getMotorVelocityTicksPerSec(leftDriveMotor);
    }

    public double getRightSpeed() {
        if (mecanumInstalled) {
            return 0.5 * (MotorUtils.getMotorVelocityTicksPerSec(frontRightMotor)
                    + MotorUtils.getMotorVelocityTicksPerSec(backRightMotor));
        }
        return MotorUtils.getMotorVelocityTicksPerSec(rightDriveMotor);
    }

    public void getSpeeds(double[] speeds) {
        speeds[0] = getLeftSpeed();
        speeds[1] = getRightSpeed();
    }

    public double getLastLeftSpeed() {
        return lastLeftSpeed;
    }

    public double getLastRightSpeed() {
        return lastRightSpeed;
    }

    public boolean isLeftStallDetected() {
        if (mecanumInstalled) {
            return frontLeftFaultDetector.isStallDetected() || backLeftFaultDetector.isStallDetected();
        }
        return leftFaultDetector.isStallDetected();
    }

    public boolean isRightStallDetected() {
        if (mecanumInstalled) {
            return frontRightFaultDetector.isStallDetected() || backRightFaultDetector.isStallDetected();
        }
        return rightFaultDetector.isStallDetected();
    }

    public boolean isLeftEncoderFault() {
        if (mecanumInstalled) {
            return frontLeftFaultDetector.isEncoderFault() || backLeftFaultDetector.isEncoderFault();
        }
        return leftFaultDetector.isEncoderFault();
    }

    public boolean isRightEncoderFault() {
        if (mecanumInstalled) {
            return frontRightFaultDetector.isEncoderFault() || backRightFaultDetector.isEncoderFault();
        }
        return rightFaultDetector.isEncoderFault();
    }

    public static final String SUBSYSTEM_KEY = "driveTrain";

    /** Returns true if the drivetrain is currently locked by global or auto E-Stop. */
    public boolean isEStopped() {
        return EmergencyStop.getInstance().isSubsystemStopped(SUBSYSTEM_KEY);
    }

    /** Clears an active Auto E-Stop on the drivetrain and resets drive fault detectors. */
    public void clearAutoEStop() {
        EmergencyStop.getInstance().clearSubsystem(SUBSYSTEM_KEY);
        if (mecanumInstalled) {
            frontLeftFaultDetector.reset();
            frontRightFaultDetector.reset();
            backLeftFaultDetector.reset();
            backRightFaultDetector.reset();
        } else {
            leftFaultDetector.reset();
            rightFaultDetector.reset();
        }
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

        if (mecanumInstalled) {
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

            lastLeftSpeed = 0.5 * (flSpeed + blSpeed);
            lastRightSpeed = 0.5 * (frSpeed + brSpeed);

            checkDriveAutoEStop(emergencyStop, frontLeftFaultDetector, frontRightFaultDetector,
                    backLeftFaultDetector, backRightFaultDetector);

        } else {
            currentLeftPower = ramp(currentLeftPower, targetLeftPower, dt);
            currentRightPower = ramp(currentRightPower, targetRightPower, dt);

            leftDriveMotor.setPower(currentLeftPower);
            rightDriveMotor.setPower(currentRightPower);

            lastLeftSpeed = MotorUtils.getMotorVelocityTicksPerSec(leftDriveMotor);
            lastRightSpeed = MotorUtils.getMotorVelocityTicksPerSec(rightDriveMotor);

            leftFaultDetector.update(currentLeftPower, leftDriveMotor.getCurrentPosition(), lastLeftSpeed);
            rightFaultDetector.update(currentRightPower, rightDriveMotor.getCurrentPosition(), lastRightSpeed);

            checkDriveAutoEStop(emergencyStop, leftFaultDetector, rightFaultDetector);
        }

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
        String driveMode = mecanumInstalled ? "mecanum" : "tank";
        server.setSubsystemTelemetry(
                "driveTrain",
                "mode",
                odometry != null ? driveMode + "+odo" : driveMode
        );
        server.setSubsystemTelemetry("driveTrain", "speedMultiplier", speedMultiplier);

        if (mecanumInstalled) {
            server.setSubsystemTelemetry("driveTrain", "frontLeftPower", currentFrontLeftPower);
            server.setSubsystemTelemetry("driveTrain", "frontRightPower", currentFrontRightPower);
            server.setSubsystemTelemetry("driveTrain", "backLeftPower", currentBackLeftPower);
            server.setSubsystemTelemetry("driveTrain", "backRightPower", currentBackRightPower);
        } else {
            server.setSubsystemTelemetry("driveTrain", "leftPower", currentLeftPower);
            server.setSubsystemTelemetry("driveTrain", "rightPower", currentRightPower);
            server.setSubsystemTelemetry("driveTrain", "leftSpeed", lastLeftSpeed);
            server.setSubsystemTelemetry("driveTrain", "rightSpeed", lastRightSpeed);
        }

        server.setSubsystemTelemetry("driveTrain", "leftStall", isLeftStallDetected());
        server.setSubsystemTelemetry("driveTrain", "rightStall", isRightStallDetected());
        server.setSubsystemTelemetry("driveTrain", "leftEncoderFault", isLeftEncoderFault());
        server.setSubsystemTelemetry("driveTrain", "rightEncoderFault", isRightEncoderFault());
        server.setSubsystemTelemetry("driveTrain", "emergencyStopped", isEStopped());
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
            this(x, y, heading, String.format("WP(%.0f,%.0f,%.0f°)", x, y, heading));
        }

        public Waypoint(double x, double y, double heading, String name) {
            this.x = x;
            this.y = y;
            this.heading = heading;
            this.name = name;
        }

        public static Waypoint fromArray(double[] poseCoordinates, String name) {
            if (poseCoordinates == null
                    || poseCoordinates.length < RobotConstants.FIELD_POSE_COORDINATE_COUNT) {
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
    private long lastOdometryChangeTime = 0;
    private boolean autoDriveActive = false;
    private AutoDriveResult lastResult = AutoDriveResult.SUCCESS;
    private String lastErrorMessage = "";

    /**
     * Initializes the auto-drive controllers. Call once after robot initialization.
     */
    public void initAutoDrive() {
        if (!mecanumInstalled || odometry == null) return;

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
        if (!mecanumInstalled || odometry == null || xPositionController == null) {
            lastResult = AutoDriveResult.WAYPOINT_UNREACHABLE;
            lastErrorMessage = "Mecanum+Odometry not installed or not initialized";
            return false;
        }
        if (isEStopped()) {
            lastResult = AutoDriveResult.E_STOP_TRIGGERED;
            lastErrorMessage = "Drivetrain E-Stopped";
            return false;
        }

        currentPath.clear();
        currentPath.add(waypoint);
        currentWaypointIndex = 0;
        waypointStartTime = System.currentTimeMillis();
        lastOdometryX = odometry.getXPositionCentimeters();
        lastOdometryY = odometry.getYPositionCentimeters();
        lastOdometryChangeTime = System.currentTimeMillis();

        xPositionController.reset();
        yPositionController.reset();
        headingController.reset();
        autoDriveActive = true;
        lastResult = AutoDriveResult.SUCCESS;
        lastErrorMessage = "";

        return true;
    }

    /**
     * Starts driving through a sequence of waypoints.
     *
     * @param waypoints list of waypoints to follow in order
     * @return true if auto-drive started, false if not available
     */
    public boolean driveThrough(List<Waypoint> waypoints) {
        if (!mecanumInstalled || odometry == null || xPositionController == null) {
            lastResult = AutoDriveResult.WAYPOINT_UNREACHABLE;
            lastErrorMessage = "Mecanum+Odometry not installed or not initialized";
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

        currentPath = new ArrayList<>(waypoints);
        currentWaypointIndex = 0;
        waypointStartTime = System.currentTimeMillis();
        lastOdometryX = odometry.getXPositionCentimeters();
        lastOdometryY = odometry.getYPositionCentimeters();
        lastOdometryChangeTime = System.currentTimeMillis();

        xPositionController.reset();
        yPositionController.reset();
        headingController.reset();
        autoDriveActive = true;
        lastResult = AutoDriveResult.SUCCESS;
        lastErrorMessage = "";

        return true;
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
        if (!autoDriveActive || !mecanumInstalled || odometry == null) {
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
        double motorPower = Math.max(
                Math.abs(currentFrontLeftPower),
                Math.max(Math.abs(currentFrontRightPower),
                Math.max(Math.abs(currentBackLeftPower), Math.abs(currentBackRightPower)))
        );

        if (motorPower > RobotConstants.AUTO_DRIVE_ODOMETRY_FAULT_POWER_THRESHOLD
                && distanceMoved < RobotConstants.AUTO_DRIVE_ODOMETRY_FAULT_MINIMUM_MOVEMENT_CM) {
            if (System.currentTimeMillis() - lastOdometryChangeTime > RobotConstants.AUTO_DRIVE_ODOMETRY_FAULT_TIMEOUT_MS) {
                lastResult = AutoDriveResult.ODOMETRY_FAULT;
                lastErrorMessage = String.format("Odometry fault: motors powered (%.2f) but no position change for %dms",
                        motorPower, RobotConstants.AUTO_DRIVE_ODOMETRY_FAULT_TIMEOUT_MS);
                stopAutoDrive();
                return false;
            }
        } else if (distanceMoved >= RobotConstants.AUTO_DRIVE_ODOMETRY_FAULT_MINIMUM_MOVEMENT_CM) {
            lastOdometryX = currentX;
            lastOdometryY = currentY;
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
        if (checkPathObstacle(currentX, currentY, target.x, target.y)) {
            lastResult = AutoDriveResult.OBSTACLE_DETECTED;
            lastErrorMessage = String.format("Obstacle detected on path to waypoint %d (%s)",
                    currentWaypointIndex, target.name);
            stopAutoDrive();
            return false;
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
            errorX = target.x - currentX;
            errorY = target.y - currentY;
            headingError = normalizeAngle(target.heading - currentHeading);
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
        setMecanumPowers(robotForward, robotStrafe, turnOutput);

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
    private boolean checkPathObstacle(double x1, double y1, double x2, double y2) {
        // Path coordinates are at the robot center; inflate obstacles by the footprint radius.
        double robotCollisionRadius = RobotConstants.ROBOT_COLLISION_RADIUS_CM
                + RobotConstants.OBSTACLE_CLEARANCE_CM;

        // Check static obstacles (BIOBUZZ 2026-27 field elements) - using circular approximation
        double[][] obstacles = {
                RobotConstants.OBSTACLE_HIVE,
                RobotConstants.OBSTACLE_BLUE_GARDEN,
                RobotConstants.OBSTACLE_RED_GARDEN,
                RobotConstants.OBSTACLE_BLUE_FLOWER,
                RobotConstants.OBSTACLE_RED_FLOWER,
                RobotConstants.OBSTACLE_AUDIENCE_FLOWER,
                RobotConstants.OBSTACLE_FAR_WALL_FLOWER
        };

        for (double[] obstacleCoordinates : obstacles) {
            double obstacleX = obstacleCoordinates[0];
            double obstacleY = obstacleCoordinates[1];
            double obstacleRadius = obstacleCoordinates[2] + robotCollisionRadius;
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

        // Check field walls with buffer (field is centered at 0,0 with ±182.88cm bounds)
        // Use the circumscribed radius so wall clearance remains safe at any heading.
        double wallBuffer = RobotConstants.FIELD_WALL_BUFFER_CM + robotCollisionRadius;
        double halfLength = RobotConstants.FIELD_LENGTH_CM / 2.0;
        double halfWidth = RobotConstants.FIELD_WIDTH_CM / 2.0;
        if (x1 - wallBuffer < -halfLength || x1 + wallBuffer > halfLength
                || y1 - wallBuffer < -halfWidth || y1 + wallBuffer > halfWidth
                || x2 - wallBuffer < -halfLength || x2 + wallBuffer > halfLength
                || y2 - wallBuffer < -halfWidth || y2 + wallBuffer > halfWidth) {
            return true;
        }

        return false;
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

        double a = dx * dx + dy * dy;
        double b = 2 * (fx * dx + fy * dy);
        double c = (fx * fx + fy * fy) - radius * radius;

        double discriminant = b * b - 4 * a * c;
        if (discriminant < 0) return false;

        discriminant = Math.sqrt(discriminant);
        double t1 = (-b - discriminant) / (2 * a);
        double t2 = (-b + discriminant) / (2 * a);

        return (t1 >= 0 && t1 <= 1) || (t2 >= 0 && t2 <= 1);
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

    /**
     * Drives to the field center.
     */
    public boolean driveToFieldCenter() {
        return driveTo(Waypoint.fromArray(RobotConstants.FIELD_CENTER, "FieldCenter"));
    }

    /**
     * Drives to the blue alliance wall center.
     */
    public boolean driveToBlueWallCenter() {
        return driveTo(Waypoint.fromArray(RobotConstants.BLUE_WALL_CENTER, "BlueWallCenter"));
    }

    /**
     * Drives to the red alliance wall center.
     */
    public boolean driveToRedWallCenter() {
        return driveTo(Waypoint.fromArray(RobotConstants.RED_WALL_CENTER, "RedWallCenter"));
    }

    /**
     * Drives to the blue hive cell (scoring position).
     */
    public boolean driveToBlueHiveCell() {
        return driveTo(Waypoint.fromArray(RobotConstants.BLUE_HIVE_CELL, "BlueHiveCell"));
    }

    /**
     * Drives to the red hive cell (scoring position).
     */
    public boolean driveToRedHiveCell() {
        return driveTo(Waypoint.fromArray(RobotConstants.RED_HIVE_CELL, "RedHiveCell"));
    }

    /**
     * Drives to the blue flower (on blue alliance wall).
     */
    public boolean driveToBlueFlower() {
        return driveTo(Waypoint.fromArray(RobotConstants.BLUE_FLOWER, "BlueFlower"));
    }

    /**
     * Drives to the red flower (on red alliance wall).
     */
    public boolean driveToRedFlower() {
        return driveTo(Waypoint.fromArray(RobotConstants.RED_FLOWER, "RedFlower"));
    }

    /**
     * Drives to the audience wall flower (far wall, left side).
     */
    public boolean driveToAudienceFlower() {
        return driveTo(Waypoint.fromArray(RobotConstants.AUDIENCE_FLOWER, "AudienceFlower"));
    }

    /**
     * Drives to the far wall flower (far wall, right side).
     */
    public boolean driveToFarWallFlower() {
        return driveTo(Waypoint.fromArray(RobotConstants.FAR_WALL_FLOWER, "FarWallFlower"));
    }

    /**
     * Drives to the blue garden (far wall, right corner from blue perspective).
     */
    public boolean driveToBlueGarden() {
        return driveTo(Waypoint.fromArray(RobotConstants.BLUE_GARDEN, "BlueGarden"));
    }

    /**
     * Drives to the red garden (far wall, left corner from red perspective).
     */
    public boolean driveToRedGarden() {
        return driveTo(Waypoint.fromArray(RobotConstants.RED_GARDEN, "RedGarden"));
    }

    /**
     * Drives to the blue loading zone.
     */
    public boolean driveToBlueLoadingZone() {
        return driveTo(Waypoint.fromArray(RobotConstants.BLUE_LOADING_ZONE, "BlueLoadingZone"));
    }

    /**
     * Drives to the red loading zone.
     */
    public boolean driveToRedLoadingZone() {
        return driveTo(Waypoint.fromArray(RobotConstants.RED_LOADING_ZONE, "RedLoadingZone"));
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

    /**
     * Creates a path through multiple key points.
     * Example: driveThroughPath(Waypoint.fromArray(FIELD_CENTER), Waypoint.fromArray(BLUE_HIVE_CELL))
     */
    public boolean driveThroughPath(Waypoint... waypoints) {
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
