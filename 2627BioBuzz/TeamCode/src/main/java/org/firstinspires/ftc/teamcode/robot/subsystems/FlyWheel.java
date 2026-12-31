package org.firstinspires.ftc.teamcode.robot.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.config.HardwareNames;
import org.firstinspires.ftc.teamcode.config.RobotConstants;
import org.firstinspires.ftc.teamcode.robot.debug.TelemetryServer;
import org.firstinspires.ftc.teamcode.util.EmergencyStop;
import org.firstinspires.ftc.teamcode.util.MotorErrorTracker;
import org.firstinspires.ftc.teamcode.util.MotorFaultDetector;
import org.firstinspires.ftc.teamcode.util.MotorUtils;
import org.firstinspires.ftc.teamcode.util.PIDController;

/**
 * FlyWheel subsystem with PID velocity control and centralized motor fault detection.
 */
public class FlyWheel {

    private final DcMotor flyWheelMotor;
    private final VoltageSensor voltageSensor;
    private final MotorFaultDetector faultDetector;
    private final PIDController pid = new PIDController(
            RobotConstants.FLYWHEEL_P,
            RobotConstants.FLYWHEEL_I,
            RobotConstants.FLYWHEEL_D,
            RobotConstants.FLYWHEEL_F
    );

    private volatile double targetSpeed = RobotConstants.FLYWHEEL_DEFAULT_TARGET_SPEED;
    private volatile double configuredFeedforward = RobotConstants.FLYWHEEL_F;
    private boolean running = false;

    private boolean pidSaturated = false;
    private boolean speedErrorExceeded = false;
    private boolean voltageFault = false;
    private double lastCurrentSpeed = 0.0;
    private double lastPower = 0.0;

    // Stall auto-recovery: 0=normal, 1=reverse pulse, 2=coast
    private int stallRecoveryPhase = 0;
    private int stallRecoveryAttempts = 0;
    private long stallRecoveryPhaseStartMs = 0L;
    private long lastHealthyRunMs = 0L;
    private long pidSaturatedSinceMs = -1L;
    private long lastPidResetMs = 0L;

    public static final String SUBSYSTEM_KEY = "flyWheel";

    public FlyWheel(HardwareMap hardwareMap) {
        flyWheelMotor = hardwareMap.get(DcMotor.class, HardwareNames.FLY_WHEEL_MOTOR);
        voltageSensor = findVoltageSensor(hardwareMap);
        flyWheelMotor.setDirection(DcMotor.Direction.REVERSE);
        MotorUtils.clearMotorState(flyWheelMotor);

        faultDetector = new MotorFaultDetector(flyWheelMotor, "flyWheel", "flywheel");
        faultDetector.setPresetThresholds("flywheel");
        MotorErrorTracker.getInstance().register(faultDetector);

        TelemetryServer.getInstance().setTargetedPidListener((target, proportional, integral, derivative, feedforward, setpoint) -> {
            if (SUBSYSTEM_KEY.equals(target)) {
                pid.setPIDF(proportional, integral, derivative, feedforward);
                configuredFeedforward = feedforward;
                if (setpoint != null) {
                    targetSpeed = setpoint;
                }
            }
        });
    }

    /**
     * Starts the flywheel at the given target speed.
     *
     * @param targetSpeed target velocity in encoder ticks per second
     */
    public void start(double targetSpeed) {
        if (EmergencyStop.getInstance().isSubsystemStopped(SUBSYSTEM_KEY)) {
            return;
        }
        running = true;
        this.targetSpeed = targetSpeed;
        stallRecoveryPhase = 0;
        pidSaturatedSinceMs = -1L;
        lastHealthyRunMs = System.currentTimeMillis();
        pid.reset();
    }

    /** Starts the flywheel at the default target speed from RobotConstants. */
    public void start() {
        start(RobotConstants.FLYWHEEL_DEFAULT_TARGET_SPEED);
    }

    /** Updates the target speed without resetting the running PID controller. */
    public void setTargetSpeed(double targetSpeed) {
        this.targetSpeed = targetSpeed;
    }

    /** Stops the flywheel. */
    public void stop() {
        running = false;
        stallRecoveryPhase = 0;
        pidSaturatedSinceMs = -1L;
        lastPower = 0.0;
        flyWheelMotor.setPower(0.0);
    }

    /**
     * Toggles the flywheel on/off.
     * If an Auto E-Stop is active on the flywheel, the first press clears the
     * E-Stop latch (keeping the flywheel off) so the driver can safely restart.
     */
    public void toggle() {
        EmergencyStop emergencyStop = EmergencyStop.getInstance();
        if (emergencyStop.isGlobalEStopped()) {
            return;
        }
        if (emergencyStop.isSubsystemAutoEStopped(SUBSYSTEM_KEY)) {
            clearAutoEStop();
            return;
        }
        running = !running;
        if (running) {
            pid.reset();
        }
    }

    /** Clears an active Auto E-Stop on the flywheel and resets its fault detector. */
    public void clearAutoEStop() {
        EmergencyStop.getInstance().clearSubsystem(SUBSYSTEM_KEY);
        faultDetector.reset();
        running = false;
        stallRecoveryPhase = 0;
        stallRecoveryAttempts = 0;
        pidSaturatedSinceMs = -1L;
        pidSaturated = false;
        speedErrorExceeded = false;
        pid.reset();
    }

    /** Returns true if the flywheel is currently locked by global or auto E-Stop. */
    public boolean isEStopped() {
        return EmergencyStop.getInstance().isSubsystemStopped(SUBSYSTEM_KEY);
    }

    /**
     * Call this once per loop from the OpMode.
     */
    public void update() {
        double currentSpeed = MotorUtils.getMotorVelocityTicksPerSec(flyWheelMotor);
        lastCurrentSpeed = currentSpeed;
        double currentTarget = targetSpeed;

        EmergencyStop emergencyStop = EmergencyStop.getInstance();
        if (emergencyStop.isSubsystemStopped(SUBSYSTEM_KEY)) {
            running = false;
            lastPower = 0.0;
            flyWheelMotor.setPower(0.0);
            pidSaturated = false;
            speedErrorExceeded = false;
            pid.reset();
            faultDetector.update(0.0, flyWheelMotor.getCurrentPosition(), currentSpeed);
            faultDetector.updatePidStatus(false, false, currentTarget, currentSpeed, 0.0);
            faultDetector.updateOverspeedStatus(false, currentTarget, currentSpeed,
                    RobotConstants.FLYWHEEL_OVERSPEED_THRESHOLD_FRACTION,
                    RobotConstants.FLYWHEEL_OVERSPEED_TIMEOUT_MS);
            reportTelemetry(currentSpeed, currentTarget);
            return;
        }

        if (running) {
            long nowMs = System.currentTimeMillis();
            if (stallRecoveryPhase == 1) {
                lastPower = RobotConstants.FLYWHEEL_STALL_PULSE_POWER;
                flyWheelMotor.setPower(lastPower);
                faultDetector.update(lastPower, flyWheelMotor.getCurrentPosition(), currentSpeed);
                if (nowMs - stallRecoveryPhaseStartMs >= RobotConstants.FLYWHEEL_STALL_PULSE_MS) {
                    stallRecoveryPhase = 2;
                    stallRecoveryPhaseStartMs = nowMs;
                    flyWheelMotor.setPower(0.0);
                    lastPower = 0.0;
                }
            } else if (stallRecoveryPhase == 2) {
                lastPower = 0.0;
                flyWheelMotor.setPower(0.0);
                faultDetector.update(0.0, flyWheelMotor.getCurrentPosition(), currentSpeed);
                if (nowMs - stallRecoveryPhaseStartMs >= RobotConstants.FLYWHEEL_STALL_COAST_MS) {
                    stallRecoveryPhase = 0;
                    faultDetector.reset();
                    pid.reset();
                    pidSaturatedSinceMs = -1L;
                    lastHealthyRunMs = nowMs;
                }
            } else {
                updateVoltageCompensatedFeedforward();
                double power = pid.calculate(currentTarget, currentSpeed);
                lastPower = power;
                flyWheelMotor.setPower(power);

                faultDetector.update(power, flyWheelMotor.getCurrentPosition(), currentSpeed);

                pidSaturated = pid.isSaturated();
                double allowedError = Math.abs(currentTarget) * RobotConstants.FLYWHEEL_SPEED_ERROR_THRESHOLD_FRACTION;
                double speedError = Math.abs(currentTarget - currentSpeed);
                speedErrorExceeded = speedError > allowedError;

                // Clear accumulated PID windup once if saturation persists.
                if (pidSaturated) {
                    if (pidSaturatedSinceMs < 0L) {
                        pidSaturatedSinceMs = nowMs;
                    } else if (nowMs - pidSaturatedSinceMs >= RobotConstants.FLYWHEEL_PID_RECOVERY_MS
                            && nowMs - lastPidResetMs >= RobotConstants.FLYWHEEL_PID_RECOVERY_COOLDOWN_MS) {
                        pid.reset();
                        pidSaturatedSinceMs = -1L;
                        lastPidResetMs = nowMs;
                    }
                } else {
                    pidSaturatedSinceMs = -1L;
                }

                faultDetector.updatePidStatus(true, pidSaturated, currentTarget, currentSpeed, allowedError);
                faultDetector.updateOverspeedStatus(true, currentTarget, currentSpeed,
                        RobotConstants.FLYWHEEL_OVERSPEED_THRESHOLD_FRACTION,
                        RobotConstants.FLYWHEEL_OVERSPEED_TIMEOUT_MS);

                if (!faultDetector.isStallDetected() && !speedErrorExceeded) {
                    if (nowMs - lastHealthyRunMs >= RobotConstants.FLYWHEEL_RECOVERY_RESET_MS) {
                        stallRecoveryAttempts = 0;
                    }
                } else {
                    lastHealthyRunMs = nowMs;
                }

                // Attempt a bounded reverse pulse before latching stall auto E-stop.
                boolean hardFault = (RobotConstants.AUTO_ESTOP_FLYWHEEL_ON_OVERSPEED && faultDetector.isOverspeedDetected())
                        || (RobotConstants.AUTO_ESTOP_FLYWHEEL_ON_ENCODER_FAULT && faultDetector.isEncoderFault())
                        || (RobotConstants.AUTO_ESTOP_FLYWHEEL_ON_OVERCURRENT && faultDetector.isOvercurrentDetected());
                if (!hardFault
                        && faultDetector.isStallDetected()
                        && stallRecoveryAttempts < RobotConstants.FLYWHEEL_MAX_AUTO_RECOVERIES) {
                    stallRecoveryAttempts++;
                    stallRecoveryPhase = 1;
                    stallRecoveryPhaseStartMs = nowMs;
                    pidSaturated = false;
                    speedErrorExceeded = false;
                    pidSaturatedSinceMs = -1L;
                    pid.reset();
                    lastPower = RobotConstants.FLYWHEEL_STALL_PULSE_POWER;
                    flyWheelMotor.setPower(lastPower);
                } else if (shouldTriggerAutoEStop()) {
                    String reason = faultDetector.getPrimaryError().getShortLabel()
                            + ": " + faultDetector.getErrorMessage();
                    emergencyStop.triggerSubsystem(SUBSYSTEM_KEY, reason);
                    running = false;
                    stallRecoveryPhase = 0;
                    lastPower = 0.0;
                    flyWheelMotor.setPower(0.0);
                    pidSaturated = false;
                    speedErrorExceeded = false;
                    pidSaturatedSinceMs = -1L;
                    pid.reset();
                }
            }
        } else {
            lastPower = 0.0;
            flyWheelMotor.setPower(0.0);
            pidSaturated = false;
            speedErrorExceeded = false;
            faultDetector.update(0.0, flyWheelMotor.getCurrentPosition(), currentSpeed);
            faultDetector.updatePidStatus(false, false, currentTarget, currentSpeed, 0.0);
            faultDetector.updateOverspeedStatus(false, currentTarget, currentSpeed,
                    RobotConstants.FLYWHEEL_OVERSPEED_THRESHOLD_FRACTION,
                    RobotConstants.FLYWHEEL_OVERSPEED_TIMEOUT_MS);
        }

        reportTelemetry(currentSpeed, currentTarget);
    }

    private boolean shouldTriggerAutoEStop() {
        if (!RobotConstants.AUTO_ESTOP_FLYWHEEL_ENABLED) {
            return false;
        }
        return (RobotConstants.AUTO_ESTOP_FLYWHEEL_ON_OVERSPEED && faultDetector.isOverspeedDetected())
                || (RobotConstants.AUTO_ESTOP_FLYWHEEL_ON_STALL && faultDetector.isStallDetected())
                || (RobotConstants.AUTO_ESTOP_FLYWHEEL_ON_ENCODER_FAULT && faultDetector.isEncoderFault())
                || (RobotConstants.AUTO_ESTOP_FLYWHEEL_ON_OVERCURRENT && faultDetector.isOvercurrentDetected());
    }

    private void updateVoltageCompensatedFeedforward() {
        double measuredVoltage = voltageSensor == null ? Double.NaN : voltageSensor.getVoltage();
        boolean voltageValid = measuredVoltage > 0.0 && Double.isFinite(measuredVoltage);
        voltageFault = !voltageValid || measuredVoltage < RobotConstants.LOW_BATTERY_VOLTAGE_THRESHOLD;
        double voltage = voltageValid ? measuredVoltage : RobotConstants.FLYWHEEL_F_REFERENCE_VOLTAGE;
        double feedforward = configuredFeedforward
                * RobotConstants.FLYWHEEL_F_REFERENCE_VOLTAGE / voltage;
        pid.setKF(feedforward);

        TelemetryServer server = TelemetryServer.getInstance();
        server.setSubsystemTelemetry(SUBSYSTEM_KEY, "batteryVoltage", voltageValid ? measuredVoltage : 0.0);
        server.setSubsystemTelemetry(SUBSYSTEM_KEY, "voltageCompensationActive", voltageValid);
        server.setSubsystemTelemetry(SUBSYSTEM_KEY, "feedforwardGain", feedforward);
    }

    private static VoltageSensor findVoltageSensor(HardwareMap hardwareMap) {
        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            return sensor;
        }
        return null;
    }

    private void reportTelemetry(double currentSpeed, double currentTarget) {
        TelemetryServer server = TelemetryServer.getInstance();
        server.setSubsystemTelemetry(SUBSYSTEM_KEY, "targetSpeed", currentTarget);
        server.setSubsystemTelemetry(SUBSYSTEM_KEY, "currentSpeed", currentSpeed);
        server.setSubsystemTelemetry(SUBSYSTEM_KEY, "running", running);
        server.setSubsystemTelemetry(SUBSYSTEM_KEY, "motorPower", lastPower);
        server.setSubsystemTelemetry(SUBSYSTEM_KEY, "stallDetected", isStallDetected());
        server.setSubsystemTelemetry(SUBSYSTEM_KEY, "encoderFault", isEncoderFault());
        server.setSubsystemTelemetry(SUBSYSTEM_KEY, "pidSaturated", pidSaturated);
        server.setSubsystemTelemetry(SUBSYSTEM_KEY, "speedErrorExceeded", speedErrorExceeded);
        server.setSubsystemTelemetry(SUBSYSTEM_KEY, "overspeedDetected", faultDetector.isOverspeedDetected());
        server.setSubsystemTelemetry(SUBSYSTEM_KEY, "error", faultDetector.getPrimaryError().name());
        server.setSubsystemTelemetry(SUBSYSTEM_KEY, "eStopped", isEStopped());
        server.setSubsystemTelemetry(SUBSYSTEM_KEY, "autoRecovering", isAutoRecovering());
        server.setSubsystemTelemetry(SUBSYSTEM_KEY, "voltageFault", voltageFault);
        server.setPidGraph(currentTarget, currentSpeed);
    }

    public boolean isAutoRecovering() {
        return stallRecoveryPhase != 0;
    }

    public int getStallRecoveryAttempts() {
        return stallRecoveryAttempts;
    }

    public boolean hasVoltageFault() {
        return voltageFault;
    }

    public double getCurrentSpeed() {
        return lastCurrentSpeed;
    }

    public double getTargetSpeed() {
        return targetSpeed;
    }

    public double getMotorPower() {
        return lastPower;
    }

    public double getMotorCurrentAmps() {
        return faultDetector.getLastCurrentAmps();
    }

    public boolean isRunning() {
        return running;
    }

    public boolean isStallDetected() {
        return faultDetector.isStallDetected();
    }

    public boolean isEncoderFault() {
        return faultDetector.isEncoderFault();
    }

    public boolean isPidSaturated() {
        return pidSaturated;
    }

    public boolean isSpeedErrorExceeded() {
        return speedErrorExceeded;
    }
}
