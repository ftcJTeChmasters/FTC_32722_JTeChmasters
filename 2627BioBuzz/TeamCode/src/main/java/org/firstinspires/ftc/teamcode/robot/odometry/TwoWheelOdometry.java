package org.firstinspires.ftc.teamcode.robot.odometry;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.config.HardwareNames;
import org.firstinspires.ftc.teamcode.config.RobotConstants;
import org.firstinspires.ftc.teamcode.robot.debug.TelemetryServer;

/**
 * Two-wheel dead-wheel odometry localizer paired with the Control Hub IMU.
 * <p>
 * Tracks robot field position {@code (xPositionCentimeters, yPositionCentimeters)} and {@code headingDegrees}
 * using:
 * <ul>
 *   <li>One forward-aligned dead-wheel encoder pod ({@link HardwareNames#ODOMETRY_FORWARD_POD})</li>
 *   <li>One strafe-aligned dead-wheel encoder pod ({@link HardwareNames#ODOMETRY_STRAFE_POD})</li>
 *   <li>Control Hub built-in {@link IMU} ({@link HardwareNames#IMU}) for heading</li>
 * </ul>
 * <p>
 * Configured pod relative positions in {@link RobotConstants} are used to cancel
 * rotational coupling from off-center pod mounting, and pose-exponential arc
 * integration prevents heading-turn drift.
 * <p>
 * All position units are in centimeters.
 */
public class TwoWheelOdometry {

    private final DcMotor forwardPod;
    private final DcMotor strafePod;
    private final IMU imu;

    private int lastForwardTicks;
    private int lastStrafeTicks;
    private double lastRawHeadingRadians;

    private double xPositionCentimeters = 0.0;
    private double yPositionCentimeters = 0.0;
    private double headingRadians = 0.0;
    private double velocityXCentimetersPerSecond = 0.0;
    private double velocityYCentimetersPerSecond = 0.0;
    private double angularVelocityRadiansPerSecond = 0.0;
    private long lastUpdateNanos;
    private long lastHeadingUpdateNanos;
    private boolean hasValidUpdate;
    private boolean hasValidHeadingUpdate;
    private boolean imuFaultLatched;
    private boolean podFaultLatched;
    private boolean poseInvalid;
    private int consecutiveGoodHeadingSamples;
    private int consecutiveGoodPodSamples;
    private boolean autoRecovered;
    private String faultReason = "";
    private String poseInvalidReason = "";

    private int currentForwardTicks = 0;
    private int currentStrafeTicks = 0;

    public TwoWheelOdometry(HardwareMap hardwareMap) {
        forwardPod = hardwareMap.get(DcMotor.class, HardwareNames.ODOMETRY_FORWARD_POD);
        strafePod = hardwareMap.get(DcMotor.class, HardwareNames.ODOMETRY_STRAFE_POD);
        imu = hardwareMap.get(IMU.class, HardwareNames.IMU);

        RevHubOrientationOnRobot orientation = new RevHubOrientationOnRobot(
                RobotConstants.IMU_LOGO_FACING_DIRECTION,
                RobotConstants.IMU_USB_FACING_DIRECTION
        );
        imu.initialize(new IMU.Parameters(orientation));

        // Software baseline capture (avoids STOP_AND_RESET_ENCODER on shared motor ports)
        currentForwardTicks = forwardPod.getCurrentPosition();
        currentStrafeTicks = strafePod.getCurrentPosition();
        lastForwardTicks = currentForwardTicks;
        lastStrafeTicks = currentStrafeTicks;
        lastRawHeadingRadians = readRawImuYawRadians();
        long nowNanos = System.nanoTime();
        lastUpdateNanos = nowNanos;
        lastHeadingUpdateNanos = nowNanos;
    }

    /**
     * Updates the estimated field position and heading. Call once per loop.
     */
    public void update() {
        long nowNanos = System.nanoTime();
        boolean podReadOk = true;
        try {
            currentForwardTicks = forwardPod.getCurrentPosition();
            currentStrafeTicks = strafePod.getCurrentPosition();
        } catch (RuntimeException e) {
            podReadOk = false;
        }
        double rawHeadingRadians = readRawImuYawRadians();

        int deltaForwardTicks = currentForwardTicks - lastForwardTicks;
        int deltaStrafeTicks = currentStrafeTicks - lastStrafeTicks;
        double deltaTimeSeconds = (nowNanos - lastUpdateNanos) / 1_000_000_000.0;
        boolean validTime = Double.isFinite(deltaTimeSeconds)
                && deltaTimeSeconds > 0.0
                && deltaTimeSeconds <= RobotConstants.ODOMETRY_MAX_SAMPLE_INTERVAL_SECONDS;
        boolean validHeading = Double.isFinite(rawHeadingRadians);
        double deltaTheta = validHeading
                ? wrapRadians(rawHeadingRadians - lastRawHeadingRadians)
                : Double.NaN;

        if (podReadOk) {
            lastForwardTicks = currentForwardTicks;
            lastStrafeTicks = currentStrafeTicks;
        }
        if (validHeading) {
            lastRawHeadingRadians = rawHeadingRadians;
        }
        lastUpdateNanos = nowNanos;

        if (!validTime) {
            imuFaultLatched = true;
            podFaultLatched = true;
            hasValidUpdate = false;
            hasValidHeadingUpdate = false;
            consecutiveGoodHeadingSamples = 0;
            consecutiveGoodPodSamples = 0;
            faultReason = "dt invalid";
            velocityXCentimetersPerSecond = 0.0;
            velocityYCentimetersPerSecond = 0.0;
            angularVelocityRadiansPerSecond = 0.0;
            reportTelemetry();
            return;
        }

        // Heading (IMU) update is tracked separately from (X, Y) pose validity.
        boolean headingSampleOk = validHeading
                && Math.abs(Math.toDegrees(deltaTheta)) <= RobotConstants.ODOMETRY_MAX_SAMPLE_HEADING_DEGREES;
        if (headingSampleOk) {
            if (imuFaultLatched) {
                consecutiveGoodHeadingSamples++;
                if (consecutiveGoodHeadingSamples >= RobotConstants.ODOMETRY_RECOVERY_GOOD_SAMPLES) {
                    imuFaultLatched = false;
                    autoRecovered = true;
                    markPoseInvalid("glitch");
                    if (!podFaultLatched) {
                        faultReason = "";
                    }
                }
            }
            headingRadians = wrapRadians(headingRadians + deltaTheta);
            angularVelocityRadiansPerSecond = deltaTheta / deltaTimeSeconds;
            lastHeadingUpdateNanos = nowNanos;
            hasValidHeadingUpdate = true;
        } else {
            imuFaultLatched = true;
            hasValidHeadingUpdate = false;
            consecutiveGoodHeadingSamples = 0;
            faultReason = validHeading ? "IMU jump" : "IMU NaN";
            angularVelocityRadiansPerSecond = 0.0;
        }

        if (!podReadOk) {
            podFaultLatched = true;
            hasValidUpdate = false;
            consecutiveGoodPodSamples = 0;
            faultReason = "pod read err";
            velocityXCentimetersPerSecond = 0.0;
            velocityYCentimetersPerSecond = 0.0;
            reportTelemetry();
            return;
        }

        double deltaForwardPodCm = deltaForwardTicks
                * RobotConstants.ODOMETRY_FORWARD_CM_PER_TICK
                * RobotConstants.ODOMETRY_FORWARD_POD_DIRECTION;

        double deltaStrafePodCm = deltaStrafeTicks
                * RobotConstants.ODOMETRY_STRAFE_CM_PER_TICK
                * RobotConstants.ODOMETRY_STRAFE_POD_DIRECTION;

        if (!headingSampleOk) {
            velocityXCentimetersPerSecond = 0.0;
            velocityYCentimetersPerSecond = 0.0;
            reportTelemetry();
            return;
        }

        // Compensate for each pod's relative offset from the robot tracking center:
        //   v_x = -omega * y  =>  deltaForwardRobot = deltaPodFwd + y_fwd * dTheta
        //   v_y = +omega * x  =>  deltaStrafeRobot  = deltaPodStrafe - x_strafe * dTheta
        double deltaForwardRobot = deltaForwardPodCm
                + RobotConstants.ODOMETRY_FORWARD_POD_Y_CM * deltaTheta;
        double deltaStrafeRobot = deltaStrafePodCm
                - RobotConstants.ODOMETRY_STRAFE_POD_X_CM * deltaTheta;

        if (!Double.isFinite(deltaForwardRobot) || !Double.isFinite(deltaStrafeRobot)) {
            podFaultLatched = true;
            hasValidUpdate = false;
            consecutiveGoodPodSamples = 0;
            faultReason = "pod NaN";
            velocityXCentimetersPerSecond = 0.0;
            velocityYCentimetersPerSecond = 0.0;
            reportTelemetry();
            return;
        }

        if (podFaultLatched) {
            consecutiveGoodPodSamples++;
            if (consecutiveGoodPodSamples >= RobotConstants.ODOMETRY_RECOVERY_GOOD_SAMPLES) {
                podFaultLatched = false;
                autoRecovered = true;
                markPoseInvalid("glitch");
                if (!imuFaultLatched) {
                    faultReason = "";
                }
            } else {
                velocityXCentimetersPerSecond = 0.0;
                velocityYCentimetersPerSecond = 0.0;
                reportTelemetry();
                return;
            }
        }

        double translationCm = Math.hypot(deltaForwardRobot, deltaStrafeRobot);
        if (translationCm > RobotConstants.ODOMETRY_MAX_SAMPLE_TRANSLATION_CM) {
            // Excessive translation spike: keep sensors/heading running, mark absolute pose invalid.
            markPoseInvalid("jump");
            hasValidUpdate = true;
            velocityXCentimetersPerSecond = 0.0;
            velocityYCentimetersPerSecond = 0.0;
            reportTelemetry();
            return;
        }

        double previousX = xPositionCentimeters;
        double previousY = yPositionCentimeters;

        // Exact pose-exponential integration in the robot frame
        double sineTerm;
        double cosineTerm;
        if (Math.abs(deltaTheta) < RobotConstants.ODOMETRY_SMALL_ANGLE_THRESHOLD) {
            sineTerm = 1.0 - (deltaTheta * deltaTheta) / 6.0;
            cosineTerm = deltaTheta / 2.0;
        } else {
            sineTerm = Math.sin(deltaTheta) / deltaTheta;
            cosineTerm = (1.0 - Math.cos(deltaTheta)) / deltaTheta;
        }

        double deltaXRobot = sineTerm * deltaForwardRobot - cosineTerm * deltaStrafeRobot;
        double deltaYRobot = cosineTerm * deltaForwardRobot + sineTerm * deltaStrafeRobot;

        // Rotate robot-frame displacement into field coordinates using previous heading
        double previousHeadingRadians = wrapRadians(headingRadians - deltaTheta);
        double cosHeading = Math.cos(previousHeadingRadians);
        double sinHeading = Math.sin(previousHeadingRadians);
        xPositionCentimeters += deltaXRobot * cosHeading - deltaYRobot * sinHeading;
        yPositionCentimeters += deltaXRobot * sinHeading + deltaYRobot * cosHeading;
        velocityXCentimetersPerSecond = (xPositionCentimeters - previousX) / deltaTimeSeconds;
        velocityYCentimetersPerSecond = (yPositionCentimeters - previousY) / deltaTimeSeconds;
        hasValidUpdate = true;

        reportTelemetry();
    }

    /** Resets estimated pose to (0, 0, 0°). */
    public void resetPose() {
        setPose(0.0, 0.0, 0.0);
    }

    /**
     * Sets the current field pose to a known position and heading.
     *
     * @param xPositionCentimeters field X in centimeters
     * @param yPositionCentimeters field Y in centimeters
     * @param headingDegrees       heading in degrees (0° = +X Blue, 90° = +Y far, 180° = -X Red, 270° = -Y audience, CCW+)
     */
    public void setPose(double xPositionCentimeters, double yPositionCentimeters, double headingDegrees) {
        setPose(xPositionCentimeters, yPositionCentimeters, headingDegrees, true);
    }

    /**
     * Sets the current field pose and explicitly controls whether absolute (X, Y) is marked valid.
     */
    public void setPose(
            double xPositionCentimeters,
            double yPositionCentimeters,
            double headingDegrees,
            boolean markPoseValid
    ) {
        this.xPositionCentimeters = xPositionCentimeters;
        this.yPositionCentimeters = yPositionCentimeters;
        this.headingRadians = wrapRadians(Math.toRadians(normalizeHeadingDegrees(headingDegrees)));
        velocityXCentimetersPerSecond = 0.0;
        velocityYCentimetersPerSecond = 0.0;
        angularVelocityRadiansPerSecond = 0.0;
        hasValidUpdate = false;
        hasValidHeadingUpdate = false;
        imuFaultLatched = false;
        podFaultLatched = false;
        poseInvalid = !markPoseValid;
        consecutiveGoodHeadingSamples = 0;
        consecutiveGoodPodSamples = 0;
        autoRecovered = false;
        faultReason = "";
        poseInvalidReason = markPoseValid ? "" : "reset";

        currentForwardTicks = forwardPod.getCurrentPosition();
        currentStrafeTicks = strafePod.getCurrentPosition();
        lastForwardTicks = currentForwardTicks;
        lastStrafeTicks = currentStrafeTicks;
        lastRawHeadingRadians = readRawImuYawRadians();
        long nowNanos = System.nanoTime();
        lastUpdateNanos = nowNanos;
        lastHeadingUpdateNanos = nowNanos;
    }

    public double getXPositionCentimeters() {
        return xPositionCentimeters;
    }

    public double getYPositionCentimeters() {
        return yPositionCentimeters;
    }

    public double getHeadingRadians() {
        return headingRadians;
    }

    /** Returns heading normalized to [0, 360) degrees (0=+X Blue, 90=+Y far, 180=-X Red, 270=-Y audience, CCW+). */
    public double getHeadingDegrees() {
        return normalizeHeadingDegrees(Math.toDegrees(headingRadians));
    }

    public double getVelocityXCentimetersPerSecond() {
        return velocityXCentimetersPerSecond;
    }

    public double getVelocityYCentimetersPerSecond() {
        return velocityYCentimetersPerSecond;
    }

    public double getAngularVelocityRadiansPerSecond() {
        return angularVelocityRadiansPerSecond;
    }

    /** True when the IMU heading stream is valid and recent, independent of absolute (X, Y) validity. */
    public boolean isHeadingReliable() {
        return hasValidHeadingUpdate
                && !imuFaultLatched
                && System.nanoTime() - lastHeadingUpdateNanos <= RobotConstants.ODOMETRY_STALE_TIMEOUT_NANOS;
    }

    /** True when both IMU and encoder pods produce valid, recent samples (even if absolute pose drifted). */
    public boolean areSensorsReliable() {
        return isHeadingReliable()
                && hasValidUpdate
                && !podFaultLatched
                && System.nanoTime() - lastUpdateNanos <= RobotConstants.ODOMETRY_STALE_TIMEOUT_NANOS;
    }

    public boolean isPoseInvalid() {
        return poseInvalid;
    }

    public void setPoseValid(boolean valid) {
        this.poseInvalid = !valid;
        if (valid) {
            poseInvalidReason = "";
        }
    }

    public void markPoseInvalid() {
        markPoseInvalid("");
    }

    public void markPoseInvalid(String reason) {
        this.poseInvalid = true;
        if (reason != null && !reason.isEmpty()) {
            this.poseInvalidReason = reason;
        }
    }

    public String getPoseInvalidReason() {
        return poseInvalidReason;
    }

    public boolean wasAutoRecovered() {
        return autoRecovered;
    }

    /** True when sensors are healthy AND the absolute (X, Y) pose is valid. */
    public boolean isReliable() {
        return areSensorsReliable() && !poseInvalid;
    }

    public String getReliabilityStatus() {
        if (imuFaultLatched) {
            return faultReason.isEmpty() ? "IMU fault" : faultReason;
        }
        if (podFaultLatched) {
            return faultReason.isEmpty() ? "pod fault" : faultReason;
        }
        if (!hasValidUpdate || !hasValidHeadingUpdate) {
            return "waiting";
        }
        if (System.nanoTime() - lastUpdateNanos > RobotConstants.ODOMETRY_STALE_TIMEOUT_NANOS
                || System.nanoTime() - lastHeadingUpdateNanos > RobotConstants.ODOMETRY_STALE_TIMEOUT_NANOS) {
            return "stale";
        }
        if (poseInvalid) {
            return poseInvalidReason.isEmpty() ? "POSE_INVALID" : poseInvalidReason;
        }
        return "OK";
    }

    public int getForwardTicks() {
        return currentForwardTicks;
    }

    public int getStrafeTicks() {
        return currentStrafeTicks;
    }

    private double readRawImuYawRadians() {
        try {
            return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
        } catch (RuntimeException e) {
            return Double.NaN;
        }
    }

    /** Normalizes an angle in degrees to [0, 360). */
    public static double normalizeHeadingDegrees(double angleDegrees) {
        double wrapped = angleDegrees % 360.0;
        if (wrapped < 0.0) {
            wrapped += 360.0;
        }
        if (wrapped >= 360.0 || wrapped == -0.0) {
            wrapped = 0.0;
        }
        return wrapped;
    }

    private static double wrapRadians(double angleRadians) {
        double fullCircleRadians = 2.0 * Math.PI;
        double wrapped = (angleRadians + Math.PI) % fullCircleRadians;
        if (wrapped < 0) {
            wrapped += fullCircleRadians;
        }
        return wrapped - Math.PI;
    }

    private void reportTelemetry() {
        double headingDeg = getHeadingDegrees();
        TelemetryServer server = TelemetryServer.getInstance();
        server.setPosition(xPositionCentimeters, yPositionCentimeters, headingDeg);
        server.setSubsystemTelemetry("odometry", "xCm", xPositionCentimeters);
        server.setSubsystemTelemetry("odometry", "yCm", yPositionCentimeters);
        server.setSubsystemTelemetry("odometry", "headingDegrees", headingDeg);
        server.setSubsystemTelemetry("odometry", "forwardTicks", currentForwardTicks);
        server.setSubsystemTelemetry("odometry", "strafeTicks", currentStrafeTicks);
        server.setSubsystemTelemetry("odometry", "velocityXCmPerSec", velocityXCentimetersPerSecond);
        server.setSubsystemTelemetry("odometry", "velocityYCmPerSec", velocityYCentimetersPerSecond);
        server.setSubsystemTelemetry("odometry", "reliable", isReliable());
        server.setSubsystemTelemetry("odometry", "headingReliable", isHeadingReliable());
        server.setSubsystemTelemetry("odometry", "sensorsReliable", areSensorsReliable());
        server.setSubsystemTelemetry("odometry", "poseInvalid", poseInvalid);
    }
}
