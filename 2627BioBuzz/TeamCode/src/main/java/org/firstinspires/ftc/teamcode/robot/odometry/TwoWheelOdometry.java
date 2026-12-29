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
    private boolean hasValidUpdate;
    private boolean reliabilityFaultLatched;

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
        lastUpdateNanos = System.nanoTime();
    }

    /**
     * Updates the estimated field position and heading. Call once per loop.
     */
    public void update() {
        long nowNanos = System.nanoTime();
        currentForwardTicks = forwardPod.getCurrentPosition();
        currentStrafeTicks = strafePod.getCurrentPosition();
        double rawHeadingRadians = readRawImuYawRadians();

        int deltaForwardTicks = currentForwardTicks - lastForwardTicks;
        int deltaStrafeTicks = currentStrafeTicks - lastStrafeTicks;
        double deltaTimeSeconds = (nowNanos - lastUpdateNanos) / 1_000_000_000.0;
        boolean validHeading = Double.isFinite(rawHeadingRadians);
        double deltaTheta = validHeading
                ? wrapRadians(rawHeadingRadians - lastRawHeadingRadians)
                : Double.NaN;

        lastForwardTicks = currentForwardTicks;
        lastStrafeTicks = currentStrafeTicks;
        if (validHeading) {
            lastRawHeadingRadians = rawHeadingRadians;
        }
        lastUpdateNanos = nowNanos;

        double deltaForwardPodCm = deltaForwardTicks
                * RobotConstants.ODOMETRY_FORWARD_CM_PER_TICK
                * RobotConstants.ODOMETRY_FORWARD_POD_DIRECTION;

        double deltaStrafePodCm = deltaStrafeTicks
                * RobotConstants.ODOMETRY_STRAFE_CM_PER_TICK
                * RobotConstants.ODOMETRY_STRAFE_POD_DIRECTION;

        // Compensate for each pod's relative offset from the robot tracking center:
        //   v_x = -omega * y  =>  deltaForwardRobot = deltaPodFwd + y_fwd * dTheta
        //   v_y = +omega * x  =>  deltaStrafeRobot  = deltaPodStrafe - x_strafe * dTheta
        double deltaForwardRobot = deltaForwardPodCm
                + RobotConstants.ODOMETRY_FORWARD_POD_Y_CM * deltaTheta;
        double deltaStrafeRobot = deltaStrafePodCm
                - RobotConstants.ODOMETRY_STRAFE_POD_X_CM * deltaTheta;

        boolean validSample = validHeading
                && Double.isFinite(deltaTimeSeconds)
                && deltaTimeSeconds > 0.0
                && deltaTimeSeconds <= RobotConstants.ODOMETRY_MAX_SAMPLE_INTERVAL_SECONDS
                && Double.isFinite(deltaForwardRobot)
                && Double.isFinite(deltaStrafeRobot)
                && Math.hypot(deltaForwardRobot, deltaStrafeRobot)
                <= RobotConstants.ODOMETRY_MAX_SAMPLE_TRANSLATION_CM
                && Math.abs(Math.toDegrees(deltaTheta))
                <= RobotConstants.ODOMETRY_MAX_SAMPLE_HEADING_DEGREES;
        if (!validSample) {
            reliabilityFaultLatched = true;
            hasValidUpdate = false;
            velocityXCentimetersPerSecond = 0.0;
            velocityYCentimetersPerSecond = 0.0;
            angularVelocityRadiansPerSecond = 0.0;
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
        double cosHeading = Math.cos(headingRadians);
        double sinHeading = Math.sin(headingRadians);
        xPositionCentimeters += deltaXRobot * cosHeading - deltaYRobot * sinHeading;
        yPositionCentimeters += deltaXRobot * sinHeading + deltaYRobot * cosHeading;
        headingRadians = wrapRadians(headingRadians + deltaTheta);
        velocityXCentimetersPerSecond = (xPositionCentimeters - previousX) / deltaTimeSeconds;
        velocityYCentimetersPerSecond = (yPositionCentimeters - previousY) / deltaTimeSeconds;
        angularVelocityRadiansPerSecond = deltaTheta / deltaTimeSeconds;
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
     * @param xPositionCentimeters            field X in centimeters
     * @param yPositionCentimeters            field Y in centimeters
     * @param headingDegrees heading in degrees (0° = +X, CCW positive)
     */
    public void setPose(double xPositionCentimeters, double yPositionCentimeters, double headingDegrees) {
        this.xPositionCentimeters = xPositionCentimeters;
        this.yPositionCentimeters = yPositionCentimeters;
        this.headingRadians = wrapRadians(Math.toRadians(headingDegrees));
        velocityXCentimetersPerSecond = 0.0;
        velocityYCentimetersPerSecond = 0.0;
        angularVelocityRadiansPerSecond = 0.0;
        hasValidUpdate = false;
        reliabilityFaultLatched = false;

        currentForwardTicks = forwardPod.getCurrentPosition();
        currentStrafeTicks = strafePod.getCurrentPosition();
        lastForwardTicks = currentForwardTicks;
        lastStrafeTicks = currentStrafeTicks;
        lastRawHeadingRadians = readRawImuYawRadians();
        lastUpdateNanos = System.nanoTime();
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

    public double getHeadingDegrees() {
        return Math.toDegrees(headingRadians);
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

    public boolean isReliable() {
        return hasValidUpdate
                && !reliabilityFaultLatched
                && System.nanoTime() - lastUpdateNanos <= RobotConstants.ODOMETRY_STALE_TIMEOUT_NANOS;
    }

    public String getReliabilityStatus() {
        if (reliabilityFaultLatched) {
            return "invalid sample; reset pose to re-arm";
        }
        return isReliable() ? "reliable" : "waiting for valid sample";
    }

    public int getForwardTicks() {
        return currentForwardTicks;
    }

    public int getStrafeTicks() {
        return currentStrafeTicks;
    }

    private double readRawImuYawRadians() {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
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
    }
}
