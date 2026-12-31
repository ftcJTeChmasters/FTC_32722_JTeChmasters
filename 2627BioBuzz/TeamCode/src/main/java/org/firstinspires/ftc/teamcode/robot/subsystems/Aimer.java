package org.firstinspires.ftc.teamcode.robot.subsystems;

import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.config.HardwareNames;
import org.firstinspires.ftc.teamcode.config.RobotConstants;
import org.firstinspires.ftc.teamcode.robot.debug.TelemetryServer;

/**
 * Aimer subsystem with servo control and automatic ball size detection via color sensor.
 * <p>
 * The aimer positions a guide/flap near the flywheel to direct balls. It has two positions:
 * - Large balls (blue/red): wider opening
 * - Small balls (yellow): narrower opening
 * <p>
 * A color sensor mounted just before the flywheel detects the incoming ball color.
 * The launch sequence uses opponent-color detections to select a low-speed ejection
 * instead of a normal scoring shot.
 */
public class Aimer {

    private final Servo aimerServo;
    private final ColorSensor colorSensor;

    /** Current target position of the aimer servo. */
    private double targetPosition = RobotConstants.AIMER_POSITION_LARGE_BALLS;

    /** Last detected ball type from color sensor. */
    public enum BallType {
        UNKNOWN,
        LARGE_BLUE,
        LARGE_RED,
        SMALL_YELLOW
    }
    private BallType lastDetectedBallType = BallType.UNKNOWN;

    /** Current HSV values from color sensor. */
    private float[] hsvValues = new float[RobotConstants.COLOR_MODEL_COMPONENT_COUNT];

    /** Whether auto-detection is enabled (default true). */
    private boolean autoDetectEnabled = true;

    /** Whether the aimer is currently moving to a new position. */
    private boolean isMoving = false;
    private boolean colorSensorFault = false;
    private boolean colorGlareDetected = false;
    private int consecutiveGoodColorSamples = 0;
    private long glareStartedMs = -1L;

    public static final String SUBSYSTEM_KEY = "aimer";

    public Aimer(HardwareMap hardwareMap) {
        aimerServo = hardwareMap.get(Servo.class, HardwareNames.AIMER_SERVO);
        colorSensor = hardwareMap.get(ColorSensor.class, HardwareNames.COLOR_SENSOR);

        // Initialize servo to large ball position
        aimerServo.setPosition(RobotConstants.AIMER_POSITION_LARGE_BALLS);
        targetPosition = RobotConstants.AIMER_POSITION_LARGE_BALLS;

        TelemetryServer.getInstance().setSubsystemTelemetry("aimer", "position", targetPosition);
        TelemetryServer.getInstance().setSubsystemTelemetry("aimer", "ballType", "UNKNOWN");
        TelemetryServer.getInstance().setSubsystemTelemetry("aimer", "autoDetect", autoDetectEnabled);
    }

    /**
     * Sets the aimer to the large ball position (for blue/red balls).
     */
    public void setLargeBallPosition() {
        targetPosition = RobotConstants.AIMER_POSITION_LARGE_BALLS;
        aimerServo.setPosition(targetPosition);
        isMoving = true;
        TelemetryServer.getInstance().setSubsystemTelemetry("aimer", "position", targetPosition);
    }

    /**
     * Sets the aimer to the small ball position (for yellow balls).
     */
    public void setSmallBallPosition() {
        targetPosition = RobotConstants.AIMER_POSITION_SMALL_BALLS;
        aimerServo.setPosition(targetPosition);
        isMoving = true;
        TelemetryServer.getInstance().setSubsystemTelemetry("aimer", "position", targetPosition);
    }

    /**
     * Toggles between large and small ball positions.
     */
    public void togglePosition() {
        if (targetPosition == RobotConstants.AIMER_POSITION_LARGE_BALLS) {
            setSmallBallPosition();
        } else {
            setLargeBallPosition();
        }
    }

    /**
     * Sets the aimer servo position directly (0.0 to 1.0).
     *
     * @param position servo position (0.0 to 1.0)
     */
    public void setPosition(double position) {
        targetPosition = Math.max(0.0, Math.min(1.0, position));
        aimerServo.setPosition(targetPosition);
        isMoving = true;
        TelemetryServer.getInstance().setSubsystemTelemetry("aimer", "position", targetPosition);
    }

    /**
     * Enables or disables automatic ball type detection from color sensor.
     *
     * @param enabled true to enable auto-detection
     */
    public void setAutoDetectEnabled(boolean enabled) {
        this.autoDetectEnabled = enabled;
        TelemetryServer.getInstance().setSubsystemTelemetry("aimer", "autoDetect", enabled);
    }

    /** Returns true if auto-detection is enabled. */
    public boolean isAutoDetectEnabled() {
        return autoDetectEnabled;
    }

    /** Returns the last detected ball type. */
    public BallType getLastDetectedBallType() {
        return lastDetectedBallType;
    }

    /** Returns the current target servo position. */
    public double getTargetPosition() {
        return targetPosition;
    }

    /** Returns the current HSV values from the color sensor. */
    public float[] getHsvValues() {
        return hsvValues.clone();
    }

    public boolean hasColorSensorFault() {
        return colorSensorFault;
    }

    public boolean isColorGlareDetected() {
        return colorGlareDetected;
    }

    /** Returns true if the aimer servo is currently at the large ball position. */
    public boolean isAtLargeBallPosition() {
        return Math.abs(targetPosition - RobotConstants.AIMER_POSITION_LARGE_BALLS)
                < RobotConstants.AIMER_POSITION_TOLERANCE;
    }

    /** Returns true if the aimer servo is currently at the small ball position. */
    public boolean isAtSmallBallPosition() {
        return Math.abs(targetPosition - RobotConstants.AIMER_POSITION_SMALL_BALLS)
                < RobotConstants.AIMER_POSITION_TOLERANCE;
    }

    /**
     * Updates the color sensor reading and performs auto-detection if enabled.
     * Call this once per loop from the OpMode.
     */
    public void update() {
        int red;
        int green;
        int blue;
        try {
            red = colorSensor.red();
            green = colorSensor.green();
            blue = colorSensor.blue();
        } catch (RuntimeException e) {
            colorSensorFault = true;
            colorGlareDetected = false;
            consecutiveGoodColorSamples = 0;
            glareStartedMs = -1L;
            lastDetectedBallType = BallType.UNKNOWN;
            TelemetryServer.getInstance().setSubsystemTelemetry("aimer", "sensorFault", true);
            TelemetryServer.getInstance().setSubsystemTelemetry("aimer", "glare", false);
            TelemetryServer.getInstance().setSubsystemTelemetry("aimer", "ballType", BallType.UNKNOWN.name());
            return;
        }

        if (red < 0 || green < 0 || blue < 0) {
            colorSensorFault = true;
            colorGlareDetected = false;
            consecutiveGoodColorSamples = 0;
            glareStartedMs = -1L;
            lastDetectedBallType = BallType.UNKNOWN;
            TelemetryServer.getInstance().setSubsystemTelemetry("aimer", "sensorFault", true);
            TelemetryServer.getInstance().setSubsystemTelemetry("aimer", "glare", false);
            TelemetryServer.getInstance().setSubsystemTelemetry("aimer", "ballType", BallType.UNKNOWN.name());
            return;
        }

        if (colorSensorFault) {
            consecutiveGoodColorSamples++;
            if (consecutiveGoodColorSamples >= RobotConstants.COLOR_SENSOR_RECOVERY_GOOD_SAMPLES) {
                colorSensorFault = false;
                consecutiveGoodColorSamples = 0;
            }
        }

        long nowMs = System.currentTimeMillis();
        int glareThresh = RobotConstants.COLOR_SENSOR_GLARE_CHANNEL_THRESHOLD;
        if (red >= glareThresh && green >= glareThresh && blue >= glareThresh) {
            if (glareStartedMs < 0L) {
                glareStartedMs = nowMs;
            }
            colorGlareDetected = (nowMs - glareStartedMs) >= RobotConstants.COLOR_SENSOR_GLARE_TIMEOUT_MS;
        } else {
            glareStartedMs = -1L;
            colorGlareDetected = false;
        }

        // Convert RGB to HSV (0-360, 0-1, 0-1)
        float[] hsv = rgbToHsv(red, green, blue);
        hsvValues = hsv;

        // Detect ball type based on HSV hue (skip during active sensor fault/glare)
        BallType detectedType = (colorSensorFault || colorGlareDetected)
                ? BallType.UNKNOWN
                : detectBallType(hsv[0], hsv[1], hsv[2]);
        lastDetectedBallType = detectedType;

        // Auto-adjust aimer position based on detected ball type
        if (autoDetectEnabled && detectedType != BallType.UNKNOWN) {
            boolean isLargeBall = (detectedType == BallType.LARGE_BLUE || detectedType == BallType.LARGE_RED);

            // Check team color restriction: blue alliance doesn't shoot red balls, red alliance doesn't shoot blue balls
            boolean isOpponentColor = (RobotConstants.TEAM_COLOR_BLUE && detectedType == BallType.LARGE_RED)
                    || (!RobotConstants.TEAM_COLOR_BLUE && detectedType == BallType.LARGE_BLUE);

            if (isLargeBall && !isOpponentColor) {
                if (!isAtLargeBallPosition()) {
                    setLargeBallPosition();
                }
            } else if (detectedType == BallType.SMALL_YELLOW) {
                if (!isAtSmallBallPosition()) {
                    setSmallBallPosition();
                }
            }
            // If it's opponent color large ball, don't adjust (keep current position)
        }

        // Report telemetry
        TelemetryServer.getInstance().setSubsystemTelemetry("aimer", "ballType", detectedType.name());
        TelemetryServer.getInstance().setSubsystemTelemetry("aimer", "hue", hsv[0]);
        TelemetryServer.getInstance().setSubsystemTelemetry("aimer", "saturation", hsv[1]);
        TelemetryServer.getInstance().setSubsystemTelemetry("aimer", "value", hsv[2]);
        TelemetryServer.getInstance().setSubsystemTelemetry("aimer", "teamColorBlue", RobotConstants.TEAM_COLOR_BLUE);
        TelemetryServer.getInstance().setSubsystemTelemetry("aimer", "sensorFault", colorSensorFault);
        TelemetryServer.getInstance().setSubsystemTelemetry("aimer", "glare", colorGlareDetected);
    }

    /**
     * Detects ball type from HSV values.
     *
     * @param hue        hue (0-360)
     * @param saturation saturation (0-1)
     * @param value      value/brightness (0-1)
     * @return detected ball type
     */
    private BallType detectBallType(float hue, float saturation, float value) {
        // Need minimum saturation and value for reliable color detection
        if (saturation < RobotConstants.COLOR_MIN_SATURATION || value < RobotConstants.COLOR_MIN_VALUE) {
            return BallType.UNKNOWN;
        }

        // Check for BLUE (large ball)
        if (hue >= RobotConstants.COLOR_BLUE_HUE_MIN && hue <= RobotConstants.COLOR_BLUE_HUE_MAX) {
            return BallType.LARGE_BLUE;
        }

        // Check for RED (large ball) - wraps around 0/360
        if ((hue >= RobotConstants.COLOR_RED_HUE_MIN_1 && hue <= RobotConstants.COLOR_RED_HUE_MAX_1)
                || (hue >= RobotConstants.COLOR_RED_HUE_MIN_2 && hue <= RobotConstants.COLOR_RED_HUE_MAX_2)) {
            return BallType.LARGE_RED;
        }

        // Check for YELLOW (small ball)
        if (hue >= RobotConstants.COLOR_YELLOW_HUE_MIN && hue <= RobotConstants.COLOR_YELLOW_HUE_MAX) {
            return BallType.SMALL_YELLOW;
        }

        return BallType.UNKNOWN;
    }

    /**
     * Converts RGB values (0-255) to HSV (hue 0-360, saturation 0-1, value 0-1).
     */
    private float[] rgbToHsv(int redChannel, int greenChannel, int blueChannel) {
        float normalizedRed = (float) (redChannel / RobotConstants.COLOR_SENSOR_CHANNEL_MAX_VALUE);
        float normalizedGreen = (float) (greenChannel / RobotConstants.COLOR_SENSOR_CHANNEL_MAX_VALUE);
        float normalizedBlue = (float) (blueChannel / RobotConstants.COLOR_SENSOR_CHANNEL_MAX_VALUE);

        float maximumChannel = Math.max(
                normalizedRed,
                Math.max(normalizedGreen, normalizedBlue)
        );
        float minimumChannel = Math.min(
                normalizedRed,
                Math.min(normalizedGreen, normalizedBlue)
        );
        float channelDifference = maximumChannel - minimumChannel;

        float hueDegrees = 0.0f;
        float saturation = (maximumChannel == 0.0f) ? 0.0f : channelDifference / maximumChannel;
        float value = maximumChannel;

        if (channelDifference != 0.0f) {
            if (maximumChannel == normalizedRed) {
                hueDegrees = 60.0f * (((normalizedGreen - normalizedBlue) / channelDifference) % 6.0f);
            } else if (maximumChannel == normalizedGreen) {
                hueDegrees = 60.0f * (((normalizedBlue - normalizedRed) / channelDifference) + 2.0f);
            } else {
                hueDegrees = 60.0f * (((normalizedRed - normalizedGreen) / channelDifference) + 4.0f);
            }
        }
        if (hueDegrees < 0.0f) hueDegrees += 360.0f;

        return new float[]{hueDegrees, saturation, value};
    }

    /** Sets the team color (called from gamepad, not hardcoded). */
    public static void setTeamColorBlue(boolean isBlue) {
        RobotConstants.TEAM_COLOR_BLUE = isBlue;
    }

    /** Returns true if the current team color is blue alliance. */
    public static boolean isTeamColorBlue() {
        return RobotConstants.TEAM_COLOR_BLUE;
    }
}