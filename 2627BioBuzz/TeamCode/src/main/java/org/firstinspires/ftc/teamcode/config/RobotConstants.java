package org.firstinspires.ftc.teamcode.config;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;

/**
 * Centralized constants for all tunable robot parameters.
 * <p>
 * Every magic number used in subsystems, PID controllers, or OpModes should be
 * defined here. This makes tuning and maintenance much easier — you only need to
 * change values in one place instead of hunting through multiple files.
 */
public class RobotConstants {

    // =========================================================================
    // Hardware Configuration Feature Flags
    // =========================================================================

    /** Set to {@code true} once the two odometry pods and Control Hub IMU are installed and configured. */
    public static final boolean ODOMETRY_INSTALLED = true;

    /**
     * Whether the 4 mecanum drive motors have their own encoder cables plugged in.
     * Set to {@code false} if encoder ports are used for odometry pods or drive
     * motors run without encoders (prevents false encoder faults on drive motors).
     */
    public static final boolean MECANUM_MOTORS_HAVE_ENCODERS = true;

    // =========================================================================
    // Telemetry / Dashboard / Driver Station Viewer
    // =========================================================================

    /** Master switch to disable ALL TelemetryServer streaming (laptop dashboard). */
    public static final boolean DISABLE_TELEMETRY = false;

    /** Telemetry server port. */
    public static final int TELEMETRY_SERVER_PORT = 8000;

    /** Disable the separate read-only match-download HTTP service for competition use. */
    public static final boolean DISABLE_MATCH_PLAYBACK_SERVER = false;

    /** Port for the read-only match-download HTTP service; distinct from TelemetryServer. */
    public static final int MATCH_PLAYBACK_SERVER_PORT = 8001;

    /** Disable local match recording if storage or match logging is not wanted. */
    public static final boolean DISABLE_MATCH_RECORDING = false;

    /** Bounded handoff capacity; a full queue drops records rather than blocking robot control. */
    public static final int MATCH_RECORDING_QUEUE_CAPACITY = 512;
    public static final long MATCH_RECORDING_WRITER_POLL_MS = 100L;
    public static final long MATCH_RECORDING_STOP_WAIT_MS = 2500L;
    public static final int MATCH_PLAYBACK_ACCEPT_TIMEOUT_MS = 1000;
    public static final int MATCH_PLAYBACK_CLIENT_TIMEOUT_MS = 2000;
    public static final int MATCH_PLAYBACK_MAX_REQUEST_LINE_CHARS = 2048;
    public static final int MATCH_PLAYBACK_MAX_HEADER_LINE_CHARS = 2048;
    public static final int MATCH_PLAYBACK_MAX_HEADERS = 64;
    public static final int MATCH_PLAYBACK_COPY_BUFFER_BYTES = 8192;

    /** Driver Station telemetry transmission interval in milliseconds. */
    public static final int DS_TELEMETRY_INTERVAL_MS = 50;

    /** Minimum drive power shown as an active wheel in the Driver Station diagram. */
    public static final double TELEMETRY_WHEEL_ACTIVE_THRESHOLD = 0.05;

    /** Battery voltage at or above which Driver Station shows healthy green. */
    public static final double DS_GOOD_BATTERY_VOLTAGE = 12.2;

    /** Battery voltage below which Driver Station shows warning/critical color. */
    public static final double DS_WARN_BATTERY_VOLTAGE = 11.4;

    // =========================================================================
    // Gamepad Constants
    // =========================================================================

    /** Deadzone for gamepad sticks and triggers (0.0 to 1.0). */
    public static final double GAMEPAD_DEADZONE = 0.05;

    /** Speed multiplier for fast mode (full speed). */
    public static final double FAST_SPEED_MULTIPLIER = 1.0;

    /** Speed multiplier for slow/precision mode. */
    public static final double SLOW_SPEED_MULTIPLIER = 0.5;

    /** Power level for controller rumble feedback when movement is blocked by position hold. */
    public static final double BLOCKED_INPUT_RUMBLE_INTENSITY = 0.35;

    /** Duration of controller rumble feedback when movement is blocked by position hold. */
    public static final int BLOCKED_INPUT_RUMBLE_DURATION_MS = 120;

    /** Power level for driver rumble confirming an important action. */
    public static final double ACTION_CONFIRMATION_RUMBLE_INTENSITY = 0.35;

    /** Duration of driver rumble confirming an important action. */
    public static final int ACTION_CONFIRMATION_RUMBLE_DURATION_MS = 150;

    /** Number of rumble pulses used to report newly detected faults. */
    public static final int FAULT_RUMBLE_BLIPS = 3;

    /** Initial manual translation frame; Options/Menu toggles this at runtime. */
    public static final boolean FIELD_CENTRIC_DRIVE_DEFAULT = true;

    /** Field X direction produced by pushing the driver's left stick forward. */
    public static final double DRIVER_FORWARD_FIELD_X_BLUE_SIGN = -1.0;
    public static final double DRIVER_FORWARD_FIELD_X_RED_SIGN = 1.0;

    /** Field Y direction produced by pushing the driver's left stick right. */
    public static final double DRIVER_STRAFE_FIELD_Y_SIGN = -1.0;

    // =========================================================================
    // DriveTrain Constants
    // =========================================================================

    /** Acceleration rate for drive motors (power change per second). */
    public static final double DRIVETRAIN_ACCELERATION_RATE = 5.0;

    /** Deceleration rate for drive motors (power change per second). */
    public static final double DRIVETRAIN_DECELERATION_RATE = 100.0;

    /** Maximum delta time to process in update loop (seconds) — ignores loop hiccups. */
    public static final double DRIVETRAIN_MAX_DELTA_TIME_SECONDS = 0.1;

    /** Minimum ramp rate for DriveTrain (power per second). */
    public static final double DRIVETRAIN_MIN_RAMP_RATE = 0.01;

    /** Output bounds for DriveTrain clip function. */
    public static final double DRIVETRAIN_OUTPUT_MIN = -1.0;
    public static final double DRIVETRAIN_OUTPUT_MAX = 1.0;

    /** Enable field-coordinate virtual keep-out zones when odometry is reliable. */
    public static final boolean VIRTUAL_WALLS_ENABLED = true;
    public static final double VIRTUAL_WALL_MAX_SPEED_ESTIMATE_CM_PER_SECOND = 120.0;
    public static final double VIRTUAL_WALL_MAX_DECELERATION_CM_PER_SECOND_SQUARED = 150.0;
    public static final double VIRTUAL_WALL_REACTION_TIME_SECONDS = 0.15;
    public static final double VIRTUAL_WALL_MAX_TURN_RATE_DEGREES_PER_SECOND = 180.0;
    public static final int VIRTUAL_WALL_CIRCLE_POLYGON_SIDES = 24;

    public static final double ROBOT_LENGTH_CM = 42.0;
    public static final double ROBOT_WIDTH_CM = 44.0;
    public static final double ROBOT_HALF_LENGTH_CM = ROBOT_LENGTH_CM / 2.0;
    public static final double ROBOT_HALF_WIDTH_CM = ROBOT_WIDTH_CM / 2.0;
    public static final double ROBOT_COLLISION_RADIUS_CM =
            Math.hypot(ROBOT_HALF_LENGTH_CM, ROBOT_HALF_WIDTH_CM);

    /** Effective wheel diameter starting value; calibrate on the assembled robot. */
    public static final double DRIVE_WHEEL_DIAMETER_CM = 7.65;

    /** Encoder ticks per driven wheel/output revolution after gearing. */
    public static final double DRIVE_WHEEL_TICKS_PER_REVOLUTION = 529.2;

    /** Measured wheel-center spacing, converted from millimeters to centimeters. */
    public static final double DRIVE_WHEELBASE_CM = 28.8;
    public static final double DRIVE_TRACK_WIDTH_CM = 34.699097;

    /** Traction control is driver-toggleable; it starts off until verified on blocks. */
    public static final boolean TRACTION_CONTROL_AVAILABLE = true;
    public static final double TRACTION_SLIP_RATIO_THRESHOLD = 0.35;
    public static final double TRACTION_MIN_ENCODER_SPEED_TICKS_PER_SECOND = 100.0;
    public static final double TRACTION_MIN_DRIVE_POWER = 0.20;
    public static final long TRACTION_SLIP_CONFIRMATION_MS = 120L;
    public static final long TRACTION_RECOVERY_DELAY_MS = 250L;
    public static final double TRACTION_MIN_POWER_SCALE = 0.35;
    public static final double TRACTION_REDUCTION_PER_SECOND = 1.8;
    public static final double TRACTION_RECOVERY_PER_SECOND = 0.30;
    public static final double TRACTION_SLIP_RESPONSE_GAIN = 1.5;

    /** Odometry samples outside these bounds latch its reliability warning for the OpMode. */
    public static final double ODOMETRY_MAX_SAMPLE_TRANSLATION_CM = 30.0;
    public static final double ODOMETRY_MAX_SAMPLE_HEADING_DEGREES = 60.0;
    public static final double ODOMETRY_MAX_SAMPLE_INTERVAL_SECONDS = 1.0;
    public static final long ODOMETRY_STALE_TIMEOUT_NANOS = 500_000_000L;
    public static final int ODOMETRY_RECOVERY_GOOD_SAMPLES = 5;
    public static final double ODOMETRY_POD_CHECK_WHEEL_SPEED_TICKS_PER_SEC = 180.0;
    public static final double ODOMETRY_POD_CHECK_MIN_TURN_RAD_PER_SEC = 0.6;
    public static final long ODOMETRY_FROZEN_POD_TIMEOUT_MS = 600L;

    /** Battery brownout and drivetrain current-limit soft protection. */
    public static final double BROWNOUT_VOLTAGE_THRESHOLD = 10.5;
    public static final double BROWNOUT_RECOVERY_VOLTAGE = 11.2;
    public static final double BROWNOUT_POWER_SCALE = 0.70;
    public static final double BROWNOUT_SCALE_RATE_PER_SECOND = 1.5;
    public static final double DRIVETRAIN_CURRENT_WARN_AMPS = 6.5;
    public static final double DRIVETRAIN_CURRENT_THROTTLE_SCALE = 0.75;

    /** Alliance-relative offsets for R3 point-to-heading mode (0=+X Blue, 90=+Y far, 180=-X Red, 270=-Y audience). */
    public static final double HEADING_MODE_BLUE_OFFSET_DEGREES = 90.0;
    public static final double HEADING_MODE_RED_OFFSET_DEGREES = 270.0;

    /** Duration face buttons must be held to trigger their secondary functions. */
    public static final long GAMEPAD_SECOND_FUNCTION_HOLD_MS = 1000L;

    /** Corner/wall check parameters for the Cross/A hold pose reset. */
    public static final double CORNER_CHECK_POWER = 0.22;
    public static final long CORNER_CHECK_AXIS_TIMEOUT_MS = 450L;
    public static final long CORNER_CHECK_SETTLE_IGNORE_MS = 100L;
    public static final long CORNER_CHECK_PAUSE_BETWEEN_AXES_MS = 60L;
    public static final double CORNER_CHECK_CURRENT_STOP_AMPS = 3.5;
    public static final double CORNER_CHECK_STALL_DELTA_CM = 0.25;
    public static final long CORNER_CHECK_STALL_CONFIRM_MS = 120L;
    public static final double CORNER_CHECK_MAX_DELTA_CM = 3.0;
    public static final double CORNER_CHECK_MAX_HEADING_DRIFT_DEGREES = 6.0;
    public static final double CORNER_CHECK_MAX_START_HEADING_ERROR_DEGREES = 15.0;
    public static final double CORNER_CHECK_STALL_WHEEL_SPEED_TICKS_PER_SEC = 120.0;

    public static final boolean MECANUM_REVERSE_FRONT_LEFT = false;
    public static final boolean MECANUM_REVERSE_FRONT_RIGHT = true;
    public static final boolean MECANUM_REVERSE_BACK_LEFT = true;
    public static final boolean MECANUM_REVERSE_BACK_RIGHT = true;

    // =========================================================================
    // Two-Wheel Odometry + IMU Configuration (centimeters & degrees)
    // =========================================================================
    // Robot coordinate convention:
    //   +X = Robot Forward
    //   +Y = Robot Left
    //   +Heading = Counter-Clockwise (CCW)
    //
    // Measure each odometry wheel center relative to the robot's tracking center:
    //   - X offset: positive = forward of center, negative = behind center
    //   - Y offset: positive = left of center, negative = right of center

    /** Encoder ticks per full revolution of each odometry dead wheel. */
    public static final double ODOMETRY_TICKS_PER_REV = 2000.0;

    /** Diameter of the odometry dead wheels in centimeters (e.g., 32mm = 3.2cm, 48mm = 4.8cm). */
    public static final double ODOMETRY_WHEEL_DIAMETER_CM = 3.2; // 32mm

    /** Linear travel in centimeters per encoder tick for the forward odometry pod. */
    public static final double ODOMETRY_FORWARD_CM_PER_TICK =
            (Math.PI * ODOMETRY_WHEEL_DIAMETER_CM) / ODOMETRY_TICKS_PER_REV;

    /** Linear travel in centimeters per encoder tick for the strafe odometry pod. */
    public static final double ODOMETRY_STRAFE_CM_PER_TICK =
            (Math.PI * ODOMETRY_WHEEL_DIAMETER_CM) / ODOMETRY_TICKS_PER_REV;

    /**
     * Direction sign for the forward odometry pod (+1.0 or -1.0).
     * Must produce positive ticks when the robot moves FORWARD (+X).
     */
    public static final double ODOMETRY_FORWARD_POD_DIRECTION = 1.0;

    /**
     * Direction sign for the strafe odometry pod (+1.0 or -1.0).
     * Must produce positive ticks when the robot moves LEFT (+Y).
     */
    public static final double ODOMETRY_STRAFE_POD_DIRECTION = 1.0;

    /** Forward pod X position relative to robot center (centimeters, + = forward). */
    public static final double ODOMETRY_FORWARD_POD_X_CM = -11;

    /**
     * Forward pod Y position relative to robot center (centimeters, + = left, - = right).
     * Used to cancel forward-pod rotation coupling during turns.
     */
    public static final double ODOMETRY_FORWARD_POD_Y_CM = 8.05;

    /**
     * Strafe pod X position relative to robot center (centimeters, + = forward, - = backward).
     * Used to cancel strafe-pod rotation coupling during turns.
     */
    public static final double ODOMETRY_STRAFE_POD_X_CM = -0.5;

    /** Strafe pod Y position relative to robot center (centimeters, + = left). */
    public static final double ODOMETRY_STRAFE_POD_Y_CM = 9.25;

    /** Small-angle threshold (radians) for Taylor approximation in pose exponential. */
    public static final double ODOMETRY_SMALL_ANGLE_THRESHOLD = 1e-6;

    /** Control Hub logo orientation on the robot for the built-in IMU. */
    public static final RevHubOrientationOnRobot.LogoFacingDirection IMU_LOGO_FACING_DIRECTION =
            RevHubOrientationOnRobot.LogoFacingDirection.LEFT;

    /** Control Hub USB port orientation on the robot for the built-in IMU. */
    public static final RevHubOrientationOnRobot.UsbFacingDirection IMU_USB_FACING_DIRECTION =
            RevHubOrientationOnRobot.UsbFacingDirection.UP;

    // =========================================================================
    // FlyWheel Constants
    // =========================================================================

    /** Target speed for large balls (encoder ticks per second). */
    public static final double FLYWHEEL_LARGE_BALL_TARGET_SPEED = 1620.0;

    /** Target speed for small balls (encoder ticks per second). */
    public static final double FLYWHEEL_SMALL_BALL_TARGET_SPEED = 1300.0;

    /** Initial low-speed target for gently rejecting opponent balls; tune on the robot. */
    public static final double OPPONENT_BALL_EJECT_TARGET_SPEED_TICKS_PER_SECOND =
            FLYWHEEL_SMALL_BALL_TARGET_SPEED * 0.20;

    /** Default target speed for the flywheel (encoder ticks per second). */
    public static final double FLYWHEEL_DEFAULT_TARGET_SPEED = FLYWHEEL_SMALL_BALL_TARGET_SPEED;

    /** Overspeed threshold as a fraction above the target speed (e.g., 0.5 = 50%). */
    public static final double FLYWHEEL_OVERSPEED_THRESHOLD_FRACTION = 0.15;

    /** Time (ms) the flywheel may remain above the overspeed threshold before Auto E-Stop. */
    public static final long FLYWHEEL_OVERSPEED_TIMEOUT_MS = 1000;

    /** Flywheel automatic stall/saturation recovery parameters. */
    public static final int FLYWHEEL_MAX_AUTO_RECOVERIES = 1;
    public static final double FLYWHEEL_STALL_PULSE_POWER = -0.35;
    public static final long FLYWHEEL_STALL_PULSE_MS = 180L;
    public static final long FLYWHEEL_STALL_COAST_MS = 120L;
    public static final long FLYWHEEL_RECOVERY_RESET_MS = 4000L;
    public static final long FLYWHEEL_PID_RECOVERY_MS = 500L;
    public static final long FLYWHEEL_PID_RECOVERY_COOLDOWN_MS = 1500L;

    /** FlyWheel PID proportional gain. */
    public static final double FLYWHEEL_P = 0.0002;

    /** FlyWheel PID integral gain. */
    public static final double FLYWHEEL_I = 0.00002;

    /** FlyWheel PID derivative gain. */
    public static final double FLYWHEEL_D = 0.00002;

    /** Reference voltage for flywheel feedforward voltage compensation. */
    public static final double FLYWHEEL_F_REFERENCE_VOLTAGE = 12.30;

    /** FlyWheel PID feedforward gain at the reference voltage. */
    public static final double FLYWHEEL_F = 0.00045;

    // =========================================================================
    // Intake Constants
    // =========================================================================

    /** Intake motor state: stopped. */
    public static final int INTAKE_MOTOR_STOPPED = 0;

    /** Intake motor state: idle (holding low speed). */
    public static final int INTAKE_MOTOR_IDLE = 1;

    /** Intake motor state: normal intake operation. */
    public static final int INTAKE_MOTOR_NORMAL = 2;

    /** Intake motor state: super mode (high speed for pushing through jams). */
    public static final int INTAKE_MOTOR_SUPER = 3;

    /** Intake motor state: reverse (for clearing jams). */
    public static final int INTAKE_MOTOR_REVERSE = 4;

    // Speeds
    /** Normal intake motor speed (-1.0 to 1.0). */
    public static final double INTAKE_MOTOR_SPEED = 0.5;

    /** Super mode intake motor speed (-1.0 to 1.0). */
    public static final double INTAKE_MOTOR_SUPER_SPEED = 1.0;

    /** Idle intake motor speed (-1.0 to 1.0). */
    public static final double INTAKE_MOTOR_IDLE_SPEED = 0.1;

    /** Reverse intake motor speed (-1.0 to 1.0). */
    public static final double INTAKE_MOTOR_REVERSE_SPEED = -0.5;

    // Speed thresholds
    /** Minimum speed to consider motor started (ticks/sec). */
    public static final int INTAKE_MOTOR_START_SPEED = 5;

    /** Speed below which motor is considered stalled (ticks/sec). */
    public static final int INTAKE_MOTOR_STALL_SPEED = 50;

    /** Speed threshold to enter super mode (ticks/sec). */
    public static final int INTAKE_MOTOR_SUPER_START_SPEED = 500;

    // Idle detection
    /** Time window for stability detection (ms). */
    public static final long INTAKE_STABLE_TIME_MS = 5000;

    /** Maximum average speed change between loops for stability (ticks/sec). */
    public static final double INTAKE_STABLE_THRESHOLD = 8.0;

    /** Time to let motor settle after entering idle (ms). */
    public static final long INTAKE_IDLE_SETTLE_MS = 1000;

    /** Speed deviation from idle average that exits idle (ticks/sec). */
    public static final double INTAKE_IDLE_EXIT_THRESHOLD = 50.0;

    // Stall recovery
    /** Grace period after state change before stall checks (ms). */
    public static final long INTAKE_STATE_GRACE_MS = 50;

    /** Grace period when spinning up to normal before judging super-mode boost (ms). */
    public static final long INTAKE_SPINUP_GRACE_MS = 250;

    /** Grace period after entering STOPPED so coasting doesn't re-trigger NORMAL (ms). */
    public static final long INTAKE_STOP_COAST_GRACE_MS = 400;

    /** Maximum time to reverse before returning to normal (ms). */
    public static final long INTAKE_REVERSE_TIME_MS = 200;

    /** Time stopped before going back to idle (ms). */
    public static final long INTAKE_STOP_TIME_MS = 5000;

    /** Intake multi-attempt jam recovery and pre-stall current trigger. */
    public static final int INTAKE_MAX_JAM_RECOVERIES = 2;
    public static final double INTAKE_RETRY_REVERSE_TIME_FACTOR = 1.5;
    public static final long INTAKE_RECOVERY_RESET_MS = 2500L;
    public static final double INTAKE_PRE_STALL_CURRENT_AMPS = 6.5;
    public static final long INTAKE_PRE_STALL_TIMEOUT_MS = 180L;

    // =========================================================================
    // Fault Detection & Motor Error Utility Thresholds
    // =========================================================================

    /** Minimum interval between velocity delta samples for non-DcMotorEx motors (ns). */
    public static final long VELOCITY_MIN_SAMPLE_NANOSECONDS = 5_000_000L;

    /** Maximum allowed PID output before considering it saturated (0.0 to 1.0). */
    public static final double PID_SATURATION_THRESHOLD = 0.95;

    /** Time in seconds before declaring a motor stalled (no position change). */
    public static final double MOTOR_STALL_TIMEOUT_SECONDS = 1.0;

    /** Maximum allowed difference between target and actual position (degrees). */
    public static final double POSITION_ERROR_THRESHOLD_DEGREES = 10.0;

    /** Minimum battery voltage before warning (volts). */
    public static final double LOW_BATTERY_VOLTAGE_THRESHOLD = 11.0;

    /** Minimum accepted overcurrent threshold for DcMotorEx motors (Amps). */
    public static final double MOTOR_OVERCURRENT_MINIMUM_AMPS = 0.5;

    /** Overcurrent threshold for DcMotorEx motors (Amps). */
    public static final double MOTOR_OVERCURRENT_AMPS = 8.5;

    /** Duration (ms) above overcurrent threshold before reporting OVERCURRENT. */
    public static final long MOTOR_OVERCURRENT_TIMEOUT_MS = 400;

    /** Power threshold above which to check for reversed encoder polarity (0.0 to 1.0). */
    public static final double MOTOR_REVERSED_ENCODER_POWER_THRESHOLD = 0.25;

    /** Speed magnitude (ticks/sec) opposite to power sign needed to flag reversed encoder. */
    public static final double MOTOR_REVERSED_ENCODER_SPEED_THRESHOLD = 100.0;

    /** Duration (ms) of opposite-sign speed before flagging REVERSED_ENCODER. */
    public static final long MOTOR_REVERSED_ENCODER_TIMEOUT_MS = 500;

    /** Duration (ms) of continuous PID saturation before reporting PID_SATURATED. */
    public static final long MOTOR_PID_SATURATION_TIMEOUT_MS = 750;

    /** Duration (ms) of continuous speed error before reporting SPEED_ERROR. */
    public static final long MOTOR_SPEED_ERROR_TIMEOUT_MS = 750;

    // =========================================================================
    // DriveTrain Fault Detection Thresholds
    // =========================================================================

    /** Power threshold above which to check for encoder faults (0.0 to 1.0). */
    public static final double DRIVETRAIN_ENCODER_FAULT_POWER_THRESHOLD = 0.15;

    /** Time (ms) with no position change while powered before declaring encoder fault. */
    public static final long DRIVETRAIN_ENCODER_FAULT_TIMEOUT_MS = 500;

    /** Power threshold above which to check for motor stall (0.0 to 1.0). */
    public static final double DRIVETRAIN_STALL_POWER_THRESHOLD = 0.2;

    /** Speed threshold (ticks/sec) below which motor is considered stalled. */
    public static final double DRIVETRAIN_STALL_SPEED_THRESHOLD = 50.0;

    // =========================================================================
    // Intake Fault Detection Thresholds
    // =========================================================================

    /** Power threshold above which to check for encoder faults (0.0 to 1.0). */
    public static final double INTAKE_ENCODER_FAULT_POWER_THRESHOLD = 0.15;

    /** Time (ms) with no position change while powered before declaring encoder fault. */
    public static final long INTAKE_ENCODER_FAULT_TIMEOUT_MS = 500;

    /** Power threshold above which to check for motor stall (0.0 to 1.0). */
    public static final double INTAKE_STALL_POWER_THRESHOLD = 0.2;

    /** Speed threshold (ticks/sec) below which motor is considered stalled. */
    public static final double INTAKE_STALL_SPEED_THRESHOLD = 50.0;

    // =========================================================================
    // FlyWheel Fault Detection Thresholds
    // =========================================================================

    /** Power threshold above which to check for encoder faults (0.0 to 1.0). */
    public static final double FLYWHEEL_ENCODER_FAULT_POWER_THRESHOLD = 0.15;

    /** Time (ms) with no position change while powered before declaring encoder fault. */
    public static final long FLYWHEEL_ENCODER_FAULT_TIMEOUT_MS = 500;

    /** Power threshold above which to check for motor stall (0.0 to 1.0). */
    public static final double FLYWHEEL_STALL_POWER_THRESHOLD = 0.2;

    /** Speed threshold (ticks/sec) below which motor is considered stalled. */
    public static final double FLYWHEEL_STALL_SPEED_THRESHOLD = 50.0;

    /** Speed error threshold as fraction of target (e.g., 0.2 = 20%). */
    public static final double FLYWHEEL_SPEED_ERROR_THRESHOLD_FRACTION = 0.2;

    // =========================================================================
    // Autonomous Constants
    // =========================================================================

    /** Drive power for AutoLeave routine (0.0 to 1.0). */
    public static final double AUTO_LEAVE_DRIVE_POWER = 0.2;

    /** Wait duration for AutoLeave routine (milliseconds). */
    public static final long AUTO_LEAVE_WAIT_MILLISECONDS = 1000;

    // =========================================================================
    // PID Controller Default Constants
    // =========================================================================

    /** Default minimum output for PID controllers. */
    public static final double PID_DEFAULT_OUTPUT_MIN = -1.0;

    /** Default maximum output for PID controllers. */
    public static final double PID_DEFAULT_OUTPUT_MAX = 1.0;

    // =========================================================================
    // Aimer / Color Sensor Constants
    // =========================================================================

    /** Aimer servo position for large balls (blue/red) - range 0.0 to 1.0. */
    public static final double AIMER_POSITION_LARGE_BALLS = 0.45;

    /** Aimer servo position for small balls (yellow) - range 0.0 to 1.0. */
    public static final double AIMER_POSITION_SMALL_BALLS = 0.0;

    /** Color sensor HSV hue range for BLUE balls (large) - approximate center 210. */
    public static final int COLOR_BLUE_HUE_MIN = 180;
    public static final int COLOR_BLUE_HUE_MAX = 240;

    /** Color sensor HSV hue range for RED balls (large) - wraps around 0/360. */
    public static final int COLOR_RED_HUE_MIN_1 = 0;
    public static final int COLOR_RED_HUE_MAX_1 = 40;
    public static final int COLOR_RED_HUE_MIN_2 = 340;
    public static final int COLOR_RED_HUE_MAX_2 = 360;

    /** Color sensor HSV hue range for YELLOW balls (small) - approximate center 90. */
    public static final int COLOR_YELLOW_HUE_MIN = 80;
    public static final int COLOR_YELLOW_HUE_MAX = 100;

    /** Minimum color sensor saturation to consider a valid color reading. */
    public static final double COLOR_MIN_SATURATION = 0.2;

    /** Minimum color sensor value (brightness) to consider a valid color reading. */
    public static final double COLOR_MIN_VALUE = 0.002;

    /** Maximum raw RGB channel value returned by the configured FTC ColorSensor API. */
    public static final double COLOR_SENSOR_CHANNEL_MAX_VALUE = 255.0;

    /** Number of components in one HSV color-model sample. */
    public static final int COLOR_MODEL_COMPONENT_COUNT = 3;

    /** Color sensor fault and glare detection thresholds. */
    public static final int COLOR_SENSOR_GLARE_CHANNEL_THRESHOLD = 254;
    public static final long COLOR_SENSOR_GLARE_TIMEOUT_MS = 400L;
    public static final int COLOR_SENSOR_RECOVERY_GOOD_SAMPLES = 5;

    /** Position tolerance for considering the aimer settled at a ball-size target. */
    public static final double AIMER_POSITION_TOLERANCE = 0.05;

    /** Team color: true = BLUE alliance, false = RED alliance. Set via gamepad, not code. */
    public static boolean TEAM_COLOR_BLUE = true;

    // =========================================================================
    // Ball Launch Sequence Configuration
    // =========================================================================

    /** Provisional servo positions; verify clearance and travel on the robot before competition use. */
    public static final double SERVO_POSITION_MINIMUM = 0.0;
    public static final double SERVO_POSITION_MAXIMUM = 1.0;
    public static final double BALL_PUSHER_START_POSITION = 0.35;
    public static final double BALL_PUSHER_STAGE_POSITION = 0.5;
    public static final double BALL_PUSHER_FULL_POSITION = 0.65;
    public static final double EARLY_STOPPER_CLOSED_POSITION = 0.4;
    public static final double EARLY_STOPPER_OPEN_POSITION = 0.6;

    /** Minimum flywheel speed used during initial detection and final spin-down, in encoder ticks per second. */
    public static final double LAUNCH_MINIMUM_FLYWHEEL_SPEED_TICKS_PER_SECOND = 50.0;

    /** Maximum relative flywheel speed error accepted before a shot. */
    public static final double LAUNCH_FLYWHEEL_READY_TOLERANCE_FRACTION = 0.05;

    /** Maximum time allowed for the flywheel and aimer to reach their pre-shot targets. */
    public static final long LAUNCH_FLYWHEEL_READY_TIMEOUT_MS = 8000;

    /** Time to wait for the color sensor to detect the initial ball before failing with a useful reason. */
    public static final long LAUNCH_INITIAL_BALL_DETECTION_TIMEOUT_MS = 1000;

    /** Time allowed for the aimer's commanded servo position to settle. */
    public static final long LAUNCH_AIMER_SETTLE_TIME_MS = 600;

    /** Relative target-speed drop required to confirm that a ball reached the flywheel. */
    public static final double LAUNCH_FLYWHEEL_SPEED_DROP_FRACTION = 0.25;

    /** Maximum time to observe the flywheel speed drop after feeding a ball. */
    public static final long LAUNCH_FLYWHEEL_DROP_TIMEOUT_MS = 3000;

    /** Time to wait after a confirmed shot before retracting the pusher. */
    public static final long LAUNCH_POST_SHOT_DELAY_MS = 2000;

    /** Maximum time to wait for the next detected ball after a shot. */
    public static final long LAUNCH_NEXT_BALL_DETECTION_TIMEOUT_MS = 1200;

    /** Time to leave the pusher extended while gently rejecting an opponent ball. */
    public static final long LAUNCH_OPPONENT_BALL_EJECT_FEED_TIME_MS = 750;

    /** Maximum number of balls fed by one Cross press, including opponent rejects. */
    public static final int LAUNCH_MAXIMUM_BALLS_PER_SEQUENCE = 4;

    /** Servo settling intervals used between feed mechanism motions. */
    public static final long LAUNCH_PUSHER_STAGE_SETTLE_TIME_MS = 250;
    public static final long LAUNCH_STOPPER_OPEN_SETTLE_TIME_MS = 250;
    public static final long LAUNCH_PUSHER_RETRACT_SETTLE_TIME_MS = 250;
    public static final long LAUNCH_STOPPER_CLOSE_SETTLE_TIME_MS = 250;

    /** Maximum time allowed for the flywheel to slow to minimum speed before it is disabled. */
    public static final long LAUNCH_FLYWHEEL_SHUTDOWN_TIMEOUT_MS = 8000;

    /** Relative tolerance used when checking that the flywheel has slowed to minimum speed. */
    public static final double LAUNCH_SHUTDOWN_SPEED_TOLERANCE_FRACTION = 0.10;

    /** Number of coordinates in one robot-center field pose: X, Y, and heading. */
    public static final int FIELD_POSE_COORDINATE_COUNT = 3;

    /** Number of coordinates in one robot-center launch waypoint. */
    public static final int LAUNCH_POSITION_COORDINATE_COUNT = FIELD_POSE_COORDINATE_COUNT;

    /** NaN marks a launch waypoint that still needs to be configured. */
    public static final double LAUNCH_POSITION_UNCONFIGURED = Double.NaN;

    /**
     * Blue launch poses ordered as two alternatives for the initial Hive state,
     * followed by two alternatives after the first confirmed Hive tip.
     * Each entry is {X cm, Y cm, heading degrees}; tune these on the field.
     */
    public static final double[][] BLUE_LAUNCH_POSITIONS = {
            {149.9, 138.6, -142.3},
            {-89.9, 138.6, -37.7},
            {149.9, -138.6, 142.3},
            {-89.9, -138.6, 37.7}
    };

    /**
     * Red poses reflect Blue poses across the field Y-axis, using the Red
     * alliance's HIVE-state ordering: Blue indices 2, 3, 0, 1 respectively.
     */
    public static final double[][] RED_LAUNCH_POSITIONS = {
            {-149.9, -138.6, 37.7},
            {89.9, -138.6, 142.3},
            {-149.9, 138.6, -37.7},
            {89.9, 138.6, -142.3}
    };

    // =========================================================================
    // Emergency Stop (E-Stop) & Auto E-Stop Constants
    // =========================================================================

    /** Both triggers must exceed this value (0.0 to 1.0) to trigger global E-Stop. */
    public static final double ESTOP_TRIGGER_THRESHOLD = 0.85;

    /** Duration (ms) both triggers must be held simultaneously to trigger E-Stop. */
    public static final long ESTOP_TRIGGER_HOLD_MS = 150;

    /** Duration (ms) BACK button must be held to clear/reset E-Stop. */
    public static final long ESTOP_RESET_HOLD_MS = 500;

    /** Master switch for automatic FlyWheel E-Stop on critical faults. */
    public static final boolean AUTO_ESTOP_FLYWHEEL_ENABLED = true;

    /** Auto E-Stop FlyWheel when motor stall is detected. */
    public static final boolean AUTO_ESTOP_FLYWHEEL_ON_STALL = true;

    /** Auto E-Stop FlyWheel when encoder fault is detected (prevents PID runaway). */
    public static final boolean AUTO_ESTOP_FLYWHEEL_ON_ENCODER_FAULT = true;

    /** Auto E-Stop FlyWheel when overcurrent is detected (DcMotorEx). */
    public static final boolean AUTO_ESTOP_FLYWHEEL_ON_OVERCURRENT = true;

    /** Auto E-Stop FlyWheel when overspeed is detected (prevents flywheel damage). */
    public static final boolean AUTO_ESTOP_FLYWHEEL_ON_OVERSPEED = true;

    /** Master switch for automatic Intake E-Stop on critical faults. */
    public static final boolean AUTO_ESTOP_INTAKE_ENABLED = true;

    /** Auto E-Stop Intake when jam recovery (reverse + super retry) fails. */
    public static final boolean AUTO_ESTOP_INTAKE_ON_JAM_FAIL = true;

    /** Auto E-Stop Intake when encoder fault is detected. */
    public static final boolean AUTO_ESTOP_INTAKE_ON_ENCODER_FAULT = true;

    /** Auto E-Stop Intake when overcurrent is detected (DcMotorEx). */
    public static final boolean AUTO_ESTOP_INTAKE_ON_OVERCURRENT = true;

    /** Auto E-Stop DriveTrain when sustained overcurrent is detected (DcMotorEx). */
    public static final boolean AUTO_ESTOP_DRIVETRAIN_ON_OVERCURRENT = true;

    /** Auto E-Stop DriveTrain on wheel stall (keep false during matches for pushing/defense). */
    public static final boolean AUTO_ESTOP_DRIVETRAIN_ON_STALL = false;

    // Field poses are robot-center {X cm, Y cm, heading degrees}; +X points to Blue, +Y to the far wall, CCW is positive.
    public static final double INCHES_TO_CM = 2.54;
    public static final double FIELD_LENGTH_CM = 144.0 * INCHES_TO_CM;
    public static final double FIELD_WIDTH_CM = 144.0 * INCHES_TO_CM;
    public static final double HALF_FIELD_LENGTH_CM = FIELD_LENGTH_CM / 2.0;
    public static final double HALF_FIELD_WIDTH_CM = FIELD_WIDTH_CM / 2.0;
    public static final double OBSTACLE_CLEARANCE_CM = 4.0 * INCHES_TO_CM;
    public static final double VIRTUAL_WALL_CLEARANCE_CM = OBSTACLE_CLEARANCE_CM;
    public static final double START_WALL_CLEARANCE_CM = 0.0;
    public static final double FIELD_EDGE_TOLERANCE_CM = 0.01;
    public static final double AUTO_START_DEPARTURE_DISTANCE_CM = 25.0;

    public static final double[] FIELD_CENTER = {0.0, 0.0, 0.0};

    // Team-selected starts based on distinct legal wall locations in manual Figure 11-1.
    public static final double[] BLUE_START_POS_1 = {
            HALF_FIELD_LENGTH_CM - ROBOT_HALF_LENGTH_CM - START_WALL_CLEARANCE_CM,
            48.0 * INCHES_TO_CM,
            180.0
    };
    public static final double[] BLUE_START_POS_2 = {
            HALF_FIELD_LENGTH_CM - ROBOT_HALF_LENGTH_CM - START_WALL_CLEARANCE_CM,
            0.0,
            180.0
    };
    public static final double[] BLUE_START_POS_3 = {
            90.0,
            HALF_FIELD_WIDTH_CM - ROBOT_HALF_LENGTH_CM - START_WALL_CLEARANCE_CM,
            270.0
    };
    public static final double[] BLUE_START_POS_UNK = BLUE_START_POS_2;

    public static final double[] RED_START_POS_1 = {
            -BLUE_START_POS_1[0], -BLUE_START_POS_1[1], 0.0
    };
    public static final double[] RED_START_POS_2 = {
            -BLUE_START_POS_2[0], -BLUE_START_POS_2[1], 0.0
    };
    public static final double[] RED_START_POS_3 = {
            -BLUE_START_POS_3[0], -BLUE_START_POS_3[1], 90.0
    };
    public static final double[] RED_START_POS_UNK = RED_START_POS_2;

    public static final double[] BLUE_HIVE_CELL_CENTER = {
            12.76 * INCHES_TO_CM, -9.4 * INCHES_TO_CM, 0.0
    };
    public static final double[] RED_HIVE_CELL_CENTER = {
            -BLUE_HIVE_CELL_CENTER[0], -BLUE_HIVE_CELL_CENTER[1], 180.0
    };

    // Keep staging poses outside the buffered footprint of each HIVE support.
    public static final double[] BLUE_HIVE_APPROACH_POSE = {113.3, -83.4, 143.6};
    public static final double[] RED_HIVE_APPROACH_POSE = {-113.3, 83.4, 323.6};

    public static final double[] BLUE_FLOWER_CENTER = {
            HALF_FIELD_LENGTH_CM, 23.2 * INCHES_TO_CM, 0.0
    };
    public static final double[] RED_FLOWER_CENTER = {
            -BLUE_FLOWER_CENTER[0], -BLUE_FLOWER_CENTER[1], 180.0
    };
    public static final double[] BLUE_FLOWER_APPROACH_POSE = {
            BLUE_FLOWER_CENTER[0] - 60.0, BLUE_FLOWER_CENTER[1], 0.0
    };
    public static final double[] RED_FLOWER_APPROACH_POSE = {
            -BLUE_FLOWER_APPROACH_POSE[0],
            -BLUE_FLOWER_APPROACH_POSE[1],
            180.0
    };

    public static final double[] BLUE_GARDEN_CENTER = {
            60.0 * INCHES_TO_CM, HALF_FIELD_WIDTH_CM, 90.0
    };
    public static final double[] RED_GARDEN_CENTER = {
            -BLUE_GARDEN_CENTER[0], -BLUE_GARDEN_CENTER[1], 270.0
    };
    public static final double[] BLUE_GARDEN_APPROACH_POSE = {
            BLUE_GARDEN_CENTER[0],
            60.0 * INCHES_TO_CM,
            90.0
    };
    public static final double[] RED_GARDEN_APPROACH_POSE = {
            -BLUE_GARDEN_APPROACH_POSE[0],
            -BLUE_GARDEN_APPROACH_POSE[1],
            270.0
    };

    /** Robot-center poses with part of each ROBOT inside its alliance LOADING ZONE. */
    public static final double[] BLUE_PARK_POSE = {
            140.0,
            -110.0,
            180.0
    };
    public static final double[] RED_PARK_POSE = {
            -BLUE_PARK_POSE[0],
            -BLUE_PARK_POSE[1],
            0.0
    };

    /**
     * Robot-center poses in the corner next to each alliance's LOADING ZONE,
     * facing toward the opponent's side (used by the TeleOp Cross/A hold reset).
     * Blue: Blue wall (+X) and audience wall (-Y), facing 180° (-X).
     * Red:  Red wall (-X) and far wall (+Y), facing 0° (+X).
     */
    public static final double[] BLUE_PARK_CORNER_RESET_POSE = {
            HALF_FIELD_LENGTH_CM - ROBOT_HALF_LENGTH_CM - START_WALL_CLEARANCE_CM,
            -HALF_FIELD_WIDTH_CM + ROBOT_HALF_WIDTH_CM + START_WALL_CLEARANCE_CM,
            180.0
    };
    public static final double[] RED_PARK_CORNER_RESET_POSE = {
            -BLUE_PARK_CORNER_RESET_POSE[0],
            -BLUE_PARK_CORNER_RESET_POSE[1],
            0.0
    };

    public static final double AUTO_PARK_RETURN_ROUTE_Y_THRESHOLD_CM = 30.0 * INCHES_TO_CM;
    public static final double[] BLUE_PARK_HIVE_CLEARANCE_POSE = {
            45.0 * INCHES_TO_CM, 0.0, 180.0
    };
    public static final double[] RED_PARK_HIVE_CLEARANCE_POSE = {
            -BLUE_PARK_HIVE_CLEARANCE_POSE[0], 0.0, 0.0
    };
    public static final double[] BLUE_PARK_LOADING_LANE_POSE = {
            48.0 * INCHES_TO_CM, -36.0 * INCHES_TO_CM, 180.0
    };
    public static final double[] RED_PARK_LOADING_LANE_POSE = {
            -BLUE_PARK_LOADING_LANE_POSE[0], -BLUE_PARK_LOADING_LANE_POSE[1], 0.0
    };

    public static final double[] BLUE_GARDEN_LOADING_LANE_POSE = {
            48.0 * INCHES_TO_CM, -48.0 * INCHES_TO_CM, 180.0
    };
    public static final double[] RED_GARDEN_LOADING_LANE_POSE = {
            -BLUE_GARDEN_LOADING_LANE_POSE[0],
            -BLUE_GARDEN_LOADING_LANE_POSE[1],
            0.0
    };
    public static final double[] BLUE_GARDEN_HIVE_CLEARANCE_POSE = {
            45.0 * INCHES_TO_CM, 0.0, 90.0
    };
    public static final double[] RED_GARDEN_HIVE_CLEARANCE_POSE = {
            -BLUE_GARDEN_HIVE_CLEARANCE_POSE[0],
            0.0,
            270.0
    };

    public static final double[] AUDIENCE_FLOWER_CENTER = {
            23.2 * INCHES_TO_CM, -HALF_FIELD_WIDTH_CM, 270.0
    };
    public static final double[] FAR_WALL_FLOWER_CENTER = {
            -23.2 * INCHES_TO_CM, HALF_FIELD_WIDTH_CM, 90.0
    };
    public static final double[] AUDIENCE_FLOWER_APPROACH_POSE = {
            AUDIENCE_FLOWER_CENTER[0], AUDIENCE_FLOWER_CENTER[1] + 60.0, 270.0
    };
    public static final double[] FAR_WALL_FLOWER_APPROACH_POSE = {
            FAR_WALL_FLOWER_CENTER[0], FAR_WALL_FLOWER_CENTER[1] - 60.0, 90.0
    };

    public static final double HIVE_FRAME_WIDTH_CM = 49.362580 * INCHES_TO_CM;
    public static final double HIVE_FRAME_BASE_DEPTH_CM = 38.898135 * INCHES_TO_CM;
    /** Radius for each approximate 10.16 cm wide HIVE support capsule. */
    public static final double HIVE_SUPPORT_COLLISION_RADIUS_CM = 2.0 * INCHES_TO_CM;
    public static final double HIVE_SUPPORT_CENTER_X_CM =
            HIVE_FRAME_WIDTH_CM / 2.0 - HIVE_SUPPORT_COLLISION_RADIUS_CM;
    public static final double HIVE_SUPPORT_HALF_LENGTH_CM =
            HIVE_FRAME_BASE_DEPTH_CM / 2.0 - HIVE_SUPPORT_COLLISION_RADIUS_CM;

    public static final double[] OBSTACLE_BLUE_FLOWER = {
            BLUE_FLOWER_CENTER[0], BLUE_FLOWER_CENTER[1], 6.0 * INCHES_TO_CM
    };
    public static final double[] OBSTACLE_RED_FLOWER = {
            RED_FLOWER_CENTER[0], RED_FLOWER_CENTER[1], 6.0 * INCHES_TO_CM
    };
    public static final double[] OBSTACLE_AUDIENCE_FLOWER = {
            AUDIENCE_FLOWER_CENTER[0], AUDIENCE_FLOWER_CENTER[1], 6.0 * INCHES_TO_CM
    };
    public static final double[] OBSTACLE_FAR_WALL_FLOWER = {
            FAR_WALL_FLOWER_CENTER[0], FAR_WALL_FLOWER_CENTER[1], 6.0 * INCHES_TO_CM
    };

    // =========================================================================
    // Odometry Auto-Drive Configuration
    // =========================================================================

    /** Maximum drive speed for auto-drive (0.0 to 1.0). */
    public static final double AUTO_DRIVE_MAX_SPEED = 1.0;

    /** Speed multiplier used by autonomous paths, independent of the driver's precision mode. */
    public static final double AUTO_DRIVE_SPEED_MULTIPLIER = 1.0;

    /** Faster motor ramp for autonomous paths; still bounded by motor power limits. */
    public static final double AUTO_DRIVE_ACCELERATION_RATE = 10.0;

    /** Conservative starting speed estimate; runtime ETA adapts to measured odometry progress. */
    public static final double AUTO_DRIVE_ESTIMATED_SPEED_CM_PER_SECOND = 50.0;

    /** Estimated turn rate used by the initial route ETA. */
    public static final double AUTO_DRIVE_ESTIMATED_TURN_RATE_DEGREES_PER_SECOND = 90.0;

    /** Small startup allowance included in a route ETA for acceleration and control-loop settling. */
    public static final double AUTO_DRIVE_ESTIMATED_STARTUP_SECONDS = 0.5;

    /** Intermediate route points are passed through without requiring a full stop. */
    public static final double AUTO_DRIVE_WAYPOINT_PASS_TOLERANCE_CM = 12.0;

    /** Refresh interval for park and active-route ETA telemetry. */
    public static final long AUTO_DRIVE_ETA_UPDATE_INTERVAL_MS = 1000;

    /** Grid spacing for the obstacle-aware auto-route planner. */
    public static final double AUTO_ROUTE_GRID_SPACING_CM = 5.0;

    /** Maximum route-planner grid steps used to connect start/goal to a grid point. */
    public static final int AUTO_ROUTE_MAX_GRID_CONNECTION_STEPS = 2;

    /** Maximum turn speed for auto-drive (0.0 to 1.0). */
    public static final double AUTO_TURN_MAX_SPEED = 1.0;

    /** Position tolerance for reaching waypoint (centimeters). */
    public static final double AUTO_DRIVE_POS_TOLERANCE_CM = 2.0 * INCHES_TO_CM; // 5.08cm

    /** Heading tolerance for reaching waypoint (degrees). */
    public static final double AUTO_DRIVE_HEADING_TOLERANCE_DEGREES = 3.0;

    /** PID gains for position control (X/Y). */
    public static final double AUTO_DRIVE_POS_KP = 0.04;
    public static final double AUTO_DRIVE_POS_KI = 0.001;
    public static final double AUTO_DRIVE_POS_KD = 0.01;

    /** PID gains for heading control. */
    public static final double AUTO_DRIVE_HEADING_KP = 0.02;
    public static final double AUTO_DRIVE_HEADING_KI = 0.0005;
    public static final double AUTO_DRIVE_HEADING_KD = 0.005;

    /** Maximum time to wait for a waypoint before timeout (ms). */
    public static final long AUTO_DRIVE_WAYPOINT_TIMEOUT_MS = 8000;

    /** Enable starting autonomous parking early enough to meet its runtime deadline. */
    public static final boolean AUTO_PARK_DEADLINE_ENABLED = true;

    /** Autonomous runtime by which the robot should have reached its park target. */
    public static final double AUTO_PARK_DEADLINE_SECONDS = 30.0;

    /** Extra margin added to the autonomous estimated park travel time. */
    public static final double AUTO_PARK_DEADLINE_MARGIN_SECONDS = 10.0;

    /** Enable automatic end-of-match parking in the shared TeleOp. */
    public static final boolean TELEOP_PARK_DEADLINE_ENABLED = true;

    /** TeleOp runtime by which the robot should have reached its park target. */
    public static final double TELEOP_PARK_DEADLINE_SECONDS = 120.0;

    /** Extra margin added to the TeleOp estimated park travel time. */
    public static final double TELEOP_PARK_DEADLINE_MARGIN_SECONDS = 10.0;

    /** Integral clamp for auto-drive X/Y position controllers. */
    public static final double AUTO_DRIVE_POSITION_INTEGRAL_LIMIT = 0.5;

    /** Integral clamp for the auto-drive heading controller. */
    public static final double AUTO_DRIVE_HEADING_INTEGRAL_LIMIT = 0.3;

    /** Motor power above which auto-drive checks for odometry faults. */
    public static final double AUTO_DRIVE_ODOMETRY_FAULT_POWER_THRESHOLD = 0.15;

    /** Minimum position change that counts as movement during auto-drive (centimeters). */
    public static final double AUTO_DRIVE_ODOMETRY_FAULT_MINIMUM_MOVEMENT_CM = 0.1 * INCHES_TO_CM;

    public static final double AUTO_DRIVE_ODOMETRY_FAULT_MINIMUM_HEADING_CHANGE_DEGREES = 1.0;

    /** Minimum speed to consider robot "moving" for fault detection (ticks/sec). */
    public static final double AUTO_DRIVE_MIN_MOVE_SPEED = 50.0;

    /** Time with no odometry change while motors powered before fault (ms). */
    public static final long AUTO_DRIVE_ODOMETRY_FAULT_TIMEOUT_MS = 1000;

    /** Position-hold deadband for translation (centimeters). */
    public static final double POSITION_HOLD_DEADBAND_CM = 1.5;

    /** Proportional translation stiffness (power per centimeter of displacement). */
    public static final double POSITION_HOLD_KP = 0.035;

    /** Velocity damping for position hold (power per centimeter/second). */
    public static final double POSITION_HOLD_KD = 0.003;

    /** Maximum translation power used to resist a disturbance. */
    public static final double POSITION_HOLD_MAX_POWER = 0.45;

    /** Proportional heading stiffness (turn power per degree). */
    public static final double POSITION_HOLD_HEADING_KP = 0.025;

    /** Heading-rate damping for position hold (turn power per degree/second). */
    public static final double POSITION_HOLD_HEADING_KD = 0.0015;

    /** Maximum turn power used to resist a heading disturbance. */
    public static final double POSITION_HOLD_MAX_TURN = 0.35;

    /** Displacement at which position hold increases stiffness to resist a push. */
    public static final double POSITION_HOLD_PUSH_THRESHOLD_CM = 5.0;

    /** Minimum control-loop interval used to bound position-hold derivative calculations. */
    public static final double POSITION_HOLD_MIN_DELTA_TIME_SECONDS = 0.005;
}
