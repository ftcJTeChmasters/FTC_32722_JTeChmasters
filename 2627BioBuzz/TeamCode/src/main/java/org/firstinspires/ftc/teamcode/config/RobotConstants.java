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

    /** Set to {@code true} once the four mecanum drive motors are installed and configured. */
    public static final boolean MECANUM_DRIVE_INSTALLED = true;

    /** Set to {@code true} once the two odometry pods and Control Hub IMU are installed and configured. */
    public static final boolean ODOMETRY_INSTALLED = true;

    /**
     * Whether the 4 mecanum drive motors have their own encoder cables plugged in.
     * Set to {@code false} if encoder ports are used for odometry pods or drive
     * motors run without encoders (prevents false encoder faults on drive motors).
     */
    public static final boolean MECANUM_MOTORS_HAVE_ENCODERS = false;

    // =========================================================================
    // Telemetry / Dashboard / Driver Station Viewer
    // =========================================================================

    /** Master switch to disable ALL TelemetryServer streaming (laptop dashboard). */
    public static final boolean DISABLE_TELEMETRY = false;

    /** Telemetry server port. */
    public static final int TELEMETRY_SERVER_PORT = 8000;

    /** Driver Station telemetry transmission interval in milliseconds. */
    public static final int DS_TELEMETRY_INTERVAL_MS = 50;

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

    // Mecanum motor direction flags (flip if a wheel spins backward for positive power)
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

    /** Default target speed for the flywheel (encoder ticks per second). */
    public static final double FLYWHEEL_DEFAULT_TARGET_SPEED = FLYWHEEL_SMALL_BALL_TARGET_SPEED;

    /** Overspeed threshold as a fraction above the target speed (e.g., 0.5 = 50%). */
    public static final double FLYWHEEL_OVERSPEED_THRESHOLD_FRACTION = 0.15;

    /** Time (ms) the flywheel may remain above the overspeed threshold before Auto E-Stop. */
    public static final long FLYWHEEL_OVERSPEED_TIMEOUT_MS = 1000;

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
    public static final int COLOR_RED_HUE_MAX_1 = 20;
    public static final int COLOR_RED_HUE_MIN_2 = 340;
    public static final int COLOR_RED_HUE_MAX_2 = 360;

    /** Color sensor HSV hue range for YELLOW balls (small) - approximate center 60. */
    public static final int COLOR_YELLOW_HUE_MIN = 40;
    public static final int COLOR_YELLOW_HUE_MAX = 80;

    /** Minimum color sensor saturation to consider a valid color reading. */
    public static final double COLOR_MIN_SATURATION = 0.2;

    /** Minimum color sensor value (brightness) to consider a valid color reading. */
    public static final double COLOR_MIN_VALUE = 0.2;

    /** Number of components in one HSV color-model sample. */
    public static final int COLOR_MODEL_COMPONENT_COUNT = 3;

    /** Position tolerance for considering the aimer settled at a ball-size target. */
    public static final double AIMER_POSITION_TOLERANCE = 0.05;

    /** Team color: true = BLUE alliance, false = RED alliance. Set via gamepad, not code. */
    public static boolean TEAM_COLOR_BLUE = true;

    // =========================================================================
    // Ball Launch Sequence Configuration
    // =========================================================================

    /** Neutral placeholders; calibrate these values for the physical servos before use. */
    public static final double SERVO_POSITION_MINIMUM = 0.0;
    public static final double SERVO_POSITION_MAXIMUM = 1.0;
    public static final double BALL_PUSHER_START_POSITION = 0.5;
    public static final double BALL_PUSHER_STAGE_POSITION = 0.5;
    public static final double BALL_PUSHER_FULL_POSITION = 0.5;
    public static final double EARLY_STOPPER_CLOSED_POSITION = 0.5;
    public static final double EARLY_STOPPER_OPEN_POSITION = 0.5;

    /** Minimum flywheel speed used during initial detection and final spin-down, in encoder ticks per second. */
    public static final double LAUNCH_MINIMUM_FLYWHEEL_SPEED_TICKS_PER_SECOND = 50.0;

    /** Maximum relative flywheel speed error accepted before a shot. */
    public static final double LAUNCH_FLYWHEEL_READY_TOLERANCE_FRACTION = 0.05;

    /** Maximum time allowed for the flywheel and aimer to reach their pre-shot targets. */
    public static final long LAUNCH_FLYWHEEL_READY_TIMEOUT_MS = 8000;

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

    /** Number of balls fired by one Cross press at most. */
    public static final int LAUNCH_MAXIMUM_SHOTS_PER_SEQUENCE = 4;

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

    /** Blue alliance robot-center launch poses: four {X cm, Y cm, heading degrees} entries to configure. */
    public static final double[][] BLUE_LAUNCH_POSITIONS = {
            {LAUNCH_POSITION_UNCONFIGURED, LAUNCH_POSITION_UNCONFIGURED, LAUNCH_POSITION_UNCONFIGURED},
            {LAUNCH_POSITION_UNCONFIGURED, LAUNCH_POSITION_UNCONFIGURED, LAUNCH_POSITION_UNCONFIGURED},
            {LAUNCH_POSITION_UNCONFIGURED, LAUNCH_POSITION_UNCONFIGURED, LAUNCH_POSITION_UNCONFIGURED},
            {LAUNCH_POSITION_UNCONFIGURED, LAUNCH_POSITION_UNCONFIGURED, LAUNCH_POSITION_UNCONFIGURED}
    };

    /** Red alliance robot-center launch poses: four {X cm, Y cm, heading degrees} entries to configure. */
    public static final double[][] RED_LAUNCH_POSITIONS = {
            {LAUNCH_POSITION_UNCONFIGURED, LAUNCH_POSITION_UNCONFIGURED, LAUNCH_POSITION_UNCONFIGURED},
            {LAUNCH_POSITION_UNCONFIGURED, LAUNCH_POSITION_UNCONFIGURED, LAUNCH_POSITION_UNCONFIGURED},
            {LAUNCH_POSITION_UNCONFIGURED, LAUNCH_POSITION_UNCONFIGURED, LAUNCH_POSITION_UNCONFIGURED},
            {LAUNCH_POSITION_UNCONFIGURED, LAUNCH_POSITION_UNCONFIGURED, LAUNCH_POSITION_UNCONFIGURED}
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

    // =========================================================================
    // Field Dimensions & Obstacles (FTC 2026-27 BIOBUZZ Official Field)
    // =========================================================================
    // Field coordinate system (centimeters) - per FTC standard:
    //   Origin (0,0) = Center of field (where 4 center tiles meet)
    //   +X = Toward Blue alliance wall
    //   +Y = Toward far wall (away from audience)
    //   Heading: 0° = +X (toward Blue), CCW positive
    //   Robot poses (X, Y) mark the center of the robot, not an edge or corner
    //   Tile grid: Columns A-F run Red→Blue, Rows 1-6 run far wall→audience
    //   Each tile = 60.96cm × 60.96cm (24" × 24"), field = 365.76cm × 365.76cm (144" × 144") inside perimeter walls
    //   Loading zone = approximately 58.42cm wide × 27.94cm deep (23" × 11")
    //   Field dimensions and loading-zone size follow the official 2026-27 BIOBUZZ Competition Manual, Sections 9.2-9.3

    /** Inches to centimeters conversion factor. */
    public static final double INCHES_TO_CM = 2.54;

    /** Field total width (Y-axis) in centimeters - inside perimeter walls. */
    public static final double FIELD_WIDTH_CM = 144.0 * INCHES_TO_CM; // 365.76cm (12ft)

    /** Field total length (X-axis) in centimeters - inside perimeter walls. */
    public static final double FIELD_LENGTH_CM = 144.0 * INCHES_TO_CM; // 365.76cm (12ft)

    /** Field perimeter wall height (centimeters) above tiles. */
    public static final double FIELD_WALL_HEIGHT_CM = 11.7 * INCHES_TO_CM; // 29.718cm

    /** Extra path-planning clearance from the inside field boundary (centimeters). */
    public static final double FIELD_WALL_BUFFER_CM = 6.0 * INCHES_TO_CM; // 15.24cm

    /** Loading-zone width along the field Y axis (centimeters), per the BIOBUZZ manual. */
    public static final double LOADING_ZONE_WIDTH_CM = 23.0 * INCHES_TO_CM;

    /** Loading-zone depth from the field wall (centimeters), per the BIOBUZZ manual. */
    public static final double LOADING_ZONE_DEPTH_CM = 11.0 * INCHES_TO_CM;

    /** Robot width across its sides (centimeters). */
    public static final double ROBOT_WIDTH_CM = 44.0;

    /** Robot length from front to back (centimeters). */
    public static final double ROBOT_LENGTH_CM = 42.0;

    /** Half-width across the robot sides (centimeters). */
    public static final double ROBOT_HALF_WIDTH_CM = ROBOT_WIDTH_CM / 2.0;

    /** Half-length from the robot center to its front or back (centimeters). */
    public static final double ROBOT_HALF_LENGTH_CM = ROBOT_LENGTH_CM / 2.0;

    /**
     * Circumscribed radius of the robot footprint, for conservative collision checks
     * that treat the robot as a circle centered at its pose.
     */
    public static final double ROBOT_COLLISION_RADIUS_CM = Math.sqrt(
            ROBOT_HALF_WIDTH_CM * ROBOT_HALF_WIDTH_CM
                    + ROBOT_HALF_LENGTH_CM * ROBOT_HALF_LENGTH_CM
    );

    /** Additional clearance around obstacles (centimeters). */
    public static final double OBSTACLE_CLEARANCE_CM = 4.0 * INCHES_TO_CM; // 10.16cm

    /** Tile size in centimeters. */
    public static final double TILE_SIZE_CM = 24.0 * INCHES_TO_CM; // 60.96cm

    /** Half field dimensions (center to wall) in centimeters. */
    public static final double HALF_FIELD_LENGTH_CM = FIELD_LENGTH_CM / 2.0; // 182.88cm (72")
    public static final double HALF_FIELD_WIDTH_CM = FIELD_WIDTH_CM / 2.0; // 182.88cm (72")

    /** Alliance start poses for autonomous and alliance-specific TeleOp (robot-center X, Y in centimeters, heading in degrees).
     *  These are the key named positions that can be easily called.
     *  Format: {x, y, heading} where heading=0 is +X (toward Blue alliance).
     *
     *  BIOBUZZ loading zones are approximately 23" wide × 11" deep and centered on Tile F2 (Blue)
     *  at Y=-36" or Tile A5 (Red) at Y=+36". Their Y extents are -47.5" to -24.5" (Blue) and
     *  +24.5" to +47.5" (Red). Robot poses identify the robot center; edge poses are inset by
     *  half the robot width.
     */

    // Blue Alliance start poses, expressed at the robot center.
    /** Blue - Start Position 1: robot center inset from the loading-zone left edge. */
    public static final double[] BLUE_START_POS_1 = {
            HALF_FIELD_LENGTH_CM + ROBOT_HALF_LENGTH_CM,
            -36.0 * INCHES_TO_CM - LOADING_ZONE_WIDTH_CM / 2.0 + ROBOT_HALF_WIDTH_CM,
            0.0
    };

    /** Blue - Start Position 2: robot center at the middle of the loading zone. */
    public static final double[] BLUE_START_POS_2 = {
            HALF_FIELD_LENGTH_CM + ROBOT_HALF_LENGTH_CM,
            -36.0 * INCHES_TO_CM,
            0.0
    };

    /** Blue - Start Position 3: robot center inset from the loading-zone right edge. */
    public static final double[] BLUE_START_POS_3 = {
            HALF_FIELD_LENGTH_CM + ROBOT_HALF_LENGTH_CM,
            -36.0 * INCHES_TO_CM + LOADING_ZONE_WIDTH_CM / 2.0 - ROBOT_HALF_WIDTH_CM,
            0.0
    };

    /** Blue - Start Position Unknown: Generic safe start in loading zone center. */
    public static final double[] BLUE_START_POS_UNK = {
            HALF_FIELD_LENGTH_CM + ROBOT_HALF_LENGTH_CM,
            -36.0 * INCHES_TO_CM,
            0.0
    };

    // Red Alliance start poses, expressed at the robot center.
    /** Red - Start Position 1: robot center inset from the loading-zone left edge. */
    public static final double[] RED_START_POS_1 = {
            -HALF_FIELD_LENGTH_CM - ROBOT_HALF_LENGTH_CM,
            36.0 * INCHES_TO_CM - LOADING_ZONE_WIDTH_CM / 2.0 + ROBOT_HALF_WIDTH_CM,
            180.0
    };

    /** Red - Start Position 2: robot center at the middle of the loading zone. */
    public static final double[] RED_START_POS_2 = {
            -HALF_FIELD_LENGTH_CM - ROBOT_HALF_LENGTH_CM,
            36.0 * INCHES_TO_CM,
            180.0
    };

    /** Red - Start Position 3: robot center inset from the loading-zone right edge. */
    public static final double[] RED_START_POS_3 = {
            -HALF_FIELD_LENGTH_CM - ROBOT_HALF_LENGTH_CM,
            36.0 * INCHES_TO_CM + LOADING_ZONE_WIDTH_CM / 2.0 - ROBOT_HALF_WIDTH_CM,
            180.0
    };

    /** Red - Start Position Unknown: Generic safe start in loading zone center. */
    public static final double[] RED_START_POS_UNK = {
            -HALF_FIELD_LENGTH_CM - ROBOT_HALF_LENGTH_CM,
            36.0 * INCHES_TO_CM,
            180.0
    };

    // Key field waypoints (easily callable) - BIOBUZZ field elements - CENTIMETERS
    /** Field center (origin). */
    public static final double[] FIELD_CENTER = {0.0, 0.0, 0.0};

    /** Robot-center target at the midpoint of the blue wall, inset by half the robot length. */
    public static final double[] BLUE_WALL_CENTER = {
            72.0 * INCHES_TO_CM - ROBOT_HALF_LENGTH_CM,
            0.0,
            0.0
    };

    /** Robot-center target at the midpoint of the red wall, inset by half the robot length. */
    public static final double[] RED_WALL_CENTER = {
            -72.0 * INCHES_TO_CM + ROBOT_HALF_LENGTH_CM,
            0.0,
            180.0
    };

    /** Blue garden (far wall, right corner from blue perspective = Tile F6, X=+60", Y=+72"). */
    public static final double[] BLUE_GARDEN = {60.0 * INCHES_TO_CM, 72.0 * INCHES_TO_CM, 90.0};

    /** Red garden (far wall, left corner from red perspective = Tile A1, X=-60", Y=-72"). */
    public static final double[] RED_GARDEN = {-60.0 * INCHES_TO_CM, -72.0 * INCHES_TO_CM, 270.0};

    // Hive frame positions (from official CAD: pivots at X=±12.76", Z=0; cells at Z=±9.4")
    // AndyMark: pivots 25.5" apart, cells 18.8" apart center-to-center on each hive
    /** Hive frame center (midpoint between two hive pivots). */
    public static final double[] HIVE_CENTER = {0.0, 0.0, 0.0};

    /** Blue hive cell (audience side / -Y, starts up with blue nectar). Pivot at X=+12.76", cell at Y=-9.4". */
    public static final double[] BLUE_HIVE_CELL = {12.76 * INCHES_TO_CM, -9.4 * INCHES_TO_CM, 0.0};

    /** Red hive cell (far side / +Y, starts up with red nectar). Pivot at X=-12.74", cell at Y=+9.4". */
    public static final double[] RED_HIVE_CELL = {-12.74 * INCHES_TO_CM, 9.4 * INCHES_TO_CM, 180.0};

    // Flower positions (at wall corners per official field CAD, inset ~4" from corners)
    // Field half-size = 72" (182.88cm), flowers at wall boundaries with ~23.2" (58.9cm) offset from center
    /** Blue flower (on Blue alliance wall, audience side - Tile F4/F3 boundary, X=+72", Y=-23.2"). */
    public static final double[] BLUE_FLOWER = {72.0 * INCHES_TO_CM, -23.2 * INCHES_TO_CM, 0.0};

    /** Red flower (on Red alliance wall, far side - Tile A3/A4 boundary, X=-72", Y=+23.2"). */
    public static final double[] RED_FLOWER = {-72.0 * INCHES_TO_CM, 23.2 * INCHES_TO_CM, 180.0};

    /** Audience wall flower (audience wall, blue side - Tile D6/C6 boundary, X=+23.2", Y=-72"). */
    public static final double[] AUDIENCE_FLOWER = {23.2 * INCHES_TO_CM, -72.0 * INCHES_TO_CM, 90.0};

    /** Far wall flower (far wall, red side - Tile C1/D1 boundary, X=-23.2", Y=+72"). */
    public static final double[] FAR_WALL_FLOWER = {-23.2 * INCHES_TO_CM, 72.0 * INCHES_TO_CM, 270.0};

    // Robot-center targets in the loading zones. The physical zone center is 5.5" outside
    // the field wall; these poses keep the robot's back edge clear of the wall.
    // Blue zone: X=+72" to +83", Y centered at -36" (Tile F2).
    /** Blue loading-zone robot-center target, with the robot footprint clear of the field wall. */
    public static final double[] BLUE_LOADING_ZONE = {
            HALF_FIELD_LENGTH_CM + ROBOT_HALF_LENGTH_CM,
            -36.0 * INCHES_TO_CM,
            0.0
    };

    // Red zone: X=-72" to -83", Y centered at +36" (Tile A5).
    /** Red loading-zone robot-center target, with the robot footprint clear of the field wall. */
    public static final double[] RED_LOADING_ZONE = {
            -HALF_FIELD_LENGTH_CM - ROBOT_HALF_LENGTH_CM,
            36.0 * INCHES_TO_CM,
            180.0
    };

    // Obstacle definitions (static field elements) - Each: {centerX, centerY, radius} - CENTIMETERS
    // Hive frame: from CAD, spans X≈-12.7" to +12.7", Y≈-25.1" to +25.1" (footprint ~125cm×125cm)
    /** Hive frame obstacle (center of field, footprint ~125cm×125cm, radius ~65cm). */
    public static final double[] OBSTACLE_HIVE = {0.0, 0.0, 65.0 * INCHES_TO_CM};

    /** Blue garden obstacle (Tile F6, 58.42cm×5.08cm, center X=+60", Y=+72"). */
    public static final double[] OBSTACLE_BLUE_GARDEN = {60.0 * INCHES_TO_CM, 72.0 * INCHES_TO_CM, 12.0 * INCHES_TO_CM};

    /** Red garden obstacle (Tile A1, 58.42cm×5.08cm, center X=-60", Y=-72"). */
    public static final double[] OBSTACLE_RED_GARDEN = {-60.0 * INCHES_TO_CM, -72.0 * INCHES_TO_CM, 12.0 * INCHES_TO_CM};

    /** Blue flower obstacle (X=+72", Y=-23.2"). */
    public static final double[] OBSTACLE_BLUE_FLOWER = {72.0 * INCHES_TO_CM, -23.2 * INCHES_TO_CM, 6.0 * INCHES_TO_CM};

    /** Red flower obstacle (X=-72", Y=+23.2"). */
    public static final double[] OBSTACLE_RED_FLOWER = {-72.0 * INCHES_TO_CM, 23.2 * INCHES_TO_CM, 6.0 * INCHES_TO_CM};

    /** Audience flower obstacle (X=+23.2", Y=-72"). */
    public static final double[] OBSTACLE_AUDIENCE_FLOWER = {23.2 * INCHES_TO_CM, -72.0 * INCHES_TO_CM, 6.0 * INCHES_TO_CM};

    /** Far wall flower obstacle (X=-23.2", Y=+72"). */
    public static final double[] OBSTACLE_FAR_WALL_FLOWER = {-23.2 * INCHES_TO_CM, 72.0 * INCHES_TO_CM, 6.0 * INCHES_TO_CM};

    /** Field perimeter walls (treated as boundaries, not circular obstacles). */
    // Wall boundaries handled separately in checkPathObstacle with FIELD_WALL_BUFFER_CM

    // =========================================================================
    // Odometry Auto-Drive Configuration
    // =========================================================================

    /** Maximum drive speed for auto-drive (0.0 to 1.0). */
    public static final double AUTO_DRIVE_MAX_SPEED = 0.7;

    /** Maximum turn speed for auto-drive (0.0 to 1.0). */
    public static final double AUTO_TURN_MAX_SPEED = 0.5;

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

    /** Integral clamp for auto-drive X/Y position controllers. */
    public static final double AUTO_DRIVE_POSITION_INTEGRAL_LIMIT = 0.5;

    /** Integral clamp for the auto-drive heading controller. */
    public static final double AUTO_DRIVE_HEADING_INTEGRAL_LIMIT = 0.3;

    /** Motor power above which auto-drive checks for odometry faults. */
    public static final double AUTO_DRIVE_ODOMETRY_FAULT_POWER_THRESHOLD = 0.15;

    /** Minimum position change that counts as movement during auto-drive (centimeters). */
    public static final double AUTO_DRIVE_ODOMETRY_FAULT_MINIMUM_MOVEMENT_CM = 0.1 * INCHES_TO_CM;

    /** Minimum speed to consider robot "moving" for fault detection (ticks/sec). */
    public static final double AUTO_DRIVE_MIN_MOVE_SPEED = 50.0;

    /** Time with no odometry change while motors powered before fault (ms). */
    public static final long AUTO_DRIVE_ODOMETRY_FAULT_TIMEOUT_MS = 1000;
}
