package org.firstinspires.ftc.teamcode.robot.debug;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.config.RobotConstants;
import org.firstinspires.ftc.teamcode.robot.odometry.TwoWheelOdometry;
import org.firstinspires.ftc.teamcode.robot.subsystems.Aimer;
import org.firstinspires.ftc.teamcode.robot.subsystems.DriveTrain;
import org.firstinspires.ftc.teamcode.robot.subsystems.FlyWheel;
import org.firstinspires.ftc.teamcode.robot.subsystems.Intake;
import org.firstinspires.ftc.teamcode.util.EmergencyStop;
import org.firstinspires.ftc.teamcode.util.MotorError;
import org.firstinspires.ftc.teamcode.util.MotorErrorTracker;

import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * Formatted, color-coded telemetry viewer for the FTC Driver Station screen.
 * <p>
 * Renders robot state, Emergency Stop / Auto E-Stop banners, battery voltage,
 * motor error alerts (from {@link MotorErrorTracker}), drivetrain/odometry pose,
 * flywheel velocity, and intake state directly on the Driver Station using HTML.
 */
public class DriverStationTelemetry {

    private static final String COLOR_BRAND = "#38BDF8";
    private static final String COLOR_OK = "#22C55E";
    private static final String COLOR_WARN = "#FACC15";
    private static final String COLOR_ERROR = "#EF4444";
    private static final String COLOR_MUTED = "#94A3B8";
    private static final String COLOR_DRIVE = "#A78BFA";
    private static final String COLOR_FLYWHEEL = "#FB923C";
    private static final String COLOR_INTAKE = "#34D399";
    private static final String COLOR_CHASSIS = "#E2E8F0";
    private static final String COLOR_SENSOR = "#D97706";
    private static final String COLOR_AIMER = "#A855F7";

    private static final double PERCENT_SCALE = 100.0;
    private static final int SECONDS_PER_MINUTE = 60;
    private final Telemetry telemetry;
    private final String opModeName;
    private final Map<String, String> extras = new LinkedHashMap<>();

    private String robotState = "WAITING";
    private String currentTask = "";

    public DriverStationTelemetry(Telemetry telemetry, String opModeName) {
        this.telemetry = telemetry;
        this.opModeName = opModeName == null ? "OpMode" : opModeName;
        configureTelemetry();
    }

    private void configureTelemetry() {
        telemetry.setMsTransmissionInterval(RobotConstants.DS_TELEMETRY_INTERVAL_MS);
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.HTML);
    }

    public void setRobotState(String state) {
        this.robotState = state == null ? "WAITING" : state;
    }

    public void setCurrentTask(String task) {
        this.currentTask = task == null ? "" : task;
    }

    public void setExtra(String key, Object value) {
        if (key == null) return;
        if (value == null) {
            extras.remove(key);
        } else {
            extras.put(key, String.valueOf(value));
        }
    }

    public void clearExtras() {
        extras.clear();
    }

    /**
     * Builds and pushes the full Driver Station dashboard frame.
     * Top section: framed "INFO ROBOT" box.
     * Bottom section: side-by-side Top-Down & Side View robot diagrams.
     */
    public void render(
            double runtimeSeconds,
            double batteryVoltage,
            DriveTrain driveTrain,
            FlyWheel flyWheel,
            Intake intake,
            Aimer aimer
    ) {
        // 0. Emergency Stop Banner (highest visibility when active)
        renderEmergencyStops();

        // 1. INFO ROBOT framed top section
        telemetry.addLine("<small><tt><font color=\"" + COLOR_MUTED + "\"><b>"
                + "┌─&nbsp;INFO&nbsp;ROBOT&nbsp;───────────────────────┐"
                + "</b></font></tt></small>");

        String stateColor = getStateColor(robotState);
        addInfoLine(String.format(
                Locale.US,
                "<b><font color=\"%s\">BioBuzz 32722</font></b>  |  <b>%s</b>  |  <font color=\"%s\"><b>%s</b></font>",
                COLOR_BRAND,
                escapeHtml(opModeName),
                stateColor,
                escapeHtml(robotState)
        ));

        String batteryColor = getBatteryColor(batteryVoltage);
        String batteryText = batteryVoltage > 0
                ? String.format(Locale.US, "%.2fV", batteryVoltage)
                : "--V";
        String driveModeLabel = driveTrain == null ? "Unavailable" : "Mecanum";
        if (driveTrain != null && driveTrain.getOdometry() != null) {
            driveModeLabel += "+Odo";
        }

        addInfoLine(String.format(
                Locale.US,
                "Bat: <font color=\"%s\"><b>%s</b></font>  |  Time: <b>%s</b>  |  Drive: <b>%s</b>",
                batteryColor,
                batteryText,
                formatRuntime(runtimeSeconds),
                driveModeLabel
        ));

        if (!currentTask.isEmpty()) {
            addInfoLine(String.format(
                    Locale.US,
                    "<font color=\"%s\">Task:</font> <b>%s</b>",
                    COLOR_MUTED,
                    escapeHtml(currentTask)
            ));
        }

        // Motor Errors summary
        renderMotorErrors();

        // Subsystem telemetry
        renderDriveTrain(driveTrain);
        renderFlyWheel(flyWheel);
        renderIntake(intake);
        renderAimer(aimer);

        // OpMode-specific extras
        if (!extras.isEmpty()) {
            StringBuilder extraLine = new StringBuilder();
            extraLine.append("<b><font color=\"").append(COLOR_WARN).append("\">▸ Info</font></b>");
            for (Map.Entry<String, String> entry : extras.entrySet()) {
                extraLine.append("  |  ")
                        .append(escapeHtml(entry.getKey()))
                        .append(": <b>")
                        .append(escapeHtml(entry.getValue()))
                        .append("</b>");
            }
            addInfoLine(extraLine.toString());
        }

        telemetry.addLine("<small><tt><font color=\"" + COLOR_MUTED + "\"><b>"
                + "└────────────────────────────────────┘"
                + "</b></font></tt></small>");

        // 2. Robot Diagram (Top-Down on left, Side View on right)
        renderRobotDiagram(driveTrain, flyWheel, intake, aimer);

        telemetry.update();
    }

    private void addInfoLine(String htmlContent) {
        telemetry.addLine("<font color=\"" + COLOR_MUTED + "\">│</font> " + htmlContent);
    }

    private void renderEmergencyStops() {
        EmergencyStop emergencyStop = EmergencyStop.getInstance();
        if (!emergencyStop.hasAnyStop()) {
            return;
        }

        if (emergencyStop.isGlobalEStopped()) {
            telemetry.addLine(String.format(
                    Locale.US,
                    "<font color=\"%s\"><b> ▒████ GLOBAL E-STOP ████▒:</b> %s</font>",
                    COLOR_ERROR,
                    escapeHtml(emergencyStop.getGlobalReason())
            ));
        }

        Map<String, String> subsystemStops = emergencyStop.getActiveSubsystemEStops();
        for (Map.Entry<String, String> entry : subsystemStops.entrySet()) {
            telemetry.addLine(String.format(
                    Locale.US,
                    "<font color=\"%s\"><b> ▒████ AUTO E-STOP ████▒ [%s]:</b></font> %s",
                    COLOR_ERROR,
                    escapeHtml(entry.getKey()),
                    escapeHtml(entry.getValue())
            ));
        }

        double resetProgress = emergencyStop.getResetHoldProgress();
        if (resetProgress > 0.0) {
            int pct = (int) Math.round(resetProgress * PERCENT_SCALE);
            telemetry.addLine(String.format(
                    Locale.US,
                    "<font color=\"%s\"><b>Resetting E-Stop... %d%%</b></font>",
                    COLOR_WARN,
                    pct
            ));
        } else {
            telemetry.addLine(String.format(
                    Locale.US,
                    "<font color=\"%s\">Hold BACK (0.5s) to clear all E-Stops</font>",
                    COLOR_WARN
            ));
        }
    }

    private void renderMotorErrors() {
        MotorErrorTracker tracker = MotorErrorTracker.getInstance();
        List<MotorError.MotorErrorReport> activeErrors = tracker.getActiveErrors();

        if (activeErrors.isEmpty()) {
            addInfoLine(String.format(
                    Locale.US,
                    "<font color=\"%s\"><b>✓ Motors:</b> ALL OK</font> <font color=\"%s\">(%d monitored)</font>",
                    COLOR_OK,
                    COLOR_MUTED,
                    tracker.getMonitoredMotorCount()
            ));
            return;
        }

        String headerColor = tracker.hasCriticalError() ? COLOR_ERROR : COLOR_WARN;
        addInfoLine(String.format(
                Locale.US,
                "<font color=\"%s\"><b> MOTOR ALERTS (%d active, %d total)</b></font>",
                headerColor,
                activeErrors.size(),
                tracker.getTotalFaultCount()
        ));

        for (MotorError.MotorErrorReport report : activeErrors) {
            String errColor = report.getSeverity() == MotorError.Severity.ERROR ? COLOR_ERROR : COLOR_WARN;
            addInfoLine(String.format(
                    Locale.US,
                    "  <font color=\"%s\"><b>[%s]</b></font> <b>%s/%s</b>: %s",
                    errColor,
                    escapeHtml(report.getPrimaryError().getShortLabel()),
                    escapeHtml(report.getSubsystem()),
                    escapeHtml(report.getMotorName()),
                    escapeHtml(report.getMessage())
            ));
        }
    }

    private void renderDriveTrain(DriveTrain driveTrain) {
        if (driveTrain == null) return;

        int speedPct = (int) Math.round(driveTrain.getSpeedMultiplier() * PERCENT_SCALE);
        String speedTag = driveTrain.getSpeedMultiplier() >= RobotConstants.FAST_SPEED_MULTIPLIER
                ? "FAST"
                : "SLOW";
        String emergencyStopTag = driveTrain.isEStopped()
                ? String.format(Locale.US, "  |  <font color=\"%s\"><b>[E-STOP]</b></font>", COLOR_ERROR)
                : "";

        addInfoLine(String.format(
                Locale.US,
                "<b><font color=\"%s\">▸ DriveTrain</font></b>  |  Speed: <b>%d%% (%s)</b>%s",
                COLOR_DRIVE,
                speedPct,
                speedTag,
                emergencyStopTag
        ));

        TwoWheelOdometry odometry = driveTrain.getOdometry();
        if (odometry != null) {
            addInfoLine(String.format(
                    Locale.US,
                    "  Pose: X=<b>%.1fcm</b>  Y=<b>%.1fcm</b>  Hdg=<b>%.1f°</b>  |  Pods: F=<b>%d</b> S=<b>%d</b>",
                    odometry.getXPositionCentimeters(),
                    odometry.getYPositionCentimeters(),
                    odometry.getHeadingDegrees(),
                    odometry.getForwardTicks(),
                    odometry.getStrafeTicks()
            ));
        }

        addInfoLine(String.format(
                Locale.US,
                "  Pwr: FL <b>%+.2f</b> | FR <b>%+.2f</b> | BL <b>%+.2f</b> | BR <b>%+.2f</b>",
                driveTrain.getFrontLeftPower(),
                driveTrain.getFrontRightPower(),
                driveTrain.getBackLeftPower(),
                driveTrain.getBackRightPower()
        ));
    }

    private void renderFlyWheel(FlyWheel flyWheel) {
        if (flyWheel == null) return;

        boolean emergencyStopped = flyWheel.isEStopped();
        boolean running = flyWheel.isRunning();
        String statusText = emergencyStopped ? "E-STOP" : (running ? "ON" : "OFF");
        String statusColor = emergencyStopped ? COLOR_ERROR : (running ? COLOR_OK : COLOR_MUTED);

        StringBuilder flags = new StringBuilder();
        if (flyWheel.isPidSaturated()) {
            flags.append(" <font color=\"").append(COLOR_WARN).append("\">[SAT]</font>");
        }
        if (flyWheel.isSpeedErrorExceeded()) {
            flags.append(" <font color=\"").append(COLOR_WARN).append("\">[SPD]</font>");
        }

        addInfoLine(String.format(
                Locale.US,
                "<b><font color=\"%s\">▸ FlyWheel</font></b>  |  <font color=\"%s\"><b>%s</b></font>  |  <b>%.0f</b> / <b>%.0f</b> t/s  |  Pwr: <b>%.2f</b>%s",
                COLOR_FLYWHEEL,
                statusColor,
                statusText,
                flyWheel.getCurrentSpeed(),
                flyWheel.getTargetSpeed(),
                flyWheel.getMotorPower(),
                flags.toString()
        ));
    }

    private void renderIntake(Intake intake) {
        if (intake == null) return;

        boolean emergencyStopped = intake.isEStopped();
        String enabledText = emergencyStopped ? "E-STOP" : (intake.enabled ? "ON" : "OFF");
        String enabledColor = emergencyStopped ? COLOR_ERROR : (intake.enabled ? COLOR_OK : COLOR_MUTED);
        String recoverySuffix = intake.getRecoveryStage() > 0
                ? String.format(Locale.US, "  |  <font color=\"%s\">Recov:%d</font>", COLOR_WARN, intake.getRecoveryStage())
                : "";

        addInfoLine(String.format(
                Locale.US,
                "<b><font color=\"%s\">▸ Intake</font></b>  |  <font color=\"%s\"><b>%s</b></font>  |  State: <b>%s</b>  |  Vel: <b>%.0f</b> t/s%s",
                COLOR_INTAKE,
                enabledColor,
                enabledText,
                escapeHtml(intake.getStateName()),
                intake.getLastSpeed(),
                recoverySuffix
        ));
    }

    private static String getStateColor(String state) {
        if ("E-STOP".equalsIgnoreCase(state)) return COLOR_ERROR;
        if ("RUNNING".equalsIgnoreCase(state)) return COLOR_OK;
        if ("WAITING".equalsIgnoreCase(state)) return COLOR_WARN;
        return COLOR_MUTED;
    }

    private static String getBatteryColor(double voltage) {
        if (voltage <= 0) return COLOR_MUTED;
        if (voltage >= RobotConstants.DS_GOOD_BATTERY_VOLTAGE) return COLOR_OK;
        if (voltage >= RobotConstants.DS_WARN_BATTERY_VOLTAGE) return COLOR_WARN;
        return COLOR_ERROR;
    }

    private static String formatRuntime(double runtimeSeconds) {
        int totalSeconds = (int) Math.max(0, Math.floor(runtimeSeconds));
        int minutes = totalSeconds / SECONDS_PER_MINUTE;
        double remainderSeconds = Math.max(0.0, runtimeSeconds - (minutes * SECONDS_PER_MINUTE));
        return String.format(Locale.US, "%d:%04.1f", minutes, remainderSeconds);
    }

    private static String escapeHtml(String text) {
        if (text == null) return "";
        return text.replace("&", "&amp;")
                .replace("<", "&lt;")
                .replace(">", "&gt;");
    }

    private static String mono(String color, String text) {
        String escaped = escapeHtml(text).replace(" ", "&nbsp;");
        if (color == null) {
            return escaped;
        }
        return "<font color=\"" + color + "\">" + escaped + "</font>";
    }

    private void addDiagramRow(String leftHtml, String rightHtml) {
        telemetry.addLine("<small><tt>" + leftHtml + mono(null, "   ") + rightHtml + "</tt></small>");
    }

    /**
     * Renders the side-by-side Top-Down (left) and Side View (right) robot diagram
     * matching the layout sketch beneath the INFO ROBOT panel.
     */
    private void renderRobotDiagram(DriveTrain driveTrain, FlyWheel flyWheel, Intake intake, Aimer aimer) {
        boolean driveEStop = driveTrain != null && driveTrain.isEStopped();

        double backLeftPower = driveTrain == null ? 0.0 : driveTrain.getBackLeftPower();
        double backRightPower = driveTrain == null ? 0.0 : driveTrain.getBackRightPower();
        double frontLeftPower = driveTrain == null ? 0.0 : driveTrain.getFrontLeftPower();
        double frontRightPower = driveTrain == null ? 0.0 : driveTrain.getFrontRightPower();

        String backLeftWheel = formatWheel(backLeftPower, driveEStop);
        String backRightWheel = formatWheel(backRightPower, driveEStop);
        String frontLeftWheel = formatWheel(frontLeftPower, driveEStop);
        String frontRightWheel = formatWheel(frontRightPower, driveEStop);

        boolean intakeEStop = intake != null && intake.isEStopped();
        boolean intakeReverse = intake != null && intake.currentState == RobotConstants.INTAKE_MOTOR_REVERSE;
        boolean intakeActive = intake != null && intake.enabled && !intakeEStop;
        String intakeColor = intakeEStop ? COLOR_ERROR
                : (intakeReverse ? COLOR_WARN
                : (intakeActive ? COLOR_OK : COLOR_INTAKE));
        String intakeTopDownInner = intakeEStop ? "X X X"
                : (intakeReverse ? "▲ ▲ ▲"
                : (intakeActive ? "▼ ▼ ▼" : "     "));
        String intakeSideGlyph = intakeEStop ? "X"
                : (intakeReverse ? "<"
                : (intakeActive ? ">" : " "));

        boolean flywheelEStopped = flyWheel != null && flyWheel.isEStopped();
        boolean flywheelRunning = flyWheel != null && flyWheel.isRunning();
        boolean flywheelAtSpeed = flywheelRunning && !flyWheel.isSpeedErrorExceeded();
        String rollerColor = flywheelEStopped ? COLOR_ERROR
                : (flywheelAtSpeed ? COLOR_OK
                : (flywheelRunning ? COLOR_FLYWHEEL : COLOR_MUTED));
        String rollerGlyph = flywheelEStopped ? "×" : "●";

        boolean aimerSmall = aimer != null && aimer.isAtSmallBallPosition();
        String ballColor = getBallColor(aimer);
        String ballGlyph = (aimer != null && aimer.getLastDetectedBallType() != Aimer.BallType.UNKNOWN)
                ? "●"
                : "○";
        String sensorDot = (aimer != null && aimer.getLastDetectedBallType() != Aimer.BallType.UNKNOWN)
                ? mono(ballColor, "●")
                : mono(COLOR_SENSOR, " ");

        // Side view purple hood tip angle reflects aimer position (large = wide `\`, small = narrow `│`)
        String hoodRow0 = aimerSmall
                ? mono(null, "            ") + mono(COLOR_AIMER, "│") + mono(null, " ")
                : mono(null, "          ") + mono(COLOR_AIMER, "\\") + mono(null, "   ");
        String hoodRow1 = aimerSmall
                ? mono(null, "     ") + mono(COLOR_AIMER, "│") + mono(null, " ")
                : mono(null, "   ") + mono(COLOR_AIMER, "\\") + mono(null, "  ");

        telemetry.addLine("<small><tt><b>"
                + mono(COLOR_MUTED, "     TOP-DOWN            SIDE VIEW")
                + "</b></tt></small>");

        // Row 0: Top of chassis / tall back wall + purple hood tip
        addDiagramRow(
                mono(null, "    ") + mono(COLOR_CHASSIS, "┌─────────┐") + mono(null, "   "),
                hoodRow0 + mono(COLOR_CHASSIS, "│")
        );

        // Row 1: Rear wheels + purple aimer top | brown sensor ring + purple hood + back wall
        addDiagramRow(
                mono(null, " ") + backLeftWheel + mono(COLOR_CHASSIS, "│")
                        + mono(null, "  ") + mono(COLOR_AIMER, "╭───╮") + mono(null, "  ")
                        + mono(COLOR_CHASSIS, "│") + backRightWheel,
                mono(null, "     ") + mono(COLOR_SENSOR, "╭─╮") + hoodRow1 + mono(COLOR_CHASSIS, "│")
        );

        // Row 2: Ball inside purple aimer | roof line with brown ring base + chute entry
        addDiagramRow(
                mono(null, "    ") + mono(COLOR_CHASSIS, "│")
                        + mono(null, "  ") + mono(COLOR_AIMER, "│ ") + mono(ballColor, ballGlyph)
                        + mono(COLOR_AIMER, " │") + mono(null, "  ")
                        + mono(COLOR_CHASSIS, "│") + mono(null, "   "),
                mono(null, "  ") + mono(COLOR_CHASSIS, "┌──") + mono(COLOR_SENSOR, "┴─┴")
                        + mono(COLOR_CHASSIS, "────") + mono(COLOR_MUTED, "┼") + mono(COLOR_CHASSIS, "─┤")
        );

        // Row 3: Purple aimer bottom | ball inside chute
        addDiagramRow(
                mono(null, "    ") + mono(COLOR_CHASSIS, "│")
                        + mono(null, "  ") + mono(COLOR_AIMER, "╰───╯") + mono(null, "  ")
                        + mono(COLOR_CHASSIS, "│") + mono(null, "   "),
                mono(null, "  ") + mono(COLOR_CHASSIS, "│") + mono(null, "       ")
                        + mono(ballColor, ballGlyph) + mono(null, " ")
                        + mono(COLOR_MUTED, "│") + mono(null, " ") + mono(COLOR_CHASSIS, "│")
        );

        // Row 4: Gray cross-bar + brown sensor | green intake top + 2 flywheel/roller circles + chute
        addDiagramRow(
                mono(null, "  ") + mono(COLOR_MUTED, "──") + mono(COLOR_CHASSIS, "┼")
                        + mono(COLOR_MUTED, "───") + mono(COLOR_SENSOR, "[") + sensorDot + mono(COLOR_SENSOR, "]")
                        + mono(COLOR_MUTED, "───") + mono(COLOR_CHASSIS, "┼")
                        + mono(COLOR_MUTED, "──") + mono(null, " "),
                mono(null, " ") + mono(intakeColor, "╭┴╮") + mono(null, "  ")
                        + mono(rollerColor, rollerGlyph) + mono(null, "  ") + mono(rollerColor, rollerGlyph)
                        + mono(null, "  ") + mono(COLOR_MUTED, "│") + mono(null, " ") + mono(COLOR_CHASSIS, "│")
        );

        // Row 5: Open middle | green intake center + chute
        addDiagramRow(
                mono(null, "    ") + mono(COLOR_CHASSIS, "│") + mono(null, "         ")
                        + mono(COLOR_CHASSIS, "│") + mono(null, "   "),
                mono(null, " ") + mono(intakeColor, "│" + intakeSideGlyph + "│")
                        + mono(null, "        ") + mono(COLOR_MUTED, "│") + mono(null, " ") + mono(COLOR_CHASSIS, "│")
        );

        // Row 6: Front wheels + green intake top | green intake bottom + curved gray chute bottom
        addDiagramRow(
                mono(null, " ") + frontLeftWheel + mono(COLOR_CHASSIS, "│")
                        + mono(null, " ") + mono(intakeColor, "╭─────╮") + mono(null, " ")
                        + mono(COLOR_CHASSIS, "│") + frontRightWheel,
                mono(null, " ") + mono(intakeColor, "╰┬╯") + mono(null, "  ")
                        + mono(COLOR_MUTED, "╰─────╯") + mono(null, " ") + mono(COLOR_CHASSIS, "│")
        );

        // Row 7: Chassis bottom + intake spin indicator | side view base top
        addDiagramRow(
                mono(null, "    ") + mono(COLOR_CHASSIS, "└─") + mono(intakeColor, "┤" + intakeTopDownInner + "├")
                        + mono(COLOR_CHASSIS, "─┘") + mono(null, "   "),
                mono(null, "  ") + mono(COLOR_CHASSIS, "├───────────┤")
        );

        // Row 8: Green intake bottom edge | side view base bottom
        addDiagramRow(
                mono(null, "      ") + mono(intakeColor, "╰─────╯") + mono(null, "     "),
                mono(null, "  ") + mono(COLOR_CHASSIS, "└───────────┘")
        );

        // Orientation footer
        addDiagramRow(
                mono(COLOR_MUTED, "   FRONT (Intake) "),
                mono(COLOR_MUTED, "  F <--   --> B")
        );
    }

    private String formatWheel(double power, boolean eStopped) {
        if (eStopped) {
            return mono(COLOR_WARN, "[") + mono(COLOR_ERROR, "X") + mono(COLOR_WARN, "]");
        }
        if (power > RobotConstants.TELEMETRY_WHEEL_ACTIVE_THRESHOLD) {
            return mono(COLOR_WARN, "[") + mono(COLOR_OK, "▼") + mono(COLOR_WARN, "]");
        }
        if (power < -RobotConstants.TELEMETRY_WHEEL_ACTIVE_THRESHOLD) {
            return mono(COLOR_WARN, "[") + mono(COLOR_ERROR, "▲") + mono(COLOR_WARN, "]");
        }
        return mono(COLOR_WARN, "[ ]");
    }

    private String getBallColor(Aimer aimer) {
        if (aimer == null) {
            return COLOR_BRAND;
        }
        switch (aimer.getLastDetectedBallType()) {
            case LARGE_RED:
                return COLOR_ERROR;
            case SMALL_YELLOW:
                return COLOR_WARN;
            case LARGE_BLUE:
            case UNKNOWN:
            default:
                return COLOR_BRAND;
        }
    }

    /**
     * Renders the aimer subsystem status inside the INFO ROBOT panel.
     */
    private void renderAimer(Aimer aimer) {
        if (aimer == null) return;

        Aimer.BallType ballType = aimer.getLastDetectedBallType();
        boolean autoDetect = aimer.isAutoDetectEnabled();
        boolean isLarge = aimer.isAtLargeBallPosition();

        String ballTypeStr = ballType.name();
        String ballTypeColor;
        switch (ballType) {
            case LARGE_BLUE:
                ballTypeColor = COLOR_BRAND;
                break;
            case LARGE_RED:
                ballTypeColor = COLOR_ERROR;
                break;
            case SMALL_YELLOW:
                ballTypeColor = COLOR_WARN;
                break;
            default:
                ballTypeColor = COLOR_MUTED;
        }

        String autoDetectStr = autoDetect ? "AUTO" : "MANUAL";
        String autoDetectColor = autoDetect ? COLOR_OK : COLOR_WARN;

        String positionStr = isLarge ? "LARGE (Blue/Red)" : "SMALL (Yellow)";
        String positionColor = isLarge ? COLOR_BRAND : COLOR_FLYWHEEL;

        String teamColorStr = Aimer.isTeamColorBlue() ? "BLUE" : "RED";
        String teamColorColor = Aimer.isTeamColorBlue() ? COLOR_BRAND : COLOR_ERROR;

        addInfoLine(String.format(
                Locale.US,
                "<b><font color=\"%s\">▸ Aimer</font></b>  |  Pos: <font color=\"%s\"><b>%s</b></font>  |  Auto: <font color=\"%s\"><b>%s</b></font>  |  Detected: <font color=\"%s\"><b>%s</b></font>  |  Team: <font color=\"%s\"><b>%s</b></font>",
                COLOR_AIMER,
                positionColor,
                positionStr,
                autoDetectColor,
                autoDetectStr,
                ballTypeColor,
                ballTypeStr,
                teamColorColor,
                teamColorStr
        ));
    }
}