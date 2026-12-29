package org.firstinspires.ftc.teamcode.robot.debug;

import android.content.Context;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.config.RobotConstants;
import org.firstinspires.ftc.teamcode.config.VirtualWallConfig;
import org.firstinspires.ftc.teamcode.opmodes.auto.AutoLauncher;
import org.firstinspires.ftc.teamcode.opmodes.teleop.DriverControlled;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;
import org.firstinspires.ftc.teamcode.robot.odometry.TwoWheelOdometry;
import org.firstinspires.ftc.teamcode.robot.subsystems.DriveTrain;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileOutputStream;
import java.io.OutputStreamWriter;
import java.nio.charset.StandardCharsets;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Date;
import java.util.List;
import java.util.Locale;
import java.util.concurrent.ArrayBlockingQueue;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicLong;

/**
 * Writes per-OpMode match data on a background thread as compact,
 * delta-encoded newline-delimited JSON (schemaVersion 2).
 */
public final class MatchRecorder {
    private static final MatchRecorder INSTANCE = new MatchRecorder();
    private static final String[] MOTOR_NAMES = {
            "frontLeft", "frontRight", "backLeft", "backRight", "flywheel", "intake"
    };

    private ArrayBlockingQueue<LogRecord> queue;
    private AtomicLong droppedRecords;
    private AtomicBoolean closing;
    private Thread writerThread;
    private File temporaryFile;
    private File completedFile;
    private long startedNanos;
    private volatile boolean active;
    private String period = "unknown";
    private boolean lastWallIntervention;
    private boolean lastSlip;
    private String lastWallZone = "";
    private String lastDriveMode = "";
    private long sampleCount;
    private volatile String lastError = "";
    private long lastDroppedCount;

    // Delta-encoding previous state (rounded values)
    private boolean hasPrev;
    private boolean prevPoseNull;
    private double[] prevPose = new double[3];
    private double[] prevVel = new double[3];
    private double[] prevPowers = new double[6];
    private double[] prevSpeeds = new double[6];
    private double[] prevCurrents = new double[6];
    private double prevBattery = Double.NaN;
    private int prevFlags = -1;
    private double prevTcScale = Double.NaN;
    private double prevSlipRatio = Double.NaN;
    private double prevWallScale = Double.NaN;
    private String prevWallZone = "";
    private String prevDriveMode = "";
    private String prevG1 = "";
    private String prevG2 = "";

    private MatchRecorder() { }

    public static MatchRecorder getInstance() {
        return INSTANCE;
    }

    public synchronized void start(LinearOpMode opMode, RobotHardware robot) {
        if (RobotConstants.DISABLE_MATCH_RECORDING) {
            return;
        }
        if (active) {
            return;
        }
        if (writerThread != null && writerThread.isAlive()) {
            lastError = "Previous match file is still being finalized";
            return;
        }

        Context context = opMode.hardwareMap.appContext;
        File directory = new File(context.getFilesDir(), "match-recordings");
        if (!directory.exists() && !directory.mkdirs()) {
            lastError = "Could not create match-recordings directory";
            return;
        }

        String timestamp = new SimpleDateFormat("yyyyMMdd-HHmmss-SSS", Locale.US)
                .format(new Date());
        String opModeName = opMode.getClass().getSimpleName().replaceAll("[^A-Za-z0-9_-]", "_");
        String suffix = Long.toString(System.nanoTime(), 36);
        String baseName = "match-" + timestamp + "-" + opModeName + "-" + suffix;
        temporaryFile = new File(directory, baseName + ".jsonl.tmp");
        completedFile = new File(directory, baseName + ".jsonl");
        queue = new ArrayBlockingQueue<>(RobotConstants.MATCH_RECORDING_QUEUE_CAPACITY);
        droppedRecords = new AtomicLong();
        closing = new AtomicBoolean(false);
        startedNanos = System.nanoTime();
        period = detectPeriod(opMode);
        lastWallIntervention = false;
        lastSlip = false;
        lastWallZone = "";
        lastDriveMode = "";
        sampleCount = 0L;
        lastDroppedCount = 0L;
        lastError = "";
        resetDeltaState();
        active = true;

        String header = createHeader(opMode, period);
        if (!queue.offer(new JsonRecord(header))) {
            active = false;
            lastError = "Could not queue match file header";
            return;
        }
        writerThread = new Thread(new WriterTask(), "FTC-MatchRecorder");
        writerThread.setDaemon(true);
        writerThread.start();
    }

    private void resetDeltaState() {
        hasPrev = false;
        prevPoseNull = true;
        Arrays.fill(prevPose, Double.NaN);
        Arrays.fill(prevVel, Double.NaN);
        Arrays.fill(prevPowers, Double.NaN);
        Arrays.fill(prevSpeeds, Double.NaN);
        Arrays.fill(prevCurrents, Double.NaN);
        prevBattery = Double.NaN;
        prevFlags = -1;
        prevTcScale = Double.NaN;
        prevSlipRatio = Double.NaN;
        prevWallScale = Double.NaN;
        prevWallZone = "";
        prevDriveMode = "";
        prevG1 = "";
        prevG2 = "";
    }

    private static String detectPeriod(LinearOpMode opMode) {
        Class<?> cls = opMode.getClass();
        if (cls.isAnnotationPresent(Autonomous.class)
                || AutoLauncher.class.isAssignableFrom(cls)) {
            return "auto";
        }
        if (cls.isAnnotationPresent(TeleOp.class)
                || DriverControlled.class.isAssignableFrom(cls)) {
            return "teleop";
        }
        return "unknown";
    }

    private String resolveDriveMode(DriveTrain driveTrain) {
        if (driveTrain.isEStopped()) {
            return "E";
        }
        if ("auto".equals(period)) {
            return "A";
        }
        String explicit = driveTrain.getTelemetryDriveMode();
        if (explicit != null && !explicit.isEmpty()) {
            return explicit;
        }
        if (driveTrain.isAutoDriveActive()) {
            return "D";
        }
        if (driveTrain.isPositionHoldActive()) {
            return "P";
        }
        return "M";
    }

    public void record(LinearOpMode opMode, RobotHardware robot, double batteryVoltage) {
        if (!active || closing.get()) {
            return;
        }

        long timeMillis = (System.nanoTime() - startedNanos) / 1_000_000L;
        DriveTrain driveTrain = robot.driveTrain;
        boolean wallIntervention = driveTrain.getVirtualWallScale() < 1.0
                && !driveTrain.isVirtualWallOverrideActive();
        String currentWallZone = driveTrain.getVirtualWallZone();
        boolean wallZoneChanged = wallIntervention && !currentWallZone.equals(lastWallZone);
        if (lastWallIntervention && (!wallIntervention || wallZoneChanged)) {
            enqueueEvent(timeMillis, "wall_intervention", "end", lastWallZone, 1.0);
        }
        if (wallIntervention && (!lastWallIntervention || wallZoneChanged)) {
            enqueueEvent(timeMillis, "wall_intervention", "start",
                    currentWallZone, round(driveTrain.getVirtualWallScale(), 3));
        }
        lastWallIntervention = wallIntervention;
        lastWallZone = wallIntervention ? currentWallZone : "";

        boolean slipping = driveTrain.isTractionControlSlipping();
        if (slipping != lastSlip) {
            enqueueEvent(timeMillis, "slip", slipping ? "start" : "end",
                    "drive", round(driveTrain.getTractionSlipRatio(), 3));
        }
        lastSlip = slipping;

        String driveMode = resolveDriveMode(driveTrain);
        if (!driveMode.equals(lastDriveMode)) {
            enqueueEvent(timeMillis, "drive_mode", "set", driveMode, Double.NaN);
            lastDriveMode = driveMode;
        }

        String line = createCompactSample(opMode, robot, batteryVoltage, timeMillis, driveMode);
        sampleCount++;
        enqueue(new JsonRecord(line));
    }

    public void stop() {
        Thread thread;
        synchronized (this) {
            if (!active) {
                return;
            }
            active = false;
            closing.set(true);
            thread = writerThread;
        }
        if (thread == null || thread == Thread.currentThread()) {
            return;
        }
        try {
            thread.join(RobotConstants.MATCH_RECORDING_STOP_WAIT_MS);
        } catch (InterruptedException exception) {
            Thread.currentThread().interrupt();
            lastError = "Interrupted while waiting for match writer";
        }
    }

    public synchronized String getStatus() {
        if (!lastError.isEmpty()) {
            return "Error: " + lastError;
        }
        if (active) {
            long dropped = droppedRecords == null ? 0L : droppedRecords.get();
            return "Recording " + (completedFile == null ? "" : completedFile.getName())
                    + (dropped == 0L ? "" : " (dropped " + dropped + " records)");
        }
        if (writerThread != null && writerThread.isAlive()) {
            return "Finalizing " + (completedFile == null ? "match file" : completedFile.getName());
        }
        if (completedFile != null && completedFile.exists()) {
            return "Saved " + completedFile.getName()
                    + (lastDroppedCount == 0L ? "" : " (dropped " + lastDroppedCount + " records)");
        }
        return RobotConstants.DISABLE_MATCH_RECORDING ? "Disabled by configuration" : "Ready";
    }

    public synchronized String getLastError() {
        return lastError;
    }

    public List<SavedMatch> listSavedMatches(Context context) {
        File directory = new File(context.getFilesDir(), "match-recordings");
        File[] files = directory.listFiles();
        List<SavedMatch> matches = new ArrayList<>();
        if (files == null) {
            return matches;
        }
        for (File file : files) {
            if (file.isFile() && isValidMatchFileName(file.getName())) {
                matches.add(new SavedMatch(file.getName(), file.length(), file.lastModified()));
            }
        }
        matches.sort((first, second) -> Long.compare(second.lastModified, first.lastModified));
        return matches;
    }

    public File findSavedMatch(Context context, String filename) {
        if (!isValidMatchFileName(filename)) {
            return null;
        }
        File directory = new File(context.getFilesDir(), "match-recordings");
        File file = new File(directory, filename);
        return file.isFile() ? file : null;
    }

    public static boolean isValidMatchFileName(String filename) {
        return filename != null && filename.matches("match-[A-Za-z0-9._-]+\\.jsonl");
    }

    private void enqueueEvent(long timeMillis, String eventType, String action, String name, double value) {
        StringBuilder json = new StringBuilder(96);
        json.append("{\"t\":\"e\",\"ms\":").append(timeMillis)
                .append(",\"et\":").append(quote(eventType))
                .append(",\"a\":").append(quote(action))
                .append(",\"n\":").append(quote(name));
        if (Double.isFinite(value)) {
            json.append(",\"v\":").append(fmt(value, 3));
        }
        json.append('}');
        enqueue(new JsonRecord(json.toString()));
    }

    private void enqueue(LogRecord record) {
        if (!queue.offer(record)) {
            droppedRecords.incrementAndGet();
        }
    }

    private String createHeader(LinearOpMode opMode, String matchPeriod) {
        StringBuilder json = new StringBuilder(1024);
        json.append("{\"t\":\"h\",\"schemaVersion\":2")
                .append(",\"opMode\":").append(quote(opMode.getClass().getSimpleName()))
                .append(",\"period\":").append(quote(matchPeriod))
                .append(",\"alliance\":").append(quote(RobotConstants.TEAM_COLOR_BLUE ? "blue" : "red"))
                .append(",\"startedAt\":").append(quote(
                        new SimpleDateFormat("yyyy-MM-dd'T'HH:mm:ss.SSSZ", Locale.US)
                                .format(new Date())
                ))
                .append(",\"motors\":[\"frontLeft\",\"frontRight\",\"backLeft\",\"backRight\",\"flywheel\",\"intake\"]")
                .append(",\"coordinateFrame\":{\"x\":\"Blue wall\",\"y\":\"Far wall\",")
                .append("\"heading\":\"CCW degrees\",\"units\":\"centimeters\"}")
                .append(",\"robot\":{\"lengthCm\":").append(fmt(RobotConstants.ROBOT_LENGTH_CM, 2))
                .append(",\"widthCm\":").append(fmt(RobotConstants.ROBOT_WIDTH_CM, 2)).append("}")
                .append(",\"field\":{\"lengthCm\":").append(fmt(RobotConstants.FIELD_LENGTH_CM, 2))
                .append(",\"widthCm\":").append(fmt(RobotConstants.FIELD_WIDTH_CM, 2)).append("}")
                .append(",\"zones\":[");
        List<VirtualWallConfig.Zone> zones = VirtualWallConfig.getZones();
        for (int zoneIndex = 0; zoneIndex < zones.size(); zoneIndex++) {
            VirtualWallConfig.Zone zone = zones.get(zoneIndex);
            if (zoneIndex > 0) {
                json.append(',');
            }
            json.append("{\"id\":").append(quote(zone.id))
                    .append(",\"shape\":").append(quote(zone.shape.name().toLowerCase(Locale.ROOT)))
                    .append(",\"points\":[");
            for (int pointIndex = 0; pointIndex < zone.points.size(); pointIndex++) {
                VirtualWallConfig.Point point = zone.points.get(pointIndex);
                if (pointIndex > 0) {
                    json.append(',');
                }
                json.append("{\"x\":").append(fmt(point.x, 2))
                        .append(",\"y\":").append(fmt(point.y, 2)).append('}');
            }
            json.append("],\"safeNormal\":{\"x\":").append(fmt(zone.safeNormalX, 2))
                    .append(",\"y\":").append(fmt(zone.safeNormalY, 2)).append("}}");
        }
        return json.append("]}").toString();
    }

    private String createCompactSample(
            LinearOpMode opMode,
            RobotHardware robot,
            double batteryVoltage,
            long timeMillis,
            String driveMode
    ) {
        DriveTrain driveTrain = robot.driveTrain;
        TwoWheelOdometry odometry = driveTrain.getOdometry();
        double[] driveCurrents = driveTrain.getDriveMotorCurrentsAmps();
        double[] driveSpeeds = driveTrain.getDriveMotorSpeedsTicksPerSec();
        double[] powers = {
                round(driveTrain.getFrontLeftPower(), 3),
                round(driveTrain.getFrontRightPower(), 3),
                round(driveTrain.getBackLeftPower(), 3),
                round(driveTrain.getBackRightPower(), 3),
                round(robot.flyWheel.getMotorPower(), 3),
                round(robot.intake.getMotorPower(), 3)
        };
        double[] speeds = {
                round(driveSpeeds[0], 0),
                round(driveSpeeds[1], 0),
                round(driveSpeeds[2], 0),
                round(driveSpeeds[3], 0),
                round(robot.flyWheel.getCurrentSpeed(), 0),
                round(robot.intake.getLastSpeed(), 0)
        };
        double[] currents = {
                round(driveCurrents[0], 2),
                round(driveCurrents[1], 2),
                round(driveCurrents[2], 2),
                round(driveCurrents[3], 2),
                round(robot.flyWheel.getMotorCurrentAmps(), 2),
                round(robot.intake.getMotorCurrentAmps(), 2)
        };

        boolean odoReliable = odometry != null && odometry.isReliable();
        boolean tcEnabled = driveTrain.isTractionControlEnabled();
        boolean tcSlipping = driveTrain.isTractionControlSlipping();
        boolean wallsEnabled = RobotConstants.VIRTUAL_WALLS_ENABLED;
        boolean wallOverride = driveTrain.isVirtualWallOverrideActive();
        int flags = (odoReliable ? 1 : 0)
                | (tcEnabled ? 2 : 0)
                | (tcSlipping ? 4 : 0)
                | (wallsEnabled ? 8 : 0)
                | (wallOverride ? 16 : 0);

        double batt = round(batteryVoltage, 2);
        double tcScale = round(driveTrain.getTractionPowerScale(), 3);
        double slipRatio = round(driveTrain.getTractionSlipRatio(), 3);
        double wallScale = round(driveTrain.getVirtualWallScale(), 3);
        String wallZone = driveTrain.getVirtualWallZone() == null ? "" : driveTrain.getVirtualWallZone();
        String g1 = encodeGamepad(opMode.gamepad1);
        String g2 = encodeGamepad(opMode.gamepad2);

        StringBuilder json = new StringBuilder(192);
        json.append("{\"t\":\"s\",\"ms\":").append(timeMillis);

        if (odometry == null) {
            if (!hasPrev || !prevPoseNull) {
                json.append(",\"p\":null,\"v\":null");
                prevPoseNull = true;
            }
        } else {
            double[] pose = {
                    round(odometry.getXPositionCentimeters(), 1),
                    round(odometry.getYPositionCentimeters(), 1),
                    round(odometry.getHeadingDegrees(), 1)
            };
            double[] vel = {
                    round(odometry.getVelocityXCentimetersPerSecond(), 1),
                    round(odometry.getVelocityYCentimetersPerSecond(), 1),
                    round(Math.toDegrees(odometry.getAngularVelocityRadiansPerSecond()), 1)
            };
            if (!hasPrev || prevPoseNull || !sameArray(pose, prevPose)) {
                appendArray(json, "p", pose, 1);
                prevPose = pose;
            }
            if (!hasPrev || prevPoseNull || !sameArray(vel, prevVel)) {
                appendArray(json, "v", vel, 1);
                prevVel = vel;
            }
            prevPoseNull = false;
        }

        if (!hasPrev || !sameArray(powers, prevPowers)) {
            appendArray(json, "m", powers, 3);
            prevPowers = powers;
        }
        if (!hasPrev || !sameArray(speeds, prevSpeeds)) {
            appendArray(json, "s", speeds, 0);
            prevSpeeds = speeds;
        }
        if (!hasPrev || !sameArray(currents, prevCurrents)) {
            appendArray(json, "i", currents, 2);
            prevCurrents = currents;
        }
        if (!hasPrev || !sameVal(batt, prevBattery)) {
            json.append(",\"b\":").append(fmt(batt, 2));
            prevBattery = batt;
        }
        if (!hasPrev || flags != prevFlags) {
            json.append(",\"f\":").append(flags);
            prevFlags = flags;
        }
        if (!hasPrev || !sameVal(tcScale, prevTcScale) || !sameVal(slipRatio, prevSlipRatio)) {
            json.append(",\"tc\":[").append(fmt(tcScale, 3)).append(',')
                    .append(fmt(slipRatio, 3)).append(']');
            prevTcScale = tcScale;
            prevSlipRatio = slipRatio;
        }
        if (!hasPrev || !sameVal(wallScale, prevWallScale) || !wallZone.equals(prevWallZone)) {
            json.append(",\"w\":[").append(fmt(wallScale, 3)).append(',')
                    .append(quote(wallZone)).append(']');
            prevWallScale = wallScale;
            prevWallZone = wallZone;
        }
        if (!hasPrev || !driveMode.equals(prevDriveMode)) {
            json.append(",\"dm\":").append(quote(driveMode));
            prevDriveMode = driveMode;
        }
        if (!hasPrev || !g1.equals(prevG1)) {
            json.append(",\"g1\":").append(g1);
            prevG1 = g1;
        }
        if (!hasPrev || !g2.equals(prevG2)) {
            json.append(",\"g2\":").append(g2);
            prevG2 = g2;
        }

        hasPrev = true;
        return json.append('}').toString();
    }

    private static String encodeGamepad(Gamepad g) {
        int mask = (g.a ? 1 : 0)
                | (g.b ? 2 : 0)
                | (g.x ? 4 : 0)
                | (g.y ? 8 : 0)
                | (g.dpad_up ? 16 : 0)
                | (g.dpad_down ? 32 : 0)
                | (g.dpad_left ? 64 : 0)
                | (g.dpad_right ? 128 : 0)
                | (g.left_bumper ? 256 : 0)
                | (g.right_bumper ? 512 : 0)
                | (g.left_stick_button ? 1024 : 0)
                | (g.right_stick_button ? 2048 : 0)
                | (g.start ? 4096 : 0)
                | (g.back ? 8192 : 0)
                | (g.guide ? 16384 : 0);
        return "[" + fmt(g.left_stick_x, 2)
                + ',' + fmt(g.left_stick_y, 2)
                + ',' + fmt(g.right_stick_x, 2)
                + ',' + fmt(g.right_stick_y, 2)
                + ',' + fmt(g.left_trigger, 2)
                + ',' + fmt(g.right_trigger, 2)
                + ',' + mask + ']';
    }

    private static void appendArray(StringBuilder json, String key, double[] values, int decimals) {
        json.append(",\"").append(key).append("\":[");
        for (int i = 0; i < values.length; i++) {
            if (i > 0) {
                json.append(',');
            }
            json.append(fmt(values[i], decimals));
        }
        json.append(']');
    }

    private static boolean sameArray(double[] a, double[] b) {
        for (int i = 0; i < a.length; i++) {
            if (!sameVal(a[i], b[i])) {
                return false;
            }
        }
        return true;
    }

    private static boolean sameVal(double a, double b) {
        return (Double.isNaN(a) && Double.isNaN(b)) || Double.compare(a, b) == 0;
    }

    private static double round(double value, int decimals) {
        if (!Double.isFinite(value)) {
            return Double.NaN;
        }
        if (decimals <= 0) {
            double r = Math.rint(value);
            return r == 0.0 ? 0.0 : r;
        }
        double factor = decimals == 1 ? 10.0 : decimals == 2 ? 100.0 : 1000.0;
        double r = Math.rint(value * factor) / factor;
        return r == 0.0 ? 0.0 : r;
    }

    private static String fmt(double value, int decimals) {
        if (!Double.isFinite(value)) {
            return "null";
        }
        double r = round(value, decimals);
        if (r == Math.rint(r) && Math.abs(r) < 1e9) {
            return Long.toString((long) r);
        }
        String text = String.format(Locale.US, "%." + decimals + "f", r);
        int end = text.length();
        while (end > 0 && text.charAt(end - 1) == '0') {
            end--;
        }
        if (end > 0 && text.charAt(end - 1) == '.') {
            end--;
        }
        return text.substring(0, end);
    }

    private static String quote(String value) {
        if (value == null) {
            return "\"\"";
        }
        StringBuilder escaped = new StringBuilder(value.length() + 2).append('"');
        for (int index = 0; index < value.length(); index++) {
            char character = value.charAt(index);
            switch (character) {
                case '"':
                    escaped.append("\\\"");
                    break;
                case '\\':
                    escaped.append("\\\\");
                    break;
                case '\n':
                    escaped.append("\\n");
                    break;
                case '\r':
                    escaped.append("\\r");
                    break;
                case '\t':
                    escaped.append("\\t");
                    break;
                default:
                    if (character < 0x20) {
                        escaped.append(String.format(Locale.US, "\\u%04x", (int) character));
                    } else {
                        escaped.append(character);
                    }
            }
        }
        return escaped.append('"').toString();
    }

    private interface LogRecord {
        String toJson();
    }

    private static final class JsonRecord implements LogRecord {
        private final String json;

        JsonRecord(String json) {
            this.json = json;
        }

        @Override
        public String toJson() {
            return json;
        }
    }

    private final class WriterTask implements Runnable {
        @Override
        public void run() {
            try (BufferedWriter writer = new BufferedWriter(
                    new OutputStreamWriter(new FileOutputStream(temporaryFile), StandardCharsets.UTF_8)
            )) {
                while (!closing.get() || !queue.isEmpty()) {
                    LogRecord record = queue.poll(
                            RobotConstants.MATCH_RECORDING_WRITER_POLL_MS,
                            TimeUnit.MILLISECONDS
                    );
                    if (record != null) {
                        writer.write(record.toJson());
                        writer.newLine();
                    }
                }
                lastDroppedCount = droppedRecords.get();
                writer.write("{\"t\":\"x\",\"droppedRecords\":" + lastDroppedCount
                        + ",\"samples\":" + sampleCount + "}");
                writer.newLine();
                writer.flush();
                if (!temporaryFile.renameTo(completedFile)) {
                    lastError = "Could not finalize match file " + completedFile.getName();
                }
            } catch (InterruptedException exception) {
                Thread.currentThread().interrupt();
                lastError = "Match writer was interrupted";
            } catch (Exception exception) {
                lastError = "Could not write match file: " + exception.getMessage();
            } finally {
                synchronized (MatchRecorder.this) {
                    active = false;
                }
            }
        }
    }

    public static final class SavedMatch {
        public final String name;
        public final long sizeBytes;
        public final long lastModified;

        SavedMatch(String name, long sizeBytes, long lastModified) {
            this.name = name;
            this.sizeBytes = sizeBytes;
            this.lastModified = lastModified;
        }
    }
}
