package org.firstinspires.ftc.teamcode.robot.debug;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.robot.RobotHardware;
import org.firstinspires.ftc.teamcode.robot.subsystems.Aimer;
import org.firstinspires.ftc.teamcode.util.EmergencyStop;
import org.firstinspires.ftc.teamcode.util.MotorErrorTracker;
import org.firstinspires.ftc.teamcode.util.MotorUtils;

/**
 * Companion runtime monitor for {@link RobotHardware} that manages:
 * <ul>
 *   <li>Global Emergency Stop polling and reset ({@link EmergencyStop})</li>
 *   <li>Centralized motor error publishing ({@link MotorErrorTracker})</li>
 *   <li>Driver Station HUD rendering ({@link DriverStationTelemetry})</li>
 * </ul>
 * <p>
 * Keeps {@link RobotHardware} untouched so FTC Code Utils can regenerate it
 * freely without losing Driver Station telemetry or E-Stop functionality.
 */
public class RobotMonitor {
    private final LinearOpMode opMode;
    private final RobotHardware robot;
    private VoltageSensor voltageSensor;
    private DriverStationTelemetry driverStationTelemetry;
    private double lastBatteryVoltage = 0.0;

    public RobotMonitor(LinearOpMode opMode, RobotHardware robot) {
        this.opMode = opMode;
        this.robot = robot;
    }

    /**
     * Clears stale error/E-Stop state, initializes {@link RobotHardware},
     * and renders the initial Driver Station telemetry frame.
     */
    public void init() {
        EmergencyStop.getInstance().resetAll();
        MotorErrorTracker.getInstance().clear();
        MotorUtils.clearAllMotorStates();

        robot.init();

        for (VoltageSensor sensor : opMode.hardwareMap.voltageSensor) {
            voltageSensor = sensor;
            lastBatteryVoltage = sensor.getVoltage();
            break;
        }

        String opModeName = opMode.getClass().getSimpleName();
        TelemetryServer.getInstance().setStarted(false);

        driverStationTelemetry = new DriverStationTelemetry(opMode.telemetry, opModeName);
        driverStationTelemetry.setRobotState("WAITING");
        driverStationTelemetry.render(
                opMode.getRuntime(),
                lastBatteryVoltage,
                robot.driveTrain,
                robot.flyWheel,
                robot.intake,
                robot.aimer
        );
        driverStationTelemetry.setExtra(
                "Match service",
                MatchPlaybackServer.getInstance().start(opMode.hardwareMap.appContext)
        );
        driverStationTelemetry.setExtra(
                "Telemetry service",
                TelemetryServer.getInstance().getServerStatus()
        );
    }

    /** Marks the OpMode as started in both TelemetryServer and DriverStationTelemetry. */
    public void start() {
        TelemetryServer.getInstance().setStarted(true);
        MatchRecorder.getInstance().start(opMode, robot);
        if (driverStationTelemetry != null) {
            driverStationTelemetry.setRobotState("RUNNING");
            driverStationTelemetry.setExtra("Match recording", MatchRecorder.getInstance().getStatus());
        }
    }

    /** Marks the OpMode as stopped and renders one final Driver Station frame. */
    public void stop() {
        MatchRecorder.getInstance().stop();
        TelemetryServer.getInstance().setStarted(false);
        TelemetryServer.getInstance().setCurrentTask("Stopped");
        if (driverStationTelemetry != null) {
            driverStationTelemetry.setRobotState("STOPPED");
            driverStationTelemetry.setCurrentTask("Stopped");
            driverStationTelemetry.setExtra("Match recording", MatchRecorder.getInstance().getStatus());
            driverStationTelemetry.render(
                    opMode.getRuntime(),
                    lastBatteryVoltage,
                    robot.driveTrain,
                    robot.flyWheel,
                    robot.intake,
                    robot.aimer
            );
        }
    }

    /** Updates the current task shown on both the Driver Station and TelemetryServer. */
    public void setCurrentTask(String task) {
        TelemetryServer.getInstance().setCurrentTask(task);
        if (driverStationTelemetry != null) {
            driverStationTelemetry.setCurrentTask(task);
        }
    }

    /** Adds or updates a custom key/value line on the Driver Station telemetry viewer. */
    public void setDriverStationExtra(String key, Object value) {
        if (driverStationTelemetry != null) {
            driverStationTelemetry.setExtra(key, value);
        }
    }

    public DriverStationTelemetry getDriverStationTelemetry() {
        return driverStationTelemetry;
    }

    /**
     * Polls both gamepads for global E-Stop trigger/reset gestures and enforces an
     * immediate power cutoff if global E-Stop is active.
     *
     * @return true if global E-Stop is currently active
     */
    public boolean pollEmergencyStop() {
        EmergencyStop emergencyStop = EmergencyStop.getInstance();
        emergencyStop.updateGamepadInputs(
                opMode.gamepad1.left_trigger,
                opMode.gamepad1.right_trigger,
                opMode.gamepad1.back,
                opMode.gamepad2.left_trigger,
                opMode.gamepad2.right_trigger,
                opMode.gamepad2.back
        );

        if (emergencyStop.isGlobalEStopped()) {
            robot.driveTrain.stopImmediately();
            robot.flyWheel.stop();
            robot.intake.setSpeed(0.0);
            if (driverStationTelemetry != null) {
                driverStationTelemetry.setRobotState("E-STOP");
            }
            TelemetryServer.getInstance().setRobotState("estop");
            return true;
        }

        if (driverStationTelemetry != null && opMode.opModeIsActive()) {
            driverStationTelemetry.setRobotState("RUNNING");
            TelemetryServer.getInstance().setRobotState("running");
        }
        return false;
    }

    /**
     * Polls E-Stop, calls {@link RobotHardware#updateAll()}, publishes motor error
     * and E-Stop snapshots to {@link TelemetryServer}, and renders the Driver
     * Station telemetry viewer. Call once per loop.
     */
    public void update() {
        pollEmergencyStop();
        robot.updateAll();

        if (voltageSensor != null) {
            lastBatteryVoltage = voltageSensor.getVoltage();
        }
        MatchRecorder.getInstance().record(opMode, robot, lastBatteryVoltage);

        double runtime = opMode.getRuntime();
        EmergencyStop emergencyStop = EmergencyStop.getInstance();
        TelemetryServer server = TelemetryServer.getInstance();
        server.setMotorErrors(MotorErrorTracker.getInstance().getActiveErrors());
        server.setEmergencyStop(
                emergencyStop.isGlobalEStopped(),
                emergencyStop.getGlobalReason(),
                emergencyStop.getActiveSubsystemEStops()
        );

        if (driverStationTelemetry != null) {
            driverStationTelemetry.setExtra("Match recording", MatchRecorder.getInstance().getStatus());
            driverStationTelemetry.render(
                    runtime,
                    lastBatteryVoltage,
                    robot.driveTrain,
                    robot.flyWheel,
                    robot.intake,
                    robot.aimer
            );
        }
    }
}
