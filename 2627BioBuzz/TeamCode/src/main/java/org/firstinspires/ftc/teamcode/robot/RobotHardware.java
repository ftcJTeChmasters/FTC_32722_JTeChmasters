package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import org.firstinspires.ftc.teamcode.robot.debug.TelemetryServer;
import org.firstinspires.ftc.teamcode.robot.subsystems.Aimer;
import org.firstinspires.ftc.teamcode.robot.subsystems.BallFeeder;
import org.firstinspires.ftc.teamcode.robot.subsystems.DriveTrain;
import org.firstinspires.ftc.teamcode.robot.subsystems.FlyWheel;
import org.firstinspires.ftc.teamcode.robot.subsystems.Intake;
import org.firstinspires.ftc.teamcode.robot.BallLaunchSequence;

/**
 * Central access point for every robot subsystem.
 * Drivetrain poses and waypoints exposed through this hardware use the robot
 * center as their position, in field coordinates.
 *
 * Generated and maintained by FTC Code Utils. Starts TelemetryServer on
 * port 8000 and automatically publishes battery/gamepad state for the
 * Live Telemetry & Robot Debugger dashboard.
 */
public class RobotHardware {
    private static final int TELEMETRY_SERVER_PORT = 8000;

    private final LinearOpMode opMode;
    private VoltageSensor voltageSensor;

    public Aimer aimer;
    public BallFeeder ballFeeder;
    public DriveTrain driveTrain;
    public FlyWheel flyWheel;
    public Intake intake;
    public BallLaunchSequence launchSequence;

    public RobotHardware(LinearOpMode opMode) {
        this.opMode = opMode;
    }

    public void init() {
        aimer = new Aimer(opMode.hardwareMap);
        ballFeeder = new BallFeeder(opMode.hardwareMap);
        driveTrain = new DriveTrain(opMode.hardwareMap);
        flyWheel = new FlyWheel(opMode.hardwareMap);
        intake = new Intake(opMode.hardwareMap);
        launchSequence = new BallLaunchSequence(aimer, ballFeeder, driveTrain, flyWheel);

        TelemetryServer.getInstance().start(TELEMETRY_SERVER_PORT);
        TelemetryServer.getInstance().setOpModeName(opMode.getClass().getSimpleName());

        for (VoltageSensor sensor : opMode.hardwareMap.voltageSensor) {
            voltageSensor = sensor;
            break;
        }
    }

    public void updateAll() {
        aimer.update();
        driveTrain.update();
        flyWheel.update();
        intake.update();

        if (voltageSensor != null) {
            TelemetryServer.getInstance().setBatteryVoltage(voltageSensor.getVoltage());
        }
        TelemetryServer.getInstance().setRuntimeSeconds(opMode.getRuntime());
        TelemetryServer.getInstance().setGamepadState("gamepad1", opMode.gamepad1);
        TelemetryServer.getInstance().setGamepadState("gamepad2", opMode.gamepad2);
    }
}
