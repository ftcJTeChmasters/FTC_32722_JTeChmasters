package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.config.RobotConstants;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;
import org.firstinspires.ftc.teamcode.robot.debug.RobotMonitor;
import org.firstinspires.ftc.teamcode.robot.subsystems.DriveTrain;

public abstract class AutoLauncher extends LinearOpMode {
    public enum AllianceColor { BLUE, RED }
    public enum StartPosition { POS_1, POS_2, POS_3, UNKNOWN }

    private final AllianceColor allianceColor;
    private final StartPosition startPosition;

    protected final RobotHardware robot = new RobotHardware(this);
    protected final RobotMonitor monitor = new RobotMonitor(this, robot);

    protected AutoLauncher(AllianceColor allianceColor, StartPosition startPosition) {
        this.allianceColor = allianceColor;
        this.startPosition = startPosition;
    }

    protected DriveTrain.Waypoint getStartWaypoint() {
        double[] pose;
        if (allianceColor == AllianceColor.BLUE) {
            switch (startPosition) {
                case POS_1: pose = RobotConstants.BLUE_START_POS_1; break;
                case POS_2: pose = RobotConstants.BLUE_START_POS_2; break;
                case POS_3: pose = RobotConstants.BLUE_START_POS_3; break;
                default: pose = RobotConstants.BLUE_START_POS_UNK; break;
            }
        } else {
            switch (startPosition) {
                case POS_1: pose = RobotConstants.RED_START_POS_1; break;
                case POS_2: pose = RobotConstants.RED_START_POS_2; break;
                case POS_3: pose = RobotConstants.RED_START_POS_3; break;
                default: pose = RobotConstants.RED_START_POS_UNK; break;
            }
        }
        return DriveTrain.Waypoint.fromArray(pose, "Start_" + allianceColor + "_" + startPosition);
    }

    private DriveTrain.Waypoint getHiveApproachWaypoint() {
        double[] pose = allianceColor == AllianceColor.BLUE
                ? RobotConstants.BLUE_HIVE_APPROACH_POSE
                : RobotConstants.RED_HIVE_APPROACH_POSE;
        return DriveTrain.Waypoint.fromArray(pose, allianceColor + "HiveApproach");
    }

    private DriveTrain.Waypoint getFlowerApproachWaypoint() {
        double[] pose = allianceColor == AllianceColor.BLUE
                ? RobotConstants.BLUE_FLOWER_APPROACH_POSE
                : RobotConstants.RED_FLOWER_APPROACH_POSE;
        return DriveTrain.Waypoint.fromArray(pose, allianceColor + "FlowerApproach");
    }

    @Override
    public void runOpMode() {
        RobotConstants.TEAM_COLOR_BLUE = allianceColor == AllianceColor.BLUE;
        monitor.init();

        DriveTrain.Waypoint start = getStartWaypoint();
        boolean autoDriveReady = robot.driveTrain.initAutoDrive();
        boolean odometryReady = robot.driveTrain.getOdometry() != null;
        if (odometryReady) {
            robot.driveTrain.getOdometry().setPose(start.x, start.y, start.heading);
            String pose = String.format(
                    "Center X=%.1fcm Y=%.1fcm; heading=%.1f° (%s, toward field)",
                    start.x,
                    start.y,
                    start.heading,
                    allianceColor
            );
            monitor.setDriverStationExtra("Start pose", pose);
            telemetry.addLine("Start pose (robot center): " + pose);
        } else {
            monitor.setDriverStationExtra("AutoDriveError", "Odometry is not installed");
            telemetry.addLine("Autonomous unavailable: odometry is not installed.");
        }

        telemetry.addLine("Alliance: " + allianceColor);
        telemetry.addLine("Start position: " + startPosition);
        telemetry.update();

        waitForStart();
        if (!opModeIsActive()) {
            robot.driveTrain.stopImmediately();
            monitor.stop();
            return;
        }

        monitor.start();
        if (!autoDriveReady || !odometryReady) {
            monitor.setCurrentTask("Autonomous unavailable");
            monitor.update();
            robot.driveTrain.stopImmediately();
            monitor.stop();
            return;
        }

        runAutoRoutine();
        robot.driveTrain.stopImmediately();
        monitor.stop();
    }

    protected void runAutoRoutine() {
        DriveTrain.Waypoint start = getStartWaypoint();
        double departureX = start.x - Math.copySign(
                RobotConstants.AUTO_START_DEPARTURE_DISTANCE_CM,
                start.x
        );
        DriveTrain.Waypoint departure = new DriveTrain.Waypoint(
                departureX,
                start.y,
                start.heading,
                "ClearAllianceWall"
        );

        if (!driveToWaypoint(departure)) {
            return;
        }
        if (!driveToWaypoint(getHiveApproachWaypoint())) {
            return;
        }
        driveToWaypoint(getFlowerApproachWaypoint());
    }

    private boolean driveToWaypoint(DriveTrain.Waypoint waypoint) {
        monitor.setCurrentTask("Driving to " + waypoint.name);
        if (!robot.driveTrain.driveTo(waypoint)) {
            reportAutoDriveFailure(waypoint);
            return false;
        }

        while (robot.driveTrain.isAutoDriveActive() && opModeIsActive()) {
            robot.driveTrain.updateAutoDrive();
            monitor.update();
            monitor.setDriverStationExtra(
                    "Current pose",
                    String.format(
                            "X=%.1fcm Y=%.1fcm H=%.1f°",
                            robot.driveTrain.getPoseX(),
                            robot.driveTrain.getPoseY(),
                            robot.driveTrain.getHeadingDegrees()
                    )
            );
            monitor.setDriverStationExtra("Target", robot.driveTrain.getCurrentWaypointName());
        }

        if (!opModeIsActive()) {
            robot.driveTrain.stopAutoDrive();
            monitor.setCurrentTask("Autonomous stopped");
            return false;
        }
        if (robot.driveTrain.getLastAutoDriveResult() != DriveTrain.AutoDriveResult.SUCCESS) {
            reportAutoDriveFailure(waypoint);
            return false;
        }
        return true;
    }

    private void reportAutoDriveFailure(DriveTrain.Waypoint waypoint) {
        String error = robot.driveTrain.getLastAutoDriveError();
        monitor.setCurrentTask("Autonomous failed at " + waypoint.name);
        monitor.setDriverStationExtra("AutoDriveResult", robot.driveTrain.getLastAutoDriveResult().name());
        monitor.setDriverStationExtra("AutoDriveError", error);
        telemetry.addLine("Autonomous failed at " + waypoint.name + ": " + error);
        telemetry.update();
    }
}
