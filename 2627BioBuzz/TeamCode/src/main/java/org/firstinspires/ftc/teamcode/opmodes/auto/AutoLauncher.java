package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.config.RobotConstants;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;
import org.firstinspires.ftc.teamcode.robot.debug.RobotMonitor;
import org.firstinspires.ftc.teamcode.robot.subsystems.DriveTrain;
import org.firstinspires.ftc.teamcode.util.NonBlockingWait;

/**
 * Base class for Autonomous launchers.
 * <p>
 * All Auto launchers extend this class and specify their alliance color
 * and start position. The autonomous routine uses the odometry-based
 * auto-drive system to navigate the field.
 *
 * <h2>Usage</h2>
 * <pre>{@code
 * @Autonomous(name = "Auto - Blue Start Pos 1", group = "Auto Launchers")
 * public class AutoBluePos1 extends AutoLauncher {
 *     public AutoBluePos1() { super(AllianceColor.BLUE, StartPosition.POS_1); }
 * }
 * }</pre>
 *
 * <h2>Available Start Positions</h2>
 * <ul>
 *   <li>{@link StartPosition#POS_1} - Loading zone left edge</li>
 *   <li>{@link StartPosition#POS_2} - Loading zone center</li>
 *   <li>{@link StartPosition#POS_3} - Loading zone right edge</li>
 *   <li>{@link StartPosition#UNKNOWN} - Generic safe start in loading zone</li>
 * </ul>
 *
 * <h2>Alliance Colors</h2>
 * <ul>
 *   <li>{@link AllianceColor#BLUE} - Blue alliance</li>
 *   <li>{@link AllianceColor#RED} - Red alliance</li>
 * </ul>
 *
 * <h2>Auto Routine</h2>
 * The default routine (BIOBUZZ 2026-27):
 * <ol>
 *   <li>Initialize odometry at the start position (loading zone)</li>
 *   <li>Drive to the alliance hive cell to score</li>
 *   <li>Drive to the field center</li>
 *   <li>Drive to the alliance flower</li>
 * </ol>
 * Override {@link #runAutoRoutine()} to customize the routine.
 */
public abstract class AutoLauncher extends LinearOpMode {

    /** Alliance color enumeration. */
    public enum AllianceColor { BLUE, RED }

    /** Start position enumeration. */
    public enum StartPosition { POS_1, POS_2, POS_3, UNKNOWN }

    private final AllianceColor allianceColor;
    private final StartPosition startPosition;

    protected final RobotHardware robot = new RobotHardware(this);
    protected final RobotMonitor monitor = new RobotMonitor(this, robot);
    protected final NonBlockingWait wait = new NonBlockingWait();

    /**
     * Creates a new Auto launcher with the specified alliance and start position.
     *
     * @param allianceColor the alliance color (BLUE or RED)
     * @param startPosition the start position (POS_1, POS_2, POS_3, or UNKNOWN)
     */
    protected AutoLauncher(AllianceColor allianceColor, StartPosition startPosition) {
        this.allianceColor = allianceColor;
        this.startPosition = startPosition;
    }

    /**
     * Gets the start position waypoint for the configured alliance and position.
     *
     * @return the start position waypoint, or null if not configured
     */
    protected DriveTrain.Waypoint getStartWaypoint() {
        double[] pos;
        switch (allianceColor) {
            case BLUE:
                switch (startPosition) {
                    case POS_1: pos = RobotConstants.BLUE_START_POS_1; break;
                    case POS_2: pos = RobotConstants.BLUE_START_POS_2; break;
                    case POS_3: pos = RobotConstants.BLUE_START_POS_3; break;
                    default: pos = RobotConstants.BLUE_START_POS_UNK; break;
                }
                break;
            case RED:
                switch (startPosition) {
                    case POS_1: pos = RobotConstants.RED_START_POS_1; break;
                    case POS_2: pos = RobotConstants.RED_START_POS_2; break;
                    case POS_3: pos = RobotConstants.RED_START_POS_3; break;
                    default: pos = RobotConstants.RED_START_POS_UNK; break;
                }
                break;
            default:
                return null;
        }
        return DriveTrain.Waypoint.fromArray(pos, "StartPos_" + allianceColor + "_" + startPosition);
    }

    /**
     * Gets the alliance hive cell waypoint for scoring.
     */
    protected DriveTrain.Waypoint getHiveCellWaypoint() {
        if (allianceColor == AllianceColor.BLUE) {
            return DriveTrain.Waypoint.fromArray(RobotConstants.BLUE_HIVE_CELL, "BlueHiveCell");
        } else {
            return DriveTrain.Waypoint.fromArray(RobotConstants.RED_HIVE_CELL, "RedHiveCell");
        }
    }

    /**
     * Gets the field center waypoint.
     */
    protected DriveTrain.Waypoint getFieldCenterWaypoint() {
        return DriveTrain.Waypoint.fromArray(RobotConstants.FIELD_CENTER, "FieldCenter");
    }

    /**
     * Gets the alliance flower waypoint.
     */
    protected DriveTrain.Waypoint getAllianceFlowerWaypoint() {
        if (allianceColor == AllianceColor.BLUE) {
            return DriveTrain.Waypoint.fromArray(RobotConstants.BLUE_FLOWER, "BlueFlower");
        } else {
            return DriveTrain.Waypoint.fromArray(RobotConstants.RED_FLOWER, "RedFlower");
        }
    }

    /**
     * Gets the alliance loading zone waypoint.
     */
    protected DriveTrain.Waypoint getLoadingZoneWaypoint() {
        if (allianceColor == AllianceColor.BLUE) {
            return DriveTrain.Waypoint.fromArray(RobotConstants.BLUE_LOADING_ZONE, "BlueLoadingZone");
        } else {
            return DriveTrain.Waypoint.fromArray(RobotConstants.RED_LOADING_ZONE, "RedLoadingZone");
        }
    }

    @Override
    public void runOpMode() {
        // Set the team color
        RobotConstants.TEAM_COLOR_BLUE = (allianceColor == AllianceColor.BLUE);

        monitor.init();

        // Initialize auto-drive system
        robot.driveTrain.initAutoDrive();

        // Get start position and set odometry
        DriveTrain.Waypoint startWaypoint = getStartWaypoint();
        if (startWaypoint != null && robot.driveTrain.getOdometry() != null) {
            robot.driveTrain.getOdometry().setPose(startWaypoint.x, startWaypoint.y, startWaypoint.heading);
            monitor.setDriverStationExtra("StartPose", String.format("X=%.0f Y=%.0f H=%.0f", startWaypoint.x, startWaypoint.y, startWaypoint.heading));
        }

        // Log configuration
        telemetry.addLine(String.format("=== Auto Launcher ==="));
        telemetry.addLine(String.format("Alliance: %s", allianceColor));
        telemetry.addLine(String.format("Start Position: %s", startPosition));
        if (startWaypoint != null) {
            telemetry.addLine(String.format("Start Pose: X=%.0f Y=%.0f H=%.0f°", startWaypoint.x, startWaypoint.y, startWaypoint.heading));
        }
        telemetry.update();

        waitForStart();
        monitor.start();

        // Run the autonomous routine
        runAutoRoutine();

        robot.driveTrain.stopImmediately();
        monitor.stop();
    }

    /**
     * Override this method to define the autonomous routine.
     * The default implementation runs a sample routine.
     */
    protected void runAutoRoutine() {
        // Default routine (BIOBUZZ 2026-27): Start -> Hive Cell -> Field Center -> Alliance Flower
        DriveTrain.Waypoint hiveCell = getHiveCellWaypoint();
        DriveTrain.Waypoint center = getFieldCenterWaypoint();
        DriveTrain.Waypoint flower = getAllianceFlowerWaypoint();

        if (hiveCell != null) {
            monitor.setCurrentTask("Driving to Hive Cell");
            if (!driveToWaypoint(hiveCell)) return;
        }

        if (center != null) {
            monitor.setCurrentTask("Driving to Field Center");
            if (!driveToWaypoint(center)) return;
        }

        if (flower != null) {
            monitor.setCurrentTask("Driving to Alliance Flower");
            driveToWaypoint(flower);
        }
    }

    /**
     * Drives to a waypoint using the auto-drive system.
     * Blocks until the waypoint is reached or a fault occurs.
     *
     * @param waypoint the target waypoint
     * @return true if waypoint reached successfully, false otherwise
     */
    protected boolean driveToWaypoint(DriveTrain.Waypoint waypoint) {
        if (!robot.driveTrain.driveTo(waypoint)) {
            return reportAutoDriveFailure();
        }

        while (robot.driveTrain.isAutoDriveActive() && opModeIsActive()) {
            robot.driveTrain.updateAutoDrive();
            monitor.update();

            // Show progress on telemetry
            double currentX = robot.driveTrain.getPoseX();
            double currentY = robot.driveTrain.getPoseY();
            monitor.setDriverStationExtra("CurrentPose", String.format("X=%.0f Y=%.0f", currentX, currentY));
            monitor.setDriverStationExtra("TargetWP", robot.driveTrain.getCurrentWaypointName());
        }

        // Check result
        DriveTrain.AutoDriveResult result = robot.driveTrain.getLastAutoDriveResult();
        if (result != DriveTrain.AutoDriveResult.SUCCESS) {
            return reportAutoDriveFailure();
        }

        return true;
    }

    private boolean reportAutoDriveFailure() {
        monitor.setCurrentTask("Auto-drive failed");
        monitor.setDriverStationExtra("AutoDriveResult", robot.driveTrain.getLastAutoDriveResult().name());
        monitor.setDriverStationExtra("AutoDriveError", robot.driveTrain.getLastAutoDriveError());
        monitor.update();
        return false;
    }

    /**
     * Drives through a sequence of waypoints.
     *
     * @param waypoints the waypoints to follow in order
     * @return true if all waypoints reached successfully
     */
    protected boolean driveThroughWaypoints(DriveTrain.Waypoint... waypoints) {
        for (DriveTrain.Waypoint wp : waypoints) {
            if (wp == null) continue;
            if (!driveToWaypoint(wp)) {
                return false;
            }
        }
        return true;
    }
}