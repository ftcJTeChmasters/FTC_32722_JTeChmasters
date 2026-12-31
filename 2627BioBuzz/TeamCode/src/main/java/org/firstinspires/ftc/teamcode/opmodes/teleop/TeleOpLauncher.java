package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.config.RobotConstants;

/**
 * Base class for TeleOp launchers.
 * <p>
 * All TeleOp launchers extend this class and only need to specify their
 * alliance color and start position. The actual control logic is shared.
 *
 * <h2>Usage</h2>
 * <pre>{@code
 * @TeleOp(name = "TeleOp - Blue Start Pos 1", group = "TeleOp Launchers")
 * public class TeleOpBluePos1 extends TeleOpLauncher {
 *     public TeleOpBluePos1() { super(AllianceColor.BLUE, StartPosition.POS_1); }
 * }
 * }</pre>
 *
 * <h2>Available Start Positions</h2>
 * <ul>
 *   <li>{@link StartPosition#POS_1}, {@link StartPosition#POS_2}, {@link StartPosition#POS_3}</li>
 *   <li>{@link StartPosition#UNKNOWN} - configured generic start pose</li>
 * </ul>
 * The matching {@link RobotConstants} pose is applied to odometry before the
 * OpMode starts; it does not physically move the robot to that position.
 *
 * <h2>Alliance Colors</h2>
 * <ul>
 *   <li>{@link AllianceColor#BLUE} - Blue alliance</li>
 *   <li>{@link AllianceColor#RED} - Red alliance</li>
 * </ul>
 */
public abstract class TeleOpLauncher extends DriverControlled {

    /** Alliance color enumeration. */
    public enum AllianceColor { BLUE, RED }

    /** Start position enumeration. */
    public enum StartPosition { POS_1, POS_2, POS_3, UNKNOWN }

    private final AllianceColor allianceColor;
    private final StartPosition startPosition;

    /**
     * Creates a new TeleOp launcher with the specified alliance and start position.
     *
     * @param allianceColor the alliance color (BLUE or RED)
     * @param startPosition the start position (POS_1, POS_2, POS_3, or UNKNOWN)
     */
    protected TeleOpLauncher(AllianceColor allianceColor, StartPosition startPosition) {
        this.allianceColor = allianceColor;
        this.startPosition = startPosition;
    }

    @Override
    protected double[] getConfiguredStartPose() {
        if (allianceColor == AllianceColor.BLUE) {
            switch (startPosition) {
                case POS_1: return RobotConstants.BLUE_START_POS_1;
                case POS_2: return RobotConstants.BLUE_START_POS_2;
                case POS_3: return RobotConstants.BLUE_START_POS_3;
                default: return RobotConstants.BLUE_START_POS_UNK;
            }
        }

        switch (startPosition) {
            case POS_1: return RobotConstants.RED_START_POS_1;
            case POS_2: return RobotConstants.RED_START_POS_2;
            case POS_3: return RobotConstants.RED_START_POS_3;
            default: return RobotConstants.RED_START_POS_UNK;
        }
    }

    @Override
    protected boolean isStartPoseValid() {
        return startPosition != StartPosition.UNKNOWN;
    }

    @Override
    public void runOpMode() {
        // Set the team color before initialization
        RobotConstants.TEAM_COLOR_BLUE = (allianceColor == AllianceColor.BLUE);

        // Log the configuration for debugging
        telemetry.addLine(String.format("=== TeleOp Launcher ==="));
        telemetry.addLine(String.format("Alliance: %s", allianceColor));
        telemetry.addLine(String.format("Start Position: %s%s", startPosition,
                isStartPoseValid() ? "" : " (REL_ONLY)"));
        telemetry.addLine(String.format("Team Color BLUE: %s", RobotConstants.TEAM_COLOR_BLUE));
        telemetry.update();

        // Call parent runOpMode which contains all the actual logic
        super.runOpMode();
    }
}