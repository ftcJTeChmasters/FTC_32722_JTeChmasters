package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * TeleOp Launcher: Red Alliance - Start Position 1.
 * <p>
 * Start location: Near left corner from Red perspective (Red alliance wall, left side).
 * Coordinates: X=132", Y=12", Heading=180° (facing backward toward Blue wall).
 * <p>
 * Use this when starting in the left corner on the Red alliance side.
 */
@TeleOp(name = "TeleOp - Red Start Pos 1", group = "TeleOp Launchers")
public class TeleOpRedPos1 extends TeleOpLauncher {
    public TeleOpRedPos1() { super(AllianceColor.RED, StartPosition.POS_1); }
}