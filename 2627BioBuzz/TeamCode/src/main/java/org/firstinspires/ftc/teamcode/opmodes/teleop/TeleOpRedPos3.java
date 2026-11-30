package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * TeleOp Launcher: Red Alliance - Start Position 3.
 * <p>
 * Start location: Near right corner from Red perspective (Red alliance wall, right side).
 * Coordinates: X=132", Y=132", Heading=180° (facing backward toward Blue wall).
 * <p>
 * Use this when starting in the right corner on the Red alliance side.
 */
@TeleOp(name = "TeleOp - Red Start Pos 3", group = "TeleOp Launchers")
public class TeleOpRedPos3 extends TeleOpLauncher {
    public TeleOpRedPos3() { super(AllianceColor.RED, StartPosition.POS_3); }
}