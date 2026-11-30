package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * TeleOp Launcher: Red Alliance - Start Position 2.
 * <p>
 * Start location: Center of Red alliance wall side.
 * Coordinates: X=132", Y=72", Heading=180° (facing backward toward Blue wall).
 * <p>
 * Use this when starting in the center on the Red alliance side.
 */
@TeleOp(name = "TeleOp - Red Start Pos 2", group = "TeleOp Launchers")
public class TeleOpRedPos2 extends TeleOpLauncher {
    public TeleOpRedPos2() { super(AllianceColor.RED, StartPosition.POS_2); }
}