package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * TeleOp Launcher: Blue Alliance - Start Position 2.
 * <p>
 * Start location: Center of Blue alliance wall side.
 * Coordinates: X=12", Y=72", Heading=0° (facing forward toward Red wall).
 * <p>
 * Use this when starting in the center on the Blue alliance side.
 */
@TeleOp(name = "TeleOp - Blue Start Pos 2", group = "TeleOp Launchers")
public class TeleOpBluePos2 extends TeleOpLauncher {
    public TeleOpBluePos2() { super(AllianceColor.BLUE, StartPosition.POS_2); }
}