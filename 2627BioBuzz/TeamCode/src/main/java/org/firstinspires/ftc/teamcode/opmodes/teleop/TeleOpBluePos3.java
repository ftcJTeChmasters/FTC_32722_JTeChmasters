package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * TeleOp Launcher: Blue Alliance - Start Position 3.
 * <p>
 * Start location: Near right corner of field (Blue alliance wall, right side).
 * Coordinates: X=12", Y=132", Heading=0° (facing forward toward Red wall).
 * <p>
 * Use this when starting in the right corner on the Blue alliance side.
 */
@TeleOp(name = "TeleOp - Blue Start Pos 3", group = "TeleOp Launchers")
public class TeleOpBluePos3 extends TeleOpLauncher {
    public TeleOpBluePos3() { super(AllianceColor.BLUE, StartPosition.POS_3); }
}