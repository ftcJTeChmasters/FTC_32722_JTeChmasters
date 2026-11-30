package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * TeleOp Launcher: Blue Alliance - Start Position 1.
 * <p>
 * Start location: Near left corner of field (Blue alliance wall, left side).
 * Coordinates: X=12", Y=12", Heading=0° (facing forward toward Red wall).
 * <p>
 * Use this when starting in the left corner on the Blue alliance side.
 */
@TeleOp(name = "TeleOp - Blue Start Pos 1", group = "TeleOp Launchers")
public class TeleOpBluePos1 extends TeleOpLauncher {
    public TeleOpBluePos1() { super(AllianceColor.BLUE, StartPosition.POS_1); }
}