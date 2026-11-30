package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * TeleOp Launcher: Blue Alliance - Start Position Unknown.
 * <p>
 * Start location: Generic safe start position (center-left).
 * Coordinates: X=24", Y=72", Heading=0° (facing forward toward Red wall).
 * <p>
 * Use this when the exact start position is unknown or for practice matches.
 */
@TeleOp(name = "TeleOp - Blue Start Pos Unk", group = "TeleOp Launchers")
public class TeleOpBlueUnk extends TeleOpLauncher {
    public TeleOpBlueUnk() { super(AllianceColor.BLUE, StartPosition.UNKNOWN); }
}