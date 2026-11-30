package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * TeleOp Launcher: Red Alliance - Start Position Unknown.
 * <p>
 * Start location: Generic safe start position (center-right).
 * Coordinates: X=120", Y=72", Heading=180° (facing backward toward Blue wall).
 * <p>
 * Use this when the exact start position is unknown or for practice matches.
 */
@TeleOp(name = "TeleOp - Red Start Pos Unk", group = "TeleOp Launchers")
public class TeleOpRedUnk extends TeleOpLauncher {
    public TeleOpRedUnk() { super(AllianceColor.RED, StartPosition.UNKNOWN); }
}