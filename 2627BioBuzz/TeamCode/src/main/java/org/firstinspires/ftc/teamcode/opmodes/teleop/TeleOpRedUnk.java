package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * TeleOp Launcher: Red Alliance - Start Position Unknown.
 * <p>
 * Starts in REL_ONLY (POSE_INVALID) until verified with the Cross/A hold corner check.
 */
@TeleOp(name = "TeleOp - Red Start Pos Unk", group = "TeleOp Launchers")
public class TeleOpRedUnk extends TeleOpLauncher {
    public TeleOpRedUnk() { super(AllianceColor.RED, StartPosition.UNKNOWN); }
}