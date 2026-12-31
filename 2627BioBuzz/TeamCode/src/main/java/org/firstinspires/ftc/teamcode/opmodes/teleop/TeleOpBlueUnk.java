package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * TeleOp Launcher: Blue Alliance - Start Position Unknown.
 * <p>
 * Starts in REL_ONLY (POSE_INVALID) until verified with the Cross/A hold corner check.
 */
@TeleOp(name = "TeleOp - Blue Start Pos Unk", group = "TeleOp Launchers")
public class TeleOpBlueUnk extends TeleOpLauncher {
    public TeleOpBlueUnk() { super(AllianceColor.BLUE, StartPosition.UNKNOWN); }
}