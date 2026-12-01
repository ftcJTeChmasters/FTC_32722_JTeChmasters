package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * TeleOp Launcher: Red Alliance - Start Position Unknown.
 * <p>
 * Initializes odometry from the configured generic Red start pose.
 */
@TeleOp(name = "TeleOp - Red Start Pos Unk", group = "TeleOp Launchers")
public class TeleOpRedUnk extends TeleOpLauncher {
    public TeleOpRedUnk() { super(AllianceColor.RED, StartPosition.UNKNOWN); }
}