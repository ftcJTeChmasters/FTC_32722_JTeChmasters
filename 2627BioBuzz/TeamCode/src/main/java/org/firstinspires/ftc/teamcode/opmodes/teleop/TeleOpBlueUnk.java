package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * TeleOp Launcher: Blue Alliance - Start Position Unknown.
 * <p>
 * Initializes odometry from the configured generic Blue start pose.
 */
@TeleOp(name = "TeleOp - Blue Start Pos Unk", group = "TeleOp Launchers")
public class TeleOpBlueUnk extends TeleOpLauncher {
    public TeleOpBlueUnk() { super(AllianceColor.BLUE, StartPosition.UNKNOWN); }
}