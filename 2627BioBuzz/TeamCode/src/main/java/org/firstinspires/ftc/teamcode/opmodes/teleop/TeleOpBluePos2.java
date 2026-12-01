package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * TeleOp Launcher: Blue Alliance - Start Position 2.
 * <p>
 * Initializes odometry from the configured Blue Position 2 pose.
 */
@TeleOp(name = "TeleOp - Blue Start Pos 2", group = "TeleOp Launchers")
public class TeleOpBluePos2 extends TeleOpLauncher {
    public TeleOpBluePos2() { super(AllianceColor.BLUE, StartPosition.POS_2); }
}