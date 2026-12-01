package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * TeleOp Launcher: Blue Alliance - Start Position 1.
 * <p>
 * Initializes odometry from the configured Blue Position 1 pose.
 */
@TeleOp(name = "TeleOp - Blue Start Pos 1", group = "TeleOp Launchers")
public class TeleOpBluePos1 extends TeleOpLauncher {
    public TeleOpBluePos1() { super(AllianceColor.BLUE, StartPosition.POS_1); }
}