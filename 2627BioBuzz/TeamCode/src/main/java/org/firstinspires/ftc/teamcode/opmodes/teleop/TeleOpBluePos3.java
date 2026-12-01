package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * TeleOp Launcher: Blue Alliance - Start Position 3.
 * <p>
 * Initializes odometry from the configured Blue Position 3 pose.
 */
@TeleOp(name = "TeleOp - Blue Start Pos 3", group = "TeleOp Launchers")
public class TeleOpBluePos3 extends TeleOpLauncher {
    public TeleOpBluePos3() { super(AllianceColor.BLUE, StartPosition.POS_3); }
}