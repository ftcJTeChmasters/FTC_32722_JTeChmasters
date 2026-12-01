package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * TeleOp Launcher: Red Alliance - Start Position 1.
 * <p>
 * Initializes odometry from the configured Red Position 1 pose.
 */
@TeleOp(name = "TeleOp - Red Start Pos 1", group = "TeleOp Launchers")
public class TeleOpRedPos1 extends TeleOpLauncher {
    public TeleOpRedPos1() { super(AllianceColor.RED, StartPosition.POS_1); }
}