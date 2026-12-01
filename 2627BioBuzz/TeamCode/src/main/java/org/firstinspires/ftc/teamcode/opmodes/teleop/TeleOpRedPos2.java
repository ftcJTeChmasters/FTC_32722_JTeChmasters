package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * TeleOp Launcher: Red Alliance - Start Position 2.
 * <p>
 * Initializes odometry from the configured Red Position 2 pose.
 */
@TeleOp(name = "TeleOp - Red Start Pos 2", group = "TeleOp Launchers")
public class TeleOpRedPos2 extends TeleOpLauncher {
    public TeleOpRedPos2() { super(AllianceColor.RED, StartPosition.POS_2); }
}