package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * TeleOp Launcher: Red Alliance - Start Position 3.
 * <p>
 * Initializes odometry from the configured Red Position 3 pose.
 */
@TeleOp(name = "TeleOp - Red Start Pos 3", group = "TeleOp Launchers")
public class TeleOpRedPos3 extends TeleOpLauncher {
    public TeleOpRedPos3() { super(AllianceColor.RED, StartPosition.POS_3); }
}