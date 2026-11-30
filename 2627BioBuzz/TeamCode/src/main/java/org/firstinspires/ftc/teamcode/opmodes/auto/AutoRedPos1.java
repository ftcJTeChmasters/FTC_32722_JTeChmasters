package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * Auto Launcher: Red Alliance - Start Position 1.
 * <p>
 * Start location: Near left corner from Red perspective (Red alliance wall, left side).
 * Coordinates: X=132", Y=12", Heading=180° (facing backward toward Blue wall).
 * <p>
 * Default routine: Start -> Red Submersible -> Field Center -> Red Wall Center
 */
@Autonomous(name = "Auto - Red Start Pos 1", group = "Auto Launchers")
public class AutoRedPos1 extends AutoLauncher {
    public AutoRedPos1() { super(AllianceColor.RED, StartPosition.POS_1); }
}