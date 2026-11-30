package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * Auto Launcher: Red Alliance - Start Position 3.
 * <p>
 * Start location: Near right corner from Red perspective (Red alliance wall, right side).
 * Coordinates: X=132", Y=132", Heading=180° (facing backward toward Blue wall).
 * <p>
 * Default routine: Start -> Red Submersible -> Field Center -> Red Wall Center
 */
@Autonomous(name = "Auto - Red Start Pos 3", group = "Auto Launchers")
public class AutoRedPos3 extends AutoLauncher {
    public AutoRedPos3() { super(AllianceColor.RED, StartPosition.POS_3); }
}