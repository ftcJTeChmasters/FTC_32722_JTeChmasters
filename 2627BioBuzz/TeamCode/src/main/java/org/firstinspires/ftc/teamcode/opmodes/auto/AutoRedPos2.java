package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * Auto Launcher: Red Alliance - Start Position 2.
 * <p>
 * Start location: Center of Red alliance wall side.
 * Coordinates: X=132", Y=72", Heading=180° (facing backward toward Blue wall).
 * <p>
 * Default routine: Start -> Red Submersible -> Field Center -> Red Wall Center
 */
@Autonomous(name = "Auto - Red Start Pos 2", group = "Auto Launchers")
public class AutoRedPos2 extends AutoLauncher {
    public AutoRedPos2() { super(AllianceColor.RED, StartPosition.POS_2); }
}