package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * Auto Launcher: Blue Alliance - Start Position 2.
 * <p>
 * Start location: Center of Blue alliance wall side.
 * Coordinates: X=12", Y=72", Heading=0° (facing forward toward Red wall).
 * <p>
 * Default routine: Start -> Blue Submersible -> Field Center -> Blue Wall Center
 */
@Autonomous(name = "Auto - Blue Start Pos 2", group = "Auto Launchers")
public class AutoBluePos2 extends AutoLauncher {
    public AutoBluePos2() { super(AllianceColor.BLUE, StartPosition.POS_2); }
}