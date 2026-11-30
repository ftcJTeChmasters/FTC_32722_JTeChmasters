package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * Auto Launcher: Blue Alliance - Start Position 3.
 * <p>
 * Start location: Near right corner of field (Blue alliance wall, right side).
 * Coordinates: X=12", Y=132", Heading=0° (facing forward toward Red wall).
 * <p>
 * Default routine: Start -> Blue Submersible -> Field Center -> Blue Wall Center
 */
@Autonomous(name = "Auto - Blue Start Pos 3", group = "Auto Launchers")
public class AutoBluePos3 extends AutoLauncher {
    public AutoBluePos3() { super(AllianceColor.BLUE, StartPosition.POS_3); }
}