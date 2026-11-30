package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * Auto Launcher: Blue Alliance - Start Position 1.
 * <p>
 * Start location: Near left corner of field (Blue alliance wall, left side).
 * Coordinates: X=12", Y=12", Heading=0° (facing forward toward Red wall).
 * <p>
 * Default routine: Start -> Blue Submersible -> Field Center -> Blue Wall Center
 */
@Autonomous(name = "Auto - Blue Start Pos 1", group = "Auto Launchers")
public class AutoBluePos1 extends AutoLauncher {
    public AutoBluePos1() { super(AllianceColor.BLUE, StartPosition.POS_1); }
}