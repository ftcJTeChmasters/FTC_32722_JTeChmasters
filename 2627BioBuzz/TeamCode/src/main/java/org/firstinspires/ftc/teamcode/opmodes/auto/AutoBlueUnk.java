package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * Auto Launcher: Blue Alliance - Start Position Unknown.
 * <p>
 * Start location: Generic safe start position (center-left).
 * Coordinates: X=24", Y=72", Heading=0° (facing forward toward Red wall).
 * <p>
 * Default routine: Start -> Blue Submersible -> Field Center -> Blue Wall Center
 */
@Autonomous(name = "Auto - Blue Start Pos Unk", group = "Auto Launchers")
public class AutoBlueUnk extends AutoLauncher {
    public AutoBlueUnk() { super(AllianceColor.BLUE, StartPosition.UNKNOWN); }
}