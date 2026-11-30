package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * Auto Launcher: Red Alliance - Start Position Unknown.
 * <p>
 * Start location: Generic safe start position (center-right).
 * Coordinates: X=120", Y=72", Heading=180° (facing backward toward Blue wall).
 * <p>
 * Default routine: Start -> Red Submersible -> Field Center -> Red Wall Center
 */
@Autonomous(name = "Auto - Red Start Pos Unk", group = "Auto Launchers")
public class AutoRedUnk extends AutoLauncher {
    public AutoRedUnk() { super(AllianceColor.RED, StartPosition.UNKNOWN); }
}