package org.firstinspires.ftc.teamcode.robot.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.config.HardwareNames;
import org.firstinspires.ftc.teamcode.config.RobotConstants;

/**
 * Owns the ball pusher and early-entry stopper servos.
 */
public class BallFeeder {
    private final Servo ballPusherServo;
    private final Servo earlyStopperServo;

    public BallFeeder(HardwareMap hardwareMap) {
        ballPusherServo = hardwareMap.get(Servo.class, HardwareNames.BALL_PUSHER_SERVO);
        earlyStopperServo = hardwareMap.get(Servo.class, HardwareNames.EARLY_STOPPER_SERVO);
        reset();
    }

    /** Moves the pusher to its configured staging position. */
    public void stagePusher() {
        ballPusherServo.setPosition(RobotConstants.BALL_PUSHER_STAGE_POSITION);
    }

    /** Fully extends the pusher to feed one ball into the flywheel. */
    public void pushBall() {
        ballPusherServo.setPosition(RobotConstants.BALL_PUSHER_FULL_POSITION);
    }

    /** Retracts the pusher to its configured resting position. */
    public void retractPusher() {
        ballPusherServo.setPosition(RobotConstants.BALL_PUSHER_START_POSITION);
    }

    /** Opens the stopper so the staged ball can enter the feed path. */
    public void releaseEarlyStopper() {
        earlyStopperServo.setPosition(RobotConstants.EARLY_STOPPER_OPEN_POSITION);
    }

    /** Closes the stopper to keep the next ball from entering early. */
    public void closeEarlyStopper() {
        earlyStopperServo.setPosition(RobotConstants.EARLY_STOPPER_CLOSED_POSITION);
    }

    /** Returns both feed servos to their configured safe starting positions. */
    public void reset() {
        retractPusher();
        closeEarlyStopper();
    }
}
