package org.firstinspires.ftc.teamcode.robot.control;

import org.firstinspires.ftc.teamcode.config.RobotConstants;

/**
 * Compares driven-wheel encoder speeds with the odometry/IMU motion estimate
 * and smoothly scales all wheel powers when sustained slip is detected.
 */
public final class TractionControl {
    private boolean enabled;
    private boolean slipping;
    private boolean sensorDataValid = true;
    private double powerScale = 1.0;
    private double slipRatio;
    private long slipStartedAtMillis;
    private long lastSlipMillis;

    public void setEnabled(boolean enabled) {
        this.enabled = enabled;
        if (!enabled) {
            slipping = false;
        }
    }

    public boolean isEnabled() {
        return enabled;
    }

    public boolean isSlipping() {
        return slipping;
    }

    public double getPowerScale() {
        return powerScale;
    }

    public double getSlipRatio() {
        return slipRatio;
    }

    public boolean isSensorDataValid() {
        return sensorDataValid;
    }

    public void update(
            double[] measuredWheelSpeeds,
            double[] expectedWheelSpeeds,
            double commandedPower,
            boolean odometryReliable,
            double deltaTimeSeconds,
            long nowMillis
    ) {
        if (!enabled || !odometryReliable
                || measuredWheelSpeeds == null || expectedWheelSpeeds == null
                || measuredWheelSpeeds.length != 4
                || expectedWheelSpeeds.length != 4) {
            slipping = false;
            slipStartedAtMillis = 0L;
            slipRatio = 0.0;
            sensorDataValid = odometryReliable
                    && measuredWheelSpeeds != null && measuredWheelSpeeds.length == 4
                    && expectedWheelSpeeds != null && expectedWheelSpeeds.length == 4;
            powerScale = approach(
                    powerScale,
                    1.0,
                    RobotConstants.TRACTION_RECOVERY_PER_SECOND
                            * Math.max(0.0, deltaTimeSeconds)
            );
            return;
        }

        for (int index = 0; index < measuredWheelSpeeds.length; index++) {
            if (!Double.isFinite(measuredWheelSpeeds[index])
                    || !Double.isFinite(expectedWheelSpeeds[index])) {
                slipping = false;
                slipStartedAtMillis = 0L;
                slipRatio = 0.0;
                sensorDataValid = false;
                powerScale = approach(
                        powerScale,
                        1.0,
                        RobotConstants.TRACTION_RECOVERY_PER_SECOND
                                * Math.max(0.0, deltaTimeSeconds)
                );
                return;
            }
        }
        sensorDataValid = true;

        double maximumSlipRatio = 0.0;
        boolean moving = Math.abs(commandedPower) >= RobotConstants.TRACTION_MIN_DRIVE_POWER;
        if (moving) {
            for (int index = 0; index < measuredWheelSpeeds.length; index++) {
                double measured = Math.abs(measuredWheelSpeeds[index]);
                double expected = Math.abs(expectedWheelSpeeds[index]);
                if (Math.max(measured, expected)
                        < RobotConstants.TRACTION_MIN_ENCODER_SPEED_TICKS_PER_SECOND) {
                    continue;
                }
                double denominator = Math.max(
                        RobotConstants.TRACTION_MIN_ENCODER_SPEED_TICKS_PER_SECOND,
                        Math.max(measured, expected)
                );
                maximumSlipRatio = Math.max(maximumSlipRatio, Math.abs(measured - expected) / denominator);
            }
        }
        slipRatio = maximumSlipRatio;

        if (moving && maximumSlipRatio >= RobotConstants.TRACTION_SLIP_RATIO_THRESHOLD) {
            if (slipStartedAtMillis == 0L) {
                slipStartedAtMillis = nowMillis;
            }
            if (nowMillis - slipStartedAtMillis >= RobotConstants.TRACTION_SLIP_CONFIRMATION_MS) {
                slipping = true;
                lastSlipMillis = nowMillis;
            }
        } else {
            slipStartedAtMillis = 0L;
            if (nowMillis - lastSlipMillis >= RobotConstants.TRACTION_RECOVERY_DELAY_MS) {
                slipping = false;
            }
        }

        double targetScale = 1.0;
        if (slipping) {
            targetScale = Math.min(
                    1.0,
                    Math.max(
                            RobotConstants.TRACTION_MIN_POWER_SCALE,
                            1.0 - (maximumSlipRatio - RobotConstants.TRACTION_SLIP_RATIO_THRESHOLD)
                                    * RobotConstants.TRACTION_SLIP_RESPONSE_GAIN
                    )
            );
        }
        double rate = targetScale < powerScale
                ? RobotConstants.TRACTION_REDUCTION_PER_SECOND
                : RobotConstants.TRACTION_RECOVERY_PER_SECOND;
        powerScale = approach(powerScale, targetScale, rate * Math.max(0.0, deltaTimeSeconds));
    }

    private static double approach(double current, double target, double maximumChange) {
        if (Math.abs(target - current) <= maximumChange) {
            return target;
        }
        return current + Math.copySign(maximumChange, target - current);
    }
}
