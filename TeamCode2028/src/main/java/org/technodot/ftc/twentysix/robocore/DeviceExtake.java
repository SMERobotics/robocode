package org.technodot.ftc.twentysix.robocore;

import com.qualcomm.robotcore.hardware.DcMotorEx;

public class DeviceExtake extends Device {

    // goBILDA 5203 Series 1:1 6000 RPM motor (28 ticks/rev)
    public static final double FLYWHEEL_TICKS_PER_REV = 28.0;

    private static DcMotorEx motorExtake;

    @Override
    public void init() {
        motorExtake = h.get(DcMotorEx.class, "motorExtake");
        motorExtake.setDirection(DcMotorEx.Direction.REVERSE);
        motorExtake.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);

        motorExtake.setVelocityPIDFCoefficients(3, 0.2, 0.05, 13);
    }

    @Override
    public void init_loop() {

    }

    @Override
    public void start() {
        motorExtake.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
    }

    @Override
    public void loop() {

    }

    @Override
    public void stop() {
        motorExtake.setPower(0);
    }

    public static void setVelocity(double velocity) {
        motorExtake.setVelocity(velocity);
    }

    /** Bulk-cached flywheel motor velocity in encoder ticks/s. */
    public static double getVelocityTicksPerSec() {
        return motorExtake != null ? motorExtake.getVelocity() : 0.0;
    }

    /** Bulk-cached flywheel angular velocity in rad/s (assuming 1:1 belt ratio). */
    public static double getVelocityRadPerSec() {
        return (getVelocityTicksPerSec() / FLYWHEEL_TICKS_PER_REV) * (2.0 * Math.PI);
    }
}
