package org.technodot.ftc.twentysix.robocore;

import com.qualcomm.robotcore.hardware.DcMotorEx;

public class DeviceExtake extends Device {

    private static DcMotorEx motorExtake;
    private static DcMotorEx motorTurret;

    @Override
    public void init() {
        motorExtake = h.get(DcMotorEx.class, "motorExtake");
        motorExtake.setDirection(DcMotorEx.Direction.FORWARD);
        motorExtake.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);

        motorTurret = h.get(DcMotorEx.class, "motorTurret");
        motorTurret.setDirection(DcMotorEx.Direction.FORWARD);
        motorTurret.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);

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
        motorTurret.setPower(0);
    }

    public static void setExtakeVelocity(double velocity) {
        motorExtake.setVelocity(velocity);
    }
}
