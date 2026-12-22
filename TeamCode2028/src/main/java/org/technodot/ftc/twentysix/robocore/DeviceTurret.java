package org.technodot.ftc.twentysix.robocore;

import com.qualcomm.robotcore.hardware.DcMotorEx;

public class DeviceTurret extends Device {

    private static DcMotorEx motorTurret;

    @Override
    public void init() {
        motorTurret = h.get(DcMotorEx.class, "motorTurret");
        motorTurret.setDirection(DcMotorEx.Direction.FORWARD);
        motorTurret.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
    }

    @Override
    public void init_loop() {}

    @Override
    public void start() {}

    @Override
    public void loop() {
        DeviceEncoder.read();

        t.addData("t_pos", DeviceEncoder.getPosition());
        t.addData("t_vel", DeviceEncoder.getVelocity());
        t.addData("t_err", DeviceEncoder.getSyncError());
        t.addData("t_chk", DeviceEncoder.isHealthy());
    }

    @Override
    public void stop() {
        motorTurret.setPower(0);
    }
}
