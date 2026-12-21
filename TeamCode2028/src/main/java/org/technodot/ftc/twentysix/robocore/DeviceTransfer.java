package org.technodot.ftc.twentysix.robocore;

import com.qualcomm.robotcore.hardware.Servo;

import org.technodot.ftc.twentysix.Configuration;

public class DeviceTransfer extends Device {

    private Servo servoTransfer;
    private static double transferPos = Configuration.INTAKE_TRANSFER_POSITION_CLOSED;

    @Override
    public void init() {
        servoTransfer = h.get(Servo.class, "servoTransfer");
    }

    @Override
    public void init_loop() {}

    @Override
    public void start() {
        setTransferClosed();
    }

    @Override
    public void loop() {
        servoTransfer.setPosition(transferPos);
    }

    @Override
    public void stop() {}

    public static void setTransferOpen() {
        transferPos = Configuration.INTAKE_TRANSFER_POSITION_OPEN;
    }

    public static void setTransferClosed() {
        transferPos = Configuration.INTAKE_TRANSFER_POSITION_CLOSED;
    }
}
