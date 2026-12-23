package org.technodot.ftc.twentysix.tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "CalibrateTransferServo", group = "TechnoCode")
public class CalibrateTransferServo extends OpMode {

    private Servo servoIntake;

    private double position = 0.0;

    @Override
    public void init() {
        servoIntake = hardwareMap.get(Servo.class, "servoTransfer");
    }

    @Override
    public void init_loop() {

    }

    @Override
    public void start() {

    }

    @Override
    public void loop() {
        if (gamepad1.dpadUpWasPressed()) position += 0.1;
        if (gamepad1.dpadDownWasPressed()) position -= 0.1;
        if (gamepad1.dpadRightWasPressed()) position += 0.01;
        if (gamepad1.dpadLeftWasPressed()) position -= 0.01;

        servoIntake.setPosition(position);

        telemetry.addData("pos", position);
        telemetry.update();
    }

    @Override
    public void stop() {

    }
}
