package org.technodot.ftc.twentysix.robocore;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.technodot.ftc.twentysix.Configuration;

import java.util.Arrays;
import java.util.List;

public class DeviceIntake extends Device {

    private static DcMotorEx motorIntakeLeft, motorIntakeRight;
    private static List<DcMotorEx> intakeMotors;

    private static Servo servoTransfer;

    private static double transferPos = Configuration.INTAKE_TRANSFER_POSITION_CLOSED;

    @Override
    public void init() {
        motorIntakeLeft = h.get(DcMotorEx.class, "motorIntakeLeft");
        motorIntakeRight = h.get(DcMotorEx.class, "motorIntakeRight");
        intakeMotors = Arrays.asList(motorIntakeLeft, motorIntakeRight);

        motorIntakeLeft.setDirection(DcMotorEx.Direction.REVERSE);
        motorIntakeRight.setDirection(DcMotorEx.Direction.REVERSE);
        intakeMotors.forEach(m -> m.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT));

        servoTransfer = h.get(Servo.class, "servoTransfer");
    }

    @Override
    public void init_loop() {

    }

    @Override
    public void start() {
        intakeMotors.forEach(m -> m.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER));

        transferPos = Configuration.INTAKE_TRANSFER_POSITION_CLOSED;
    }

    @Override
    public void loop() {
        servoTransfer.setPosition(transferPos);
    }

    @Override
    public void stop() {
        intakeMotors.forEach(m -> m.setPower(0));
    }

    public static void setIntakePower(double power) {
        intakeMotors.forEach(m -> m.setPower(power));
    }

    public static void setTransferOpen() {
        transferPos = Configuration.INTAKE_TRANSFER_POSITION_OPEN;
    }

    public static void setTransferClosed() {
        transferPos = Configuration.INTAKE_TRANSFER_POSITION_CLOSED;
    }
}
