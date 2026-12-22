package org.technodot.ftc.twentysix.robocore;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.technodot.ftc.twentysix.Configuration;

import java.util.Arrays;
import java.util.List;
import java.util.function.Consumer;

public class DeviceIntake extends Device {

    private static DcMotorEx motorIntakeLeft, motorIntakeRight;
    private static List<DcMotorEx> intakeMotors;

    private static Servo servoIntake;
    private static double servoPosition = Configuration.INTAKE_FLOWER_POSITION_UP;

    @Override
    public void init() {
        motorIntakeLeft = h.get(DcMotorEx.class, "motorIntakeLeft");
        motorIntakeRight = h.get(DcMotorEx.class, "motorIntakeRight");
        intakeMotors = Arrays.asList(motorIntakeLeft, motorIntakeRight);

        forEachMotor(m -> m.setDirection(DcMotorEx.Direction.REVERSE));
        forEachMotor(m -> m.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT));

        servoIntake = h.get(Servo.class, "servoIntake");
    }

    @Override
    public void init_loop() {

    }

    @Override
    public void start() {
        forEachMotor(m -> m.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER));
        setFlowerUp();
    }

    @Override
    public void loop() {
        servoIntake.setPosition(servoPosition);
    }

    @Override
    public void stop() {
        setPower(0.0);
    }

    public static void setPower(double power) {
        forEachMotor(m -> m.setPower(power));
    }

    public static void setFlowerUp() {
        servoPosition = Configuration.INTAKE_FLOWER_POSITION_UP;
    }

    public static void setFlowerDown() {
        servoPosition = Configuration.INTAKE_FLOWER_POSITION_DOWN;
    }

    private static void forEachMotor(Consumer<DcMotorEx> action) {
        intakeMotors.forEach(action);
    }
}
