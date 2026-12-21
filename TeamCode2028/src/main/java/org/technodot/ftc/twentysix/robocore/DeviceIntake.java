package org.technodot.ftc.twentysix.robocore;

import com.qualcomm.robotcore.hardware.DcMotorEx;

import java.util.Arrays;
import java.util.List;
import java.util.function.Consumer;

public class DeviceIntake extends Device {

    private static DcMotorEx motorIntakeLeft, motorIntakeRight;
    private static List<DcMotorEx> intakeMotors;

    @Override
    public void init() {
        motorIntakeLeft = h.get(DcMotorEx.class, "motorIntakeLeft");
        motorIntakeRight = h.get(DcMotorEx.class, "motorIntakeRight");
        intakeMotors = Arrays.asList(motorIntakeLeft, motorIntakeRight);

        forEachMotor(m -> m.setDirection(DcMotorEx.Direction.REVERSE));
        forEachMotor(m -> m.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT));
    }

    @Override
    public void init_loop() {

    }

    @Override
    public void start() {
        forEachMotor(m -> m.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER));
    }

    @Override
    public void loop() {}

    @Override
    public void stop() {
        forEachMotor(m -> m.setPower(0));
    }

    public static void setIntakePower(double power) {
        forEachMotor(m -> m.setPower(power));
    }

    private static void forEachMotor(Consumer<DcMotorEx> action) {
        intakeMotors.forEach(action);
    }
}
