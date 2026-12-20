package org.technodot.ftc.twentysix.robocore;

import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.technodot.ftc.twentysix.Configuration;

import java.util.Arrays;
import java.util.List;

public class DeviceDrive extends Device {

    private static DcMotorEx motorFrontLeft, motorFrontRight, motorBackLeft, motorBackRight;
    private static List<DcMotorEx> drivetrainMotors;

    @Override
    public void init() {
        motorFrontLeft = h.get(DcMotorEx.class, "motorFrontLeft");
        motorFrontRight = h.get(DcMotorEx.class, "motorFrontRight");
        motorBackLeft = h.get(DcMotorEx.class, "motorBackLeft");
        motorBackRight = h.get(DcMotorEx.class, "motorBackRight");
        drivetrainMotors = Arrays.asList(motorFrontLeft, motorFrontRight, motorBackLeft, motorBackRight);

        motorFrontLeft.setDirection(DcMotorEx.Direction.FORWARD);
        motorFrontRight.setDirection(DcMotorEx.Direction.FORWARD);
        motorBackLeft.setDirection(DcMotorEx.Direction.FORWARD);
        motorBackRight.setDirection(DcMotorEx.Direction.REVERSE);
        drivetrainMotors.forEach(m -> m.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE));
    }

    @Override
    public void init_loop() {

    }

    @Override
    public void start() {
        drivetrainMotors.forEach(m -> m.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER));
    }

    @Override
    public void loop() {

    }

    @Override
    public void stop() {
        drivetrainMotors.forEach(m -> m.setPower(0));
    }

    public static void setRobotCentricDrive(double forward, double strafe, double rotate) {
        strafe *= Configuration.DRIVE_STRAFE_MULTIPLIER;

        double fl = forward + strafe + rotate;
        double fr = forward - strafe - rotate;
        double bl = forward - strafe + rotate;
        double br = forward + strafe - rotate;

        double max = Math.max(1.0, Math.max(Math.abs(fl), Math.max(Math.abs(fr), Math.max(Math.abs(bl), Math.abs(br)))));

        motorFrontLeft.setPower(fl / max * Configuration.DRIVE_SPEED_MULTIPLIER);
        motorFrontRight.setPower(fr / max * Configuration.DRIVE_SPEED_MULTIPLIER);
        motorBackLeft.setPower(bl / max * Configuration.DRIVE_SPEED_MULTIPLIER);
        motorBackRight.setPower(br / max * Configuration.DRIVE_SPEED_MULTIPLIER);
    }
}
