package org.technodot.ftc.twentysix.robocore;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.technodot.ftc.twentysix.Configuration;
import org.technodot.ftc.twentysix.roboctrl.TurretController;

public class DeviceTurret extends Device {

    private static DcMotorEx motorTurret;
    private static VoltageSensor voltageSensor;
    private static TurretController controller;

    private static double heading = 0.0; // [0, 360) deg
    private static boolean enabled = true;

    @Override
    public void init() {
        motorTurret = h.get(DcMotorEx.class, "motorTurret");
        motorTurret.setDirection(DcMotorEx.Direction.FORWARD);
        motorTurret.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        motorTurret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motorTurret.setPower(0.0);

        voltageSensor = null;
        for (VoltageSensor vs : h.voltageSensor) {
            if (vs != null) {
                voltageSensor = vs;
                break;
            }
        }

        controller = new TurretController(Configuration.buildTurretParams());
        controller.setTargetHeadingDeg(heading);
    }

    @Override
    public void init_loop() {
    }

    @Override
    public void start() {
        motorTurret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motorTurret.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        controller.reset();
        controller.setTargetHeadingDeg(heading);
    }

    @Override
    public void loop() {
        DeviceEncoder.read();

        if (!enabled) {
            motorTurret.setPower(0.0);
        } else {
            boolean motorEncAvail = Configuration.TURRET_MOTOR_ENCODER_CONNECTED;
            double motorPosDeg = motorEncAvail
                    ? motorTurret.getCurrentPosition() / TurretController.MOTOR_TICKS_PER_TURRET_DEG
                    : 0.0;
            double motorVelDegPerSec = motorEncAvail
                    ? motorTurret.getVelocity() / TurretController.MOTOR_TICKS_PER_TURRET_DEG
                    : 0.0;
            double busVoltage = (voltageSensor != null) ? voltageSensor.getVoltage() : 12.0;
            double flywheelVelRadS = DeviceExtake.getVelocityRadPerSec();

            double power = controller.update(
                    DeviceEncoder.getPosition(),
                    DeviceEncoder.getVelocity(),
                    DeviceEncoder.isHealthy(),
                    motorPosDeg,
                    motorVelDegPerSec,
                    motorEncAvail,
                    busVoltage,
                    flywheelVelRadS,
                    DeviceEncoder.getDt()
            );
            motorTurret.setPower(power);
        }

        t.addData("t_pos", "%.2f", DeviceEncoder.getPosition());
        t.addData("t_tgt", "%.2f", controller.getResolvedTargetDeg());
        t.addData("t_err", "%.2f", controller.getErrorDeg());
        t.addData("t_vel", "%.1f", controller.getEstimatedVelocityDegPerSec());
        t.addData("t_vd", "%.2f", controller.getEstimatedDisturbanceVolts());
        t.addData("t_mode", controller.getMode());
        t.addData("t_chk", DeviceEncoder.isHealthy());
    }

    @Override
    public void stop() {
        if (motorTurret != null) {
            motorTurret.setPower(0.0);
        }
    }

    /** Sets wrapped turret heading target in [0, 360) degrees (0 = forward, CW = +). */
    public static void setHeadingTarget(double headingTarget) {
        heading = TurretController.wrap360(headingTarget);
        if (controller != null) {
            controller.setTargetHeadingDeg(heading);
        }
    }

    public static void setEnabled(boolean isEnabled) {
        enabled = isEnabled;
    }

    public static double getPositionDeg() {
        return DeviceEncoder.getPosition();
    }

    public static double getErrorDeg() {
        return controller != null ? controller.getErrorDeg() : Double.NaN;
    }

    public static boolean isAtTarget() {
        return controller != null && controller.isAtTarget();
    }

    public static TurretController getController() {
        return controller;
    }
}
