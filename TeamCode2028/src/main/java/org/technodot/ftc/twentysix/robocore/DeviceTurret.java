package org.technodot.ftc.twentysix.robocore;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.technodot.ftc.twentysix.Configuration;
import org.technodot.ftc.twentysix.roboctrl.TurretController;

public class DeviceTurret extends Device {

    private static DcMotorEx motorTurret;
    private static TurretController controller;

    private static double heading = 0.0; // [0, 360) deg
    private static boolean enabled = true;

    @Override
    public void init() {
        motorTurret = h.get(DcMotorEx.class, "motorTurret");
        motorTurret.setDirection(DcMotorEx.Direction.REVERSE);
        motorTurret.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        motorTurret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motorTurret.setPower(0.0);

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
            DeviceVoltage.read();
            double busVoltage = DeviceVoltage.getVoltage();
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

    public static double getHeadingTarget() {
        return heading;
    }

    public static double getUnresolvedHeadingTarget() {
        return controller.getResolvedTargetDeg();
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

    /** Estimated turret yaw angular velocity in rad/s (0.0 if controller is uninitialized). */
    public static double getEstimatedVelocityRadPerSec() {
        return (controller != null) ? Math.toRadians(controller.getEstimatedVelocityDegPerSec()) : 0.0;
    }

    /** Estimated battery current draw of the turret motor in Amps for shared bus-sag prediction. */
    public static double getEstimatedCurrentAmps() {
        if (controller == null || !enabled) return 0.0;
        double u = controller.getLastOutputPower();
        if (Math.abs(u) < 1e-4) return 0.0;
        double vCmd = controller.getLastCommandedVoltage();
        double velRadS = Math.toRadians(controller.getEstimatedVelocityDegPerSec());
        double kV = 0.5 * (Configuration.TURRET_KV_CW_V_PER_RAD_S + Configuration.TURRET_KV_CCW_V_PER_RAD_S);
        double rOhm = Math.max(0.1, Configuration.TURRET_ARMATURE_RESISTANCE_OHM);
        double iMotor = (vCmd - kV * velRadS) / rOhm;
        return Math.abs(u * iMotor);
    }
}
