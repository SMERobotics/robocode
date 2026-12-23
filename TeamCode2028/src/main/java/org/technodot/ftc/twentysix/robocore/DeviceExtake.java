package org.technodot.ftc.twentysix.robocore;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.technodot.ftc.twentysix.Configuration;
import org.technodot.ftc.twentysix.roboctrl.ExtakeController;

/**
 * Shooter ("extake") hardware wrapper running {@link ExtakeController} in
 * {@code RUN_WITHOUT_ENCODER} + {@code ZeroPowerBehavior.FLOAT} mode.
 *
 * <p>Uses bulk-cached 32-bit encoder counts ({@code getCurrentPosition()}) with zero 50 ms
 * firmware velocity lag, shares the 25 Hz cached bus voltage via {@link DeviceVoltage}, and
 * incorporates {@link DeviceTransfer#isOpen()} feed preview and {@link DeviceTurret} coupling.
 */
public class DeviceExtake extends Device {

    // goBILDA 5203 Series 1:1 6000 RPM motor (28 ticks/rev)
    public static final double FLYWHEEL_TICKS_PER_REV = 28.0;
    private static final double TWO_PI = 2.0 * Math.PI;
    private static final double DEFAULT_DT_SEC = 0.005;

    private static DcMotorEx motorExtake;
    private static ExtakeController controller;

    private static double targetTicksPerSec = 0.0;
    private static boolean enabled = true;
    private static long lastLoopNs = 0L;

    @Override
    public void init() {
        motorExtake = h.get(DcMotorEx.class, "motorExtake");
        motorExtake.setDirection(DcMotorEx.Direction.REVERSE);
        motorExtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motorExtake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motorExtake.setPower(0.0);

        controller = new ExtakeController(Configuration.buildExtakeParams());
        controller.setTargetVelocityTicksPerSec(targetTicksPerSec);
        lastLoopNs = 0L;
    }

    @Override
    public void init_loop() {
    }

    @Override
    public void start() {
        motorExtake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motorExtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        controller.reset();
        controller.setTargetVelocityTicksPerSec(targetTicksPerSec);
        lastLoopNs = 0L;
    }

    @Override
    public void loop() {
        if (motorExtake == null || controller == null) return;

        // Read bulk-cached 32-bit encoder count immediately and capture timestamp right after
        int encTicks = motorExtake.getCurrentPosition();
        long nowNs = System.nanoTime();
        double dtSec = (lastLoopNs == 0L) ? DEFAULT_DT_SEC : (nowNs - lastLoopNs) * 1e-9;
        lastLoopNs = nowNs;

        if (!enabled) {
            motorExtake.setPower(0.0);
        } else {
            DeviceVoltage.read();
            double busVoltage = DeviceVoltage.getVoltage();
            double adcAgeSec = DeviceVoltage.getAgeSec();
            double otherAmps = DeviceTurret.getEstimatedCurrentAmps();
            double turretVelRadS = DeviceTurret.getEstimatedVelocityRadPerSec();
            boolean transferOpen = DeviceTransfer.isOpen();

            controller.setTargetVelocityTicksPerSec(targetTicksPerSec);
            double power = controller.update(
                    encTicks,
                    busVoltage,
                    adcAgeSec,
                    otherAmps,
                    turretVelRadS,
                    transferOpen,
                    dtSec
            );
            motorExtake.setPower(power);
        }

        t.addData("e_vel", "%.1f", controller.getEstimatedVelocityTicksPerSec());
        t.addData("e_tgt", "%.1f", controller.getTargetVelocityTicksPerSec());
        t.addData("e_err", "%.1f", controller.getErrorTicksPerSec());
        t.addData("e_vd", "%.2f", controller.getEstimatedDisturbanceVolts());
        t.addData("e_mode", controller.getMode());
        t.addData("e_rdy", controller.isAtTarget());
    }

    @Override
    public void stop() {
        if (motorExtake != null) {
            motorExtake.setPower(0.0);
        }
    }

    /** Sets desired shooter angular velocity in encoder ticks/s (0 coasts smoothly to stop). */
    public static void setVelocity(double velocityTicksPerSec) {
        targetTicksPerSec = Double.isFinite(velocityTicksPerSec) ? Math.max(0.0, velocityTicksPerSec) : 0.0;
        if (controller != null) {
            controller.setTargetVelocityTicksPerSec(targetTicksPerSec);
        }
    }

    /** Sets desired shooter angular velocity in rad/s. */
    public static void setVelocityRadPerSec(double velocityRadPerSec) {
        setVelocity((velocityRadPerSec / TWO_PI) * FLYWHEEL_TICKS_PER_REV);
    }

    /** Sets desired shooter angular velocity in RPM. */
    public static void setVelocityRpm(double rpm) {
        setVelocity((rpm / 60.0) * FLYWHEEL_TICKS_PER_REV);
    }

    public static void setEnabled(boolean isEnabled) {
        enabled = isEnabled;
    }

    public static double getTargetTicksPerSec() {
        return targetTicksPerSec;
    }

    public static double getErrorTicksPerSec() {
        return controller.getErrorTicksPerSec();
    }

    /** Low-lag EKF-estimated flywheel velocity in encoder ticks/s. */
    public static double getVelocityTicksPerSec() {
        if (controller != null) {
            return controller.getEstimatedVelocityTicksPerSec();
        }
        return motorExtake != null ? motorExtake.getVelocity() : 0.0;
    }

    /** Low-lag EKF-estimated flywheel angular velocity in rad/s (1:1 belt ratio). */
    public static double getVelocityRadPerSec() {
        if (controller != null) {
            return controller.getEstimatedVelocityRadPerSec();
        }
        return (getVelocityTicksPerSec() / FLYWHEEL_TICKS_PER_REV) * TWO_PI;
    }

    /** Low-lag EKF-estimated flywheel speed in RPM. */
    public static double getVelocityRpm() {
        return (getVelocityRadPerSec() / TWO_PI) * 60.0;
    }

    /** True when flywheel velocity and acceleration are settled inside the fire-readiness gate. */
    public static boolean isAtTarget() {
        return controller != null && controller.isAtTarget();
    }

    /** True when flywheel velocity is within {@code tolTicksPerSec} and not mid-transient. */
    public static boolean isAtTarget(double tolTicksPerSec) {
        return controller != null && controller.isAtTarget(tolTicksPerSec);
    }

    public static ExtakeController getController() {
        return controller;
    }
}
