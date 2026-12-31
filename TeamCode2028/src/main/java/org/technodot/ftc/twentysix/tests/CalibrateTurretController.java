package org.technodot.ftc.twentysix.tests;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.util.RobotLog;

import org.technodot.ftc.twentysix.common.Alliance;
import org.technodot.ftc.twentysix.robocore.DeviceEncoder;
import org.technodot.ftc.twentysix.robocore.DeviceExtake;
import org.technodot.ftc.twentysix.robocore.DeviceOctoQuad;
import org.technodot.ftc.twentysix.roboctrl.TurretController;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;

/**
 * Self-contained autonomous system-identification & closed-loop verification OpMode for
 * {@link TurretController} on:
 * <ul>
 *   <li>goBILDA 5203 312 RPM Yellow Jacket + 176T/64T all-metal turret drive ("motorTurret")</li>
 *   <li>goBILDA 5203 1:1 6000 RPM flywheel drive ("motorExtake", 28 ticks/rev)</li>
 *   <li>REV Through Bore Encoder V2 (2:1 overdrive) on OctoQuad MK2 ("octoquad", I2C Bus 1)</li>
 *   <li>Physical wiring limit: +/-0.75 rev (+/-270 deg); calibrator aborts strictly at +/-250 deg</li>
 * </ul>
 *
 * <p>Stages:
 * <ol>
 *   <li>Stage 0: Boot seed safety check (-85..+85 deg), polarity check, motor-encoder ratio check.</li>
 *   <li>Stage 1: Breakaway stiction ramps + slow CW/CCW sweep (-215..+215 deg) for cubic wire-loom
 *       torque, kinetic friction map, backlash hysteresis, and 1x/2x encoder runout.</li>
 *   <li>Stage 2: Multi-level bidirectional open-loop voltage steps + active plugging reversals
 *       solved via Huber-IRLS integral-form regression (zero double differentiation) for
 *       kA, kV+/-, kS+/-, deadtime tau_eff, DCM low-duty check, and plugging battery sag.</li>
 *   <li>Stage 3: Flywheel-ON coupled pass (default 1300 ticks/s = 46.4 Hz) measuring stationary
 *       Goertzel vibration spectrum, gyroscopic pitch-pinch drag deltas, and combined sag.</li>
 *   <li>Stage 4: Closed-form optimal Damped-PTOS + ESO + collocated gain synthesis.</li>
 *   <li>Stage 5: Live closed-loop verification steps (15, 60, 180, -180 deg + boundary wrap)
 *       reporting rise time, 0.25 deg settling time, overshoot, hold RMS, and copy-paste
 *       {@code Configuration.java} constants.</li>
 * </ol>
 */
@TeleOp(name = "CalibrateTurretController", group = "TechnoCode")
public class CalibrateTurretController extends LinearOpMode {

    private static final String TAG = "CalibrateTurretCtrl";

    // =========================================================================
    // Safety Envelope for +/-270 deg (+/-0.75 rev) Physical Wiring Limits
    // =========================================================================
    static final double PHYSICAL_WIRING_LIMIT_DEG = 270.0;
    static final double HARD_ABORT_LIMIT_DEG = 250.0;
    static final double BOOT_SAFE_MAX_ABS_DEG = 85.0;
    static final double SWEEP_LIMIT_DEG = 215.0;
    static final double STEP_LAUNCH_DEG = 175.0;
    static final double STEP_CUTOFF_DEG = 160.0;

    private static final double STALL_TIMEOUT_SEC = 2.5;
    private static final double MIN_SAFE_VOLTAGE = 7.5;
    private static final double NOMINAL_ARMATURE_OHM = 1.30; // 12V / 9.2A stall (5203 Yellow Jacket)
    private static final long VOLTAGE_CACHE_NS = 25_000_000L; // 40 Hz (avoids ~3 ms blocking ADC read per tick)

    // Pre-start configurable options
    private boolean runFlywheelPass = true;
    private int flywheelTargetTicksPerSec = 1400;
    private boolean runLiveVerification = true;
    private double maxDynamicStepPower = 0.95;

    // Hardware references
    private List<LynxModule> lynxModules;
    private VoltageSensor voltageSensor;
    private DcMotorEx motorTurret;
    private DcMotorEx motorExtake;
    private DeviceOctoQuad deviceOctoQuad;
    private DeviceEncoder deviceEncoder;

    private boolean motorEncoderAvailable = false;
    private double restBatteryVoltage = 12.0;
    private double cachedBusVoltage = 12.0;
    private long lastVoltageReadNs = 0L;

    // =========================================================================
    // Main Entry Point
    // =========================================================================
    @Override
    public void runOpMode() {
        try {
            initializeHardware();
            waitForStartWithMenu();
            if (!opModeIsActive()) return;

            // Stage 0: Safety, polarity, and dual-encoder gear-ratio verification
            Stage0Result stage0 = runStage0SanityCheck();
            if (!opModeIsActive()) return;
            motorEncoderAvailable = stage0.motorEncoderConnected;

            // Stage 1: Breakaway stiction + quasi-static wire-loom & backlash sweep
            QuasiStaticResult qs = runStage1QuasiStatic();
            if (!opModeIsActive()) return;

            // Stage 2: Dynamic multi-level voltage steps + plugging reversals (Flywheel OFF)
            DynamicFitResult dynOff = runStage2DynamicSysId(qs, false, 0.0);
            if (!opModeIsActive()) return;

            // Stage 3: Flywheel-ON coupled vibration, pitch-pinch & combined sag pass
            FlywheelCouplingResult fwResult;
            if (runFlywheelPass) {
                fwResult = runStage3FlywheelCoupling(qs, dynOff);
            } else {
                fwResult = FlywheelCouplingResult.disabled();
            }
            if (!opModeIsActive()) return;

            // Stage 4: Synthesize initial closed-form Damped-PTOS + ESO + collocated Params
            CalibrationResult result = CalibrationMath.synthesizeCalibration(
                    stage0, qs, dynOff, fwResult, restBatteryVoltage
            );

            // Stage 4.5: Empirical closed-loop bandwidth auto-tuner (finds max stable wN on real robot)
            if (runLiveVerification && opModeIsActive()) {
                runStage45ClosedLoopAutoTune(result);
            }

            // Log final Stage 0-4.5 results immediately so they are preserved even if Stage 5 is interrupted
            RobotLog.ii(TAG, "\n" + CalibrationMath.formatConfigurationSnippet(result, null));

            // Stage 5: Live closed-loop verification with auto-tuned Params
            VerifySummary verify = null;
            if (runLiveVerification) {
                verify = runStage5LiveVerification(result.params);
                if (!opModeIsActive()) return;
            }

            // Return turret gently near 0 deg for convenient post-test handling
            driveSlowlyToAngle(0.0, 45.0, "Returning turret to 0 deg");
            stopAllMotors();

            // Log full Configuration.java snippet to RobotLog (Logcat)
            String snippet = CalibrationMath.formatConfigurationSnippet(result, verify);
            RobotLog.ii(TAG, "\n" + snippet);

            int page = 0;
            boolean prevA = false;
            boolean prevB = false;
            while (opModeIsActive()) {
                if (gamepad1.a && !prevA) page = (page + 1) % 3;
                if (gamepad1.b && !prevB) break;
                prevA = gamepad1.a;
                prevB = gamepad1.b;

                displayResultsPage(page, result, verify);
                sleep(40);
            }
        } catch (CalibrationAbortException abort) {
            stopAllMotors();
            RobotLog.ee(TAG, "CALIBRATION ABORTED: " + abort.getMessage());
            while (opModeIsActive()) {
                telemetry.addData("CALIBRATION ABORTED", abort.getMessage());
                telemetry.addLine("Turret & flywheel stopped safely. Press STOP to exit.");
                telemetry.update();
                sleep(50);
            }
        } finally {
            stopAllMotors();
            if (deviceEncoder != null) deviceEncoder.stop();
            if (deviceOctoQuad != null) deviceOctoQuad.stop();
        }
    }

    // =========================================================================
    // Initialization & Pre-Start Menu
    // =========================================================================
    private void initializeHardware() {
        telemetry.addData("Phase", "INIT - Configuring Control Hub, motors & OctoQuad...");
        telemetry.update();

        lynxModules = hardwareMap.getAll(LynxModule.class);
        for (LynxModule module : lynxModules) {
            module.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        voltageSensor = null;
        for (VoltageSensor vs : hardwareMap.voltageSensor) {
            if (vs != null) {
                voltageSensor = vs;
                break;
            }
        }

        motorTurret = hardwareMap.get(DcMotorEx.class, "motorTurret");
        motorTurret.setDirection(DcMotorEx.Direction.REVERSE);
        motorTurret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motorTurret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motorTurret.setPower(0.0);

        motorExtake = hardwareMap.get(DcMotorEx.class, "motorExtake");
        motorExtake.setDirection(DcMotorEx.Direction.REVERSE);
        motorExtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motorExtake.setVelocityPIDFCoefficients(3, 0.2, 0.05, 13);
        motorExtake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motorExtake.setPower(0.0);

        deviceOctoQuad = new DeviceOctoQuad();
        deviceOctoQuad.setup(hardwareMap, telemetry, Alliance.BLUE);
        deviceOctoQuad.init();

        deviceEncoder = new DeviceEncoder();
        deviceEncoder.setup(hardwareMap, telemetry, Alliance.BLUE);
        deviceEncoder.init();
        if (!DeviceOctoQuad.isConnected()) {
            throw new CalibrationAbortException("OctoQuad not detected on I2C! Check Port 1 Bus 1 wiring.");
        }

        // Always take a fresh multi-sample ABS seed for calibration
        DeviceEncoder.reseed();
        if (!DeviceEncoder.seedBlocking(2000)) {
            throw new CalibrationAbortException(String.format(Locale.US,
                    "Failed to obtain clean 5-sample ABS seed within 2s (rawPulse=%d us).",
                    DeviceEncoder.getRawAbsPulseUs()));
        }

        clearHubCaches();
        DeviceEncoder.read();
        restBatteryVoltage = readVoltage();

        double bootPos = DeviceEncoder.getPosition();
        if (Math.abs(bootPos) > BOOT_SAFE_MAX_ABS_DEG) {
            throw new CalibrationAbortException(String.format(Locale.US,
                    "Boot angle %.1f deg outside safe (-%.0f, +%.0f) deg zone! Center turret near 0 deg.",
                    bootPos, BOOT_SAFE_MAX_ABS_DEG, BOOT_SAFE_MAX_ABS_DEG));
        }
    }

    private void waitForStartWithMenu() {
        boolean prevX = false;
        boolean prevY = false;
        boolean prevUp = false;
        boolean prevDown = false;
        boolean prevLb = false;
        boolean prevRb = false;

        while (!isStarted() && !isStopRequested()) {
            if (gamepad1.x && !prevX) runFlywheelPass = !runFlywheelPass;
            if (gamepad1.y && !prevY) runLiveVerification = !runLiveVerification;
            if (gamepad1.dpad_up && !prevUp) {
                flywheelTargetTicksPerSec = Math.min(2400, flywheelTargetTicksPerSec + 100);
            }
            if (gamepad1.dpad_down && !prevDown) {
                flywheelTargetTicksPerSec = Math.max(800, flywheelTargetTicksPerSec - 100);
            }
            if (gamepad1.right_bumper && !prevRb) {
                maxDynamicStepPower = Math.min(1.00, Math.round((maxDynamicStepPower + 0.05) * 100.0) / 100.0);
            }
            if (gamepad1.left_bumper && !prevLb) {
                maxDynamicStepPower = Math.max(0.70, Math.round((maxDynamicStepPower - 0.05) * 100.0) / 100.0);
            }

            prevX = gamepad1.x;
            prevY = gamepad1.y;
            prevUp = gamepad1.dpad_up;
            prevDown = gamepad1.dpad_down;
            prevLb = gamepad1.left_bumper;
            prevRb = gamepad1.right_bumper;

            clearHubCaches();
            DeviceEncoder.read();
            restBatteryVoltage = readVoltage();
            double pos = DeviceEncoder.getPosition();
            boolean bootOk = Math.abs(pos) <= BOOT_SAFE_MAX_ABS_DEG && DeviceEncoder.isHealthy();

            telemetry.addData("Status", bootOk
                    ? "READY (clear turret +/-250 deg & empty shooter chute!)"
                    : "WARNING: Check turret angle & encoder health!");
            telemetry.addData("Turret Seed Pos", "%.2f deg (syncErr=%.2f deg, healthy=%s)",
                    pos, DeviceEncoder.getSyncError(), DeviceEncoder.isHealthy());
            telemetry.addData("Battery Voltage", "%.2f V", restBatteryVoltage);
            telemetry.addData("Motor Raw Ticks", "%d", motorTurret.getCurrentPosition());
            telemetry.addLine("----------------------------------------");
            telemetry.addData("Stage 3 Flywheel [X]", runFlywheelPass
                    ? String.format(Locale.US, "ENABLED @ %d ticks/s (%.1f Hz)",
                    flywheelTargetTicksPerSec, flywheelTargetTicksPerSec / DeviceExtake.FLYWHEEL_TICKS_PER_REV)
                    : "SKIPPED");
            telemetry.addData("Flywheel Speed [U/D]", "%d ticks/s", flywheelTargetTicksPerSec);
            telemetry.addData("Max Step Power [LB/RB]", "%.2f", maxDynamicStepPower);
            telemetry.addData("Stage 5 Live Verify [Y]", runLiveVerification ? "ENABLED" : "SKIPPED");
            telemetry.addLine("Press START to begin autonomous calibration.");
            telemetry.update();
            sleep(30);
        }

        if (isStarted()) {
            DeviceEncoder.read();
            if (Math.abs(DeviceEncoder.getPosition()) > BOOT_SAFE_MAX_ABS_DEG) {
                throw new CalibrationAbortException("Turret moved outside (-85, +85) deg before START!");
            }
        }
    }

    // =========================================================================
    // Stage 0: Polarity, Sync & Motor-Encoder Gear-Ratio Verification
    // =========================================================================
    private Stage0Result runStage0SanityCheck() {
        telemetry.addData("Phase", "Stage 0: Polarity & encoder ratio verification...");
        telemetry.update();

        waitUntilTurretStopped("Stage 0: Settling");
        TimeSample s0 = readSample(0.0);

        // Gentle CW pulse
        double cwPower = 0.20;
        ElapsedTime timer = new ElapsedTime();
        double maxSyncErr = 0.0;
        while (opModeIsActive() && timer.seconds() < 0.22) {
            TimeSample s = readSample(cwPower);
            maxSyncErr = Math.max(maxSyncErr, Math.abs(DeviceEncoder.getSyncError()));
            motorTurret.setPower(cwPower);
            if (Math.abs(s.quadPosDeg - s0.quadPosDeg) > 20.0) break;
        }
        motorTurret.setPower(0.0);
        waitUntilTurretStopped("Stage 0: Settling after CW pulse");
        TimeSample s1 = readSample(0.0);

        double dQuadCw = s1.quadPosDeg - s0.quadPosDeg;
        double dMotorCw = s1.motorPosDeg - s0.motorPosDeg;

        if (Math.abs(dQuadCw) < 2.0) {
            throw new CalibrationAbortException(String.format(Locale.US,
                    "Turret barely moved on +0.20 power (dQuad=%.2f deg). Check motorTurret power/wiring.", dQuadCw));
        }
        if (dQuadCw < 0.0) {
            throw new CalibrationAbortException(String.format(Locale.US,
                    "POLARITY MISMATCH: motorTurret(+0.20) moved turret CCW (dQuad=%.2f deg)! "
                            + "Flip motorTurret Direction or verify OctoQuad CW=+ convention.", dQuadCw));
        }

        // Gentle CCW return pulse
        double ccwPower = -0.20;
        timer.reset();
        while (opModeIsActive() && timer.seconds() < 0.26) {
            TimeSample s = readSample(ccwPower);
            maxSyncErr = Math.max(maxSyncErr, Math.abs(DeviceEncoder.getSyncError()));
            motorTurret.setPower(ccwPower);
            if (s.quadPosDeg <= s0.quadPosDeg + 1.0) break;
        }
        motorTurret.setPower(0.0);
        waitUntilTurretStopped("Stage 0: Settling after CCW pulse");
        TimeSample s2 = readSample(0.0);

        boolean motorEncConn = Math.abs(dMotorCw) > 0.5 * Math.abs(dQuadCw);
        double ratio = motorEncConn ? (dMotorCw / dQuadCw) : 0.0;
        if (motorEncConn && Math.abs(ratio - 1.0) > 0.08) {
            throw new CalibrationAbortException(String.format(Locale.US,
                    "Motor encoder ratio mismatch: dMotor/dQuad = %.3f (expected ~1.000, dMotor=%.2f, dQuad=%.2f). "
                            + "Check motorTurret encoder wire or gear ratio.", ratio, dMotorCw, dQuadCw));
        }

        driveSlowlyToAngle(0.0, 40.0, "Stage 0: Centering to 0 deg");
        return new Stage0Result(true, motorEncConn, ratio, maxSyncErr);
    }

    // =========================================================================
    // Stage 1: Breakaway Stiction + Quasi-Static Wire-Loom & Backlash Sweep
    // =========================================================================
    private QuasiStaticResult runStage1QuasiStatic() {
        // 1A: Breakaway stiction ramps (CW & CCW at 0 deg and +/-60 deg)
        double[] testAngles = {0.0, 60.0, -60.0};
        List<Double> breakCwList = new ArrayList<>();
        List<Double> breakCcwList = new ArrayList<>();

        for (double ang : testAngles) {
            if (!opModeIsActive()) break;
            driveSlowlyToAngle(ang, 45.0, String.format(Locale.US, "Stage 1A: Positioning to %.0f deg", ang));
            waitUntilTurretStopped("Stage 1A: Settling before CW breakaway");
            breakCwList.add(measureBreakawayVolts(+1));
            driveSlowlyToAngle(ang, 45.0, String.format(Locale.US, "Stage 1A: Re-centering to %.0f deg", ang));
            waitUntilTurretStopped("Stage 1A: Settling before CCW breakaway");
            breakCcwList.add(measureBreakawayVolts(-1));
        }

        double kSStaticCw = CalibrationMath.median(breakCwList);
        double kSStaticCcw = CalibrationMath.median(breakCcwList);

        // 1B: Slow constant-velocity full-range sweep: 0 -> +215 -> -215 -> +215 -> 0
        // Using 2 full opposing sweeps cancels start/end transient asymmetry.
        List<TimeSample> cwSweep = new ArrayList<>(2500);
        List<TimeSample> ccwSweep = new ArrayList<>(2500);

        driveSlowlyToAngle(-SWEEP_LIMIT_DEG, 65.0, "Stage 1B: Moving to -215 deg sweep start");
        waitUntilTurretStopped("Stage 1B: Settling at -215 deg");

        runSlowSweep(-SWEEP_LIMIT_DEG, +SWEEP_LIMIT_DEG, +35.0, cwSweep, "Stage 1B: CW slow sweep (-215 -> +215)");
        waitUntilTurretStopped("Stage 1B: Settling at +215 deg");

        runSlowSweep(+SWEEP_LIMIT_DEG, -SWEEP_LIMIT_DEG, -35.0, ccwSweep, "Stage 1B: CCW slow sweep (+215 -> -215)");
        waitUntilTurretStopped("Stage 1B: Settling at -215 deg");

        driveSlowlyToAngle(0.0, 75.0, "Stage 1B: Returning to 0 deg");
        return CalibrationMath.analyzeQuasiStatic(kSStaticCw, kSStaticCcw, cwSweep, ccwSweep, motorEncoderAvailable);
    }

    private double measureBreakawayVolts(int dir) {
        TimeSample start = readSample(0.0);
        ElapsedTime timer = new ElapsedTime();
        double rampVoltsPerSec = 0.55;
        double maxVolts = 4.5;

        while (opModeIsActive()) {
            double vBus = readVoltage();
            double cmdV = Math.min(maxVolts, timer.seconds() * rampVoltsPerSec);
            double u = Range.clip((dir * cmdV) / vBus, -0.45, 0.45);
            motorTurret.setPower(u);

            TimeSample s = readSample(u);
            if (dir * (s.quadPosDeg - start.quadPosDeg) >= 0.35) {
                motorTurret.setPower(0.0);
                return Math.abs(u * s.busVoltage);
            }
            if (cmdV >= maxVolts) {
                motorTurret.setPower(0.0);
                throw new CalibrationAbortException(String.format(Locale.US,
                        "Turret failed to break stiction below %.1f V (%s, dPos=%.2f deg)! Check binding.",
                        maxVolts, dir > 0 ? "CW" : "CCW", s.quadPosDeg - start.quadPosDeg));
            }
            telemetry.addData("Phase", "Stage 1A: Breakaway ramp (%s)", dir > 0 ? "CW" : "CCW");
            telemetry.addData("Applied V", "%.2f V | dPos=%.2f deg", cmdV, s.quadPosDeg - start.quadPosDeg);
            telemetry.update();
            sleep(4);
        }
        motorTurret.setPower(0.0);
        return 0.7;
    }

    private void runSlowSweep(double fromDeg, double toDeg, double targetVelDegS,
                              List<TimeSample> outSamples, String label) {
        int dir = targetVelDegS >= 0 ? +1 : -1;
        ElapsedTime timer = new ElapsedTime();
        ElapsedTime stallTimer = new ElapsedTime();
        double integral = 0.0;
        double prevSec = 0.0;
        double lastPos = readSample(0.0).quadPosDeg;
        double lastTelemSec = 0.0;

        while (opModeIsActive()) {
            double now = timer.seconds();
            double dt = Math.max(0.001, Math.min(0.05, now - prevSec));
            prevSec = now;

            clearHubCaches();
            DeviceEncoder.read();
            double pos = DeviceEncoder.getPosition();
            double vBus = readCachedVoltage(false);
            checkSafetyOrAbort(pos, vBus);

            if ((dir > 0 && pos >= toDeg) || (dir < 0 && pos <= toDeg)) {
                break;
            }
            double vel = DeviceEncoder.getVelocity();
            double err = targetVelDegS - vel;
            integral = Range.clip(integral + err * dt, -45.0, 45.0);
            double cmdV = dir * 0.65 + 0.018 * targetVelDegS + 0.025 * err + 0.08 * integral;
            double u = Range.clip(cmdV / vBus, -0.45, 0.45);
            motorTurret.setPower(u);

            if (Math.abs(pos - lastPos) > 0.5) {
                lastPos = pos;
                stallTimer.reset();
            } else if (stallTimer.seconds() > STALL_TIMEOUT_SEC) {
                throw new CalibrationAbortException(String.format(Locale.US,
                        "Stalled during %s (pos=%.2f, vel=%.1f, cmdV=%.2f V)", label, pos, vel, cmdV));
            }

            TimeSample sample = captureCurrentSample(now, vBus, u);
            // Exclude first & last 12 deg where acceleration/deceleration transients occur
            if (Math.abs(pos - fromDeg) > 12.0 && Math.abs(toDeg - pos) > 12.0) {
                outSamples.add(sample);
            }

            if (now - lastTelemSec > 0.08) {
                lastTelemSec = now;
                telemetry.addData("Phase", label);
                telemetry.addData("Pos / Vel", "%.1f deg | %.1f deg/s | V=%.2f", pos, vel, u * vBus);
                telemetry.update();
            }
        }
        motorTurret.setPower(0.0);
    }

    // =========================================================================
    // Stage 2 (and Stage 3B): Dynamic Multi-Level Voltage Steps + Plugging
    // =========================================================================
    private DynamicFitResult runStage2DynamicSysId(
            QuasiStaticResult qs, boolean flywheelActive, double fwTargetTicksS
    ) {
        double[] powers = flywheelActive
                ? new double[]{0.55, Math.min(0.95, maxDynamicStepPower)}
                : new double[]{0.20, 0.35, 0.55, 0.75, maxDynamicStepPower};

        List<List<TimeSample>> stepTraces = new ArrayList<>();
        List<List<TimeSample>> plugTraces = new ArrayList<>();

        String prefix = flywheelActive ? "Stage 3B (FW ON)" : "Stage 2 (FW OFF)";

        for (double pMag : powers) {
            if (!opModeIsActive()) break;

            // CW step from -STEP_LAUNCH_DEG toward +STEP_CUTOFF_DEG
            driveSlowlyToAngle(-STEP_LAUNCH_DEG, 95.0, prefix + ": Positioning for CW step " + pMag);
            waitUntilTurretStopped(prefix + ": Settling before CW step");
            stepTraces.add(executeOpenLoopStep(+pMag, +STEP_CUTOFF_DEG, 0.75,
                    String.format(Locale.US, "%s: CW step u=+%.2f", prefix, pMag), flywheelActive, fwTargetTicksS));
            waitUntilTurretStopped(prefix + ": Post-CW settle");

            // CCW step from +STEP_LAUNCH_DEG toward -STEP_CUTOFF_DEG
            driveSlowlyToAngle(+STEP_LAUNCH_DEG, 95.0, prefix + ": Positioning for CCW step " + pMag);
            waitUntilTurretStopped(prefix + ": Settling before CCW step");
            stepTraces.add(executeOpenLoopStep(-pMag, -STEP_CUTOFF_DEG, 0.75,
                    String.format(Locale.US, "%s: CCW step u=-%.2f", prefix, pMag), flywheelActive, fwTargetTicksS));
            waitUntilTurretStopped(prefix + ": Post-CCW settle");
        }

        // Active plugging reversals (+0.90 -> -0.90 and -0.90 -> +0.90) well inside safe limits
        double plugPower = Math.min(0.90, maxDynamicStepPower);
        driveSlowlyToAngle(-STEP_LAUNCH_DEG, 95.0, prefix + ": Positioning for CW->CCW plugging");
        waitUntilTurretStopped(prefix + ": Settling before CW plugging");
        plugTraces.add(executePluggingReversal(+plugPower, +15.0,
                prefix + ": Active plugging CW -> CCW", flywheelActive, fwTargetTicksS));
        waitUntilTurretStopped(prefix + ": Post-plugging settle");

        driveSlowlyToAngle(+STEP_LAUNCH_DEG, 95.0, prefix + ": Positioning for CCW->CW plugging");
        waitUntilTurretStopped(prefix + ": Settling before CCW plugging");
        plugTraces.add(executePluggingReversal(-plugPower, -15.0,
                prefix + ": Active plugging CCW -> CW", flywheelActive, fwTargetTicksS));
        waitUntilTurretStopped(prefix + ": Post-plugging settle");

        return CalibrationMath.fitDynamicModel(
                qs, stepTraces, plugTraces, restBatteryVoltage, NOMINAL_ARMATURE_OHM, motorEncoderAvailable
        );
    }

    private List<TimeSample> executeOpenLoopStep(
            double powerCmd, double stopAngleDeg, double maxDurationSec,
            String label, boolean flywheelActive, double fwTargetTicksS
    ) {
        int dir = powerCmd >= 0 ? +1 : -1;
        List<TimeSample> trace = new ArrayList<>(400);
        ElapsedTime timer = new ElapsedTime();

        // Command flywheel velocity once (Control Hub RUN_USING_ENCODER maintains it autonomously)
        if (flywheelActive) motorExtake.setVelocity(fwTargetTicksS);

        // Capture ~40 ms pre-step baseline at rest for clean deadtime detection
        while (opModeIsActive() && timer.seconds() < 0.04) {
            motorTurret.setPower(0.0);
            trace.add(readSampleAt(timer.seconds(), 0.0));
        }

        double stepStartSec = timer.seconds();
        double lastTelemSec = stepStartSec;
        boolean braking = false;
        double brakePower = -dir * Math.min(0.75, Math.abs(powerCmd));

        while (opModeIsActive()) {
            double now = timer.seconds();

            clearHubCaches();
            DeviceEncoder.read();
            double pos = DeviceEncoder.getPosition();
            double vBus = readCachedVoltage(false);
            checkSafetyOrAbort(pos, vBus);

            double vel = DeviceEncoder.getVelocity();
            if (!braking) {
                boolean hitPos = (dir > 0 && pos >= stopAngleDeg) || (dir < 0 && pos <= stopAngleDeg);
                boolean hitTime = (now - stepStartSec) >= maxDurationSec;
                if (hitPos || hitTime) {
                    braking = true;
                }
            }

            double u;
            if (!braking) {
                u = powerCmd;
            } else {
                // Active reverse brake until velocity crosses near zero, then stop
                if (dir * vel <= 12.0) {
                    motorTurret.setPower(0.0);
                    trace.add(captureCurrentSample(now, vBus, 0.0));
                    break;
                }
                u = brakePower;
            }

            motorTurret.setPower(u);
            trace.add(captureCurrentSample(now, vBus, u));

            if (now - lastTelemSec > 0.10) {
                lastTelemSec = now;
                telemetry.addData("Phase", label);
                telemetry.addData("State", "pos=%.1f | vel=%.0f deg/s | V=%.2f", pos, vel, vBus);
                telemetry.update();
            }
        }
        motorTurret.setPower(0.0);
        return trace;
    }

    private List<TimeSample> executePluggingReversal(
            double accelPower, double switchAngleDeg, String label,
            boolean flywheelActive, double fwTargetTicksS
    ) {
        int dir = accelPower >= 0 ? +1 : -1;
        List<TimeSample> trace = new ArrayList<>(400);
        ElapsedTime timer = new ElapsedTime();
        boolean plugging = false;
        double plugStartSec = 0.0;
        double lastTelemSec = 0.0;

        if (flywheelActive) motorExtake.setVelocity(fwTargetTicksS);

        while (opModeIsActive() && timer.seconds() < 1.5) {
            double now = timer.seconds();

            clearHubCaches();
            DeviceEncoder.read();
            double pos = DeviceEncoder.getPosition();
            // Force live ADC read during active plugging window to capture peak sag accurately
            double vBus = readCachedVoltage(plugging);
            checkSafetyOrAbort(pos, vBus);
            double vel = DeviceEncoder.getVelocity();

            if (!plugging) {
                boolean reachedSwitch = (dir > 0 && pos >= switchAngleDeg) || (dir < 0 && pos <= switchAngleDeg);
                if (reachedSwitch) {
                    plugging = true;
                    plugStartSec = now;
                }
            }

            double u;
            if (!plugging) {
                u = accelPower;
            } else {
                if (dir * vel <= 5.0 || (now - plugStartSec) > 0.45) {
                    motorTurret.setPower(0.0);
                    trace.add(captureCurrentSample(now, vBus, 0.0));
                    break;
                }
                u = -accelPower;
            }

            motorTurret.setPower(u);
            trace.add(captureCurrentSample(now, vBus, u));

            if (now - lastTelemSec > 0.10) {
                lastTelemSec = now;
                telemetry.addData("Phase", label);
                telemetry.addData("State", "%s | pos=%.1f | vel=%.0f | V=%.2f",
                        plugging ? "PLUGGING" : "ACCEL", pos, vel, vBus);
                telemetry.update();
            }
        }
        motorTurret.setPower(0.0);
        return trace;
    }

    // =========================================================================
    // Stage 3: Flywheel-ON Coupled Characterization
    // =========================================================================
    private FlywheelCouplingResult runStage3FlywheelCoupling(QuasiStaticResult qs, DynamicFitResult dynOff) {
        driveSlowlyToAngle(0.0, 80.0, "Stage 3: Centering turret before flywheel spin-up");
        waitUntilTurretStopped("Stage 3: Settling turret");

        // Spin up flywheel smoothly to target speed
        ElapsedTime spinTimer = new ElapsedTime();
        motorExtake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        while (opModeIsActive() && spinTimer.seconds() < 3.0) {
            double rampFrac = Range.clip(spinTimer.seconds() / 1.2, 0.1, 1.0);
            motorExtake.setVelocity(flywheelTargetTicksPerSec * rampFrac);
            clearHubCaches();
            DeviceEncoder.read();
            checkSafetyOrAbort(DeviceEncoder.getPosition());
            double fwVel = motorExtake.getVelocity();
            telemetry.addData("Phase", "Stage 3A: Spinning up flywheel...");
            telemetry.addData("Flywheel", "%.0f / %d ticks/s | V=%.2f",
                    fwVel, flywheelTargetTicksPerSec, readVoltage());
            telemetry.update();
            if (spinTimer.seconds() > 1.5 && Math.abs(fwVel - flywheelTargetTicksPerSec) < 80.0) {
                break;
            }
            sleep(15);
        }

        // 3A: 2.0 s stationary turret vibration & Goertzel spectrum capture (high-rate lean loop)
        List<TimeSample> stationarySamples = new ArrayList<>(800);
        ElapsedTime vibTimer = new ElapsedTime();
        double lastFwRefresh = -1.0;
        motorTurret.setPower(0.0); // BRAKE mode
        while (opModeIsActive() && vibTimer.seconds() < 2.0) {
            double now = vibTimer.seconds();
            if (now - lastFwRefresh >= 0.10) {
                motorExtake.setVelocity(flywheelTargetTicksPerSec);
                lastFwRefresh = now;
            }
            stationarySamples.add(readSampleAt(now, 0.0));
        }

        // 3B: High-speed bidirectional steps + plugging while flywheel runs at full RPM
        DynamicFitResult dynOn = runStage2DynamicSysId(qs, true, flywheelTargetTicksPerSec);

        // Coast flywheel down cleanly
        motorExtake.setPower(0.0);
        motorTurret.setPower(0.0);

        return CalibrationMath.analyzeFlywheelCoupling(stationarySamples, dynOff, dynOn);
    }

    // =========================================================================
    // Stage 4.5: Empirical Closed-Loop Bandwidth Auto-Tuner (Max Stable Speed)
    // =========================================================================
    private void runStage45ClosedLoopAutoTune(CalibrationResult res) {
        TurretController.Params p = res.params;
        double meanDt = Math.max(0.003, res.dynOff.meanDtSec);
        double p99Dt = Math.max(meanDt, res.dynOff.p99DtSec);
        double omegaOMax = Math.min(140.0, Math.min(0.58 / meanDt, 0.84 / p99Dt));
        double maxCandidateWn = Math.min(40.0, omegaOMax / 2.4);
        double minCandidateWn = 16.0;

        driveSlowlyToAngle(0.0, 85.0, "Stage 4.5: Centering for closed-loop auto-tune");
        waitUntilTurretStopped("Stage 4.5: Settling at 0 deg");

        double bestStableWn = -1.0;
        double bestStableZeta = p.dampingRatio;
        double bestStableBeta = p.sdTocBrakingBeta;
        double curWn = Range.clip(p.omegaN, minCandidateWn, maxCandidateWn);
        double curZeta = Range.clip(p.dampingRatio, 1.0, 1.20);
        double curBeta = Range.clip(p.sdTocBrakingBeta, 0.38, 0.65);

        for (int iter = 0; iter < 5 && opModeIsActive(); iter++) {
            p.omegaN = curWn;
            p.dampingRatio = curZeta;
            p.sdTocBrakingBeta = curBeta;
            p.omegaO = Range.clip(2.4 * curWn, 36.0, omegaOMax);

            TurretController probeCtrl = new TurretController(p);
            probeCtrl.reset();
            DeviceEncoder.read();

            // Bidirectional 0 <-> +75 deg stability & speed probe (spans 1x gear-runout sector so
            // widest local backlash is tested directly; 1.45 s lets any breakaway nudge finish)
            StepVerifyMetric mCw = executeClosedLoopVerifyStep(
                    probeCtrl, 75.0,
                    String.format(Locale.US, "AutoTune[%d] wN=%.1f z=%.2f b=%.2f (+75)", iter + 1, curWn, curZeta, curBeta), 1.45);
            StepVerifyMetric mCcw = executeClosedLoopVerifyStep(
                    probeCtrl, 0.0,
                    String.format(Locale.US, "AutoTune[%d] wN=%.1f z=%.2f b=%.2f (0)", iter + 1, curWn, curZeta, curBeta), 1.45);

            double probeOs = Math.max(mCw.overshootDeg, mCcw.overshootDeg);
            double probeStd = Math.max(mCw.holdStdDeg, mCcw.holdStdDeg);
            double probeRms = Math.max(mCw.holdRmsDeg, mCcw.holdRmsDeg);

            // Three-way classification:
            //   1. Real chatter/limit-cycle (probeStd > 0.14 deg) -> lower wN
            //   2. Smooth single overshoot with zero chatter (probeStd <= 0.14 && probeOs > 0.45)
            //      -> increase SD-TOC braking headroom (lower beta) & dampingRatio without crushing Kp!
            //   3. Crisp & stable -> record best and step wN upward to find max stable speed
            boolean chattering = (probeStd > 0.14);
            boolean smoothOvershoot = (!chattering && probeOs > 0.45);

            RobotLog.ii(TAG, String.format(Locale.US,
                    "Stage 4.5 iter %d: wN=%.1f z=%.2f b=%.2f wO=%.1f -> maxOS=%.2f, std=%.3f, rms=%.3f (%s)",
                    iter + 1, curWn, curZeta, curBeta, p.omegaO, probeOs, probeStd, probeRms,
                    chattering ? "CHATTER" : (smoothOvershoot ? "OVERSHOOT" : "STABLE")));

            if (!chattering && !smoothOvershoot) {
                if (curWn >= bestStableWn) {
                    bestStableWn = curWn;
                    bestStableZeta = curZeta;
                    bestStableBeta = curBeta;
                }
                if (curWn >= maxCandidateWn - 0.5) {
                    break;
                }
                double nextWn = Math.min(maxCandidateWn, curWn * 1.15);
                if (nextWn - curWn < 1.0) break;
                curWn = nextWn;
            } else if (smoothOvershoot && (curBeta > 0.41 || curZeta < 1.19)) {
                if (p.enableSdToc && curBeta > 0.41) {
                    curBeta = Math.max(0.40, curBeta - 0.06);
                }
                curZeta = Math.min(1.20, curZeta + 0.04);
            } else {
                if (bestStableWn > 0.0) {
                    break; // Found upper stability edge
                }
                if (curWn <= minCandidateWn + 0.5) {
                    break;
                }
                curWn = Math.max(minCandidateWn, curWn * 0.82);
            }
        }

        // Apply 10% safety backoff below highest proven-stable wN for 360-deg gear-runout & low-battery margin
        double finalWn = (bestStableWn > 0.0)
                ? Range.clip(bestStableWn * 0.90, minCandidateWn, maxCandidateWn)
                : curWn;
        p.omegaN = finalWn;
        p.dampingRatio = (bestStableWn > 0.0) ? bestStableZeta : curZeta;
        p.sdTocBrakingBeta = (bestStableWn > 0.0) ? bestStableBeta : curBeta;
        p.omegaO = Range.clip(2.4 * finalWn, 36.0, omegaOMax);
        motorTurret.setPower(0.0);
    }

    // =========================================================================
    // Stage 5: Automated Live Closed-Loop Verification Suite
    // =========================================================================
    private VerifySummary runStage5LiveVerification(TurretController.Params params) {
        TurretController ctrl = new TurretController(params);
        driveSlowlyToAngle(0.0, 80.0, "Stage 5: Positioning at 0 deg for closed-loop verification");
        waitUntilTurretStopped("Stage 5: Settling at 0 deg");

        // Sequence tests small, medium, large CCW & CW slews, plus wrap-around boundary safety.
        // Every resolved target stays strictly inside [-210, +210] deg (>= 40 deg inside +-250 hard abort).
        double[] targetsWrappedDeg = {15.0, 75.0, 260.0, 80.0, 210.0, 290.0, 0.0};
        String[] labels = {
                "Small +15 deg",
                "Medium +60 deg",
                "Large -175 deg (75->-100)",
                "Large +180 deg (-100->+80)",
                "Approach +210 deg",
                "Wrap Test (210->290 => -70)",
                "Return 0 deg"
        };

        List<StepVerifyMetric> metrics = new ArrayList<>();
        ctrl.reset();
        DeviceEncoder.read();

        for (int i = 0; i < targetsWrappedDeg.length && opModeIsActive(); i++) {
            StepVerifyMetric m = executeClosedLoopVerifyStep(ctrl, targetsWrappedDeg[i], labels[i], 1.6);
            metrics.add(m);
        }
        motorTurret.setPower(0.0);
        return CalibrationMath.summarizeVerification(metrics);
    }

    private StepVerifyMetric executeClosedLoopVerifyStep(
            TurretController ctrl, double targetWrappedDeg, String label, double durationSec
    ) {
        clearHubCaches();
        DeviceEncoder.read();
        double startPosDeg = DeviceEncoder.getPosition();
        ctrl.setTargetHeadingDeg(targetWrappedDeg);

        List<double[]> trace = new ArrayList<>(600); // {tSec, posDeg, errDeg, vBus}
        ElapsedTime timer = new ElapsedTime();
        double lastTelemSec = 0.0;
        double minVBus = 99.0;
        double maxAbsPos = Math.abs(startPosDeg);

        while (opModeIsActive() && timer.seconds() < durationSec) {
            clearHubCaches();
            DeviceEncoder.read();
            double pos = DeviceEncoder.getPosition();
            double vBus = readCachedVoltage(false);
            checkSafetyOrAbort(pos, vBus);

            double mPos = motorEncoderAvailable
                    ? motorTurret.getCurrentPosition() / TurretController.MOTOR_TICKS_PER_TURRET_DEG
                    : 0.0;
            double mVel = motorEncoderAvailable
                    ? motorTurret.getVelocity() / TurretController.MOTOR_TICKS_PER_TURRET_DEG
                    : 0.0;

            double u = ctrl.update(
                    pos,
                    DeviceEncoder.getVelocity(),
                    DeviceEncoder.isHealthy(),
                    mPos,
                    mVel,
                    motorEncoderAvailable,
                    vBus,
                    0.0,
                    DeviceEncoder.getDt()
            );
            motorTurret.setPower(u);

            double now = timer.seconds();
            minVBus = Math.min(minVBus, vBus);
            maxAbsPos = Math.max(maxAbsPos, Math.abs(pos));
            trace.add(new double[]{now, pos, ctrl.getErrorDeg(), vBus});

            if (now - lastTelemSec > 0.08) {
                lastTelemSec = now;
                telemetry.addData("Phase", "Stage 5: " + label);
                telemetry.addData("Track", "pos=%.2f | tgt=%.1f | err=%.2f | mode=%s",
                        pos, ctrl.getResolvedTargetDeg(), ctrl.getErrorDeg(), ctrl.getMode());
                telemetry.addData("Ctrl", "Vcmd=%.2f | Vd=%.2f | Vbus=%.2f",
                        ctrl.getLastCommandedVoltage(), ctrl.getEstimatedDisturbanceVolts(), vBus);
                telemetry.update();
            }
        }
        return CalibrationMath.analyzeVerificationStep(
                label, startPosDeg, targetWrappedDeg, ctrl.getResolvedTargetDeg(), trace, minVBus, maxAbsPos
        );
    }

    // =========================================================================
    // Low-Level Safe Helpers
    // =========================================================================
    private void driveSlowlyToAngle(double targetDeg, double speedDegPerSec, String label) {
        double clampedTarget = Range.clip(targetDeg, -SWEEP_LIMIT_DEG - 5.0, SWEEP_LIMIT_DEG + 5.0);
        ElapsedTime stallTimer = new ElapsedTime();
        double lastPos = readSample(0.0).quadPosDeg;
        double lastTelem = 0.0;
        double prevSec = 0.0;
        double stictionBoostV = 0.0;
        ElapsedTime timer = new ElapsedTime();

        while (opModeIsActive()) {
            double now = timer.seconds();
            double dt = Math.max(0.001, Math.min(0.05, now - prevSec));
            prevSec = now;

            clearHubCaches();
            DeviceEncoder.read();
            double pos = DeviceEncoder.getPosition();
            double vBus = readCachedVoltage(false);
            checkSafetyOrAbort(pos, vBus);

            double err = clampedTarget - pos;
            double vel = DeviceEncoder.getVelocity();
            if (Math.abs(err) < 1.5 && Math.abs(vel) < 10.0) {
                break;
            }

            // Ramp stiction breakaway boost whenever stuck near zero speed; decay fast once moving
            if (Math.abs(vel) < 4.0) {
                stictionBoostV = Math.min(2.8, stictionBoostV + 1.8 * dt);
            } else if (Math.abs(vel) > 6.0) {
                stictionBoostV = Math.max(0.0, stictionBoostV - 6.0 * dt);
            }

            double refVel = Range.clip(err * 3.0, -speedDegPerSec, speedDegPerSec);
            double cmdV = Math.signum(err) * (0.65 + stictionBoostV) + 0.018 * refVel + 0.025 * (refVel - vel);
            double u = Range.clip(cmdV / vBus, -0.45, 0.45);
            motorTurret.setPower(u);

            if (Math.abs(pos - lastPos) > 0.5) {
                lastPos = pos;
                stallTimer.reset();
            } else if (stallTimer.seconds() > STALL_TIMEOUT_SEC) {
                throw new CalibrationAbortException(String.format(Locale.US,
                        "Stalled while moving to %.1f deg (%s | pos=%.2f, err=%.2f, vel=%.1f, cmdV=%.2f V)",
                        clampedTarget, label, pos, err, vel, cmdV));
            }

            if (now - lastTelem > 0.10) {
                lastTelem = now;
                telemetry.addData("Phase", label);
                telemetry.addData("Pos -> Tgt", "%.1f -> %.1f deg (V=%.2f)", pos, clampedTarget, cmdV);
                telemetry.update();
            }
        }
        motorTurret.setPower(0.0);
    }

    private void waitUntilTurretStopped(String label) {
        motorTurret.setPower(0.0);
        ElapsedTime timer = new ElapsedTime();
        ElapsedTime quietTimer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < 1.5) {
            clearHubCaches();
            DeviceEncoder.read();
            checkSafetyOrAbort(DeviceEncoder.getPosition());
            if (Math.abs(DeviceEncoder.getVelocity()) > 3.0) {
                quietTimer.reset();
            }
            if (timer.seconds() > 0.18 && quietTimer.seconds() > 0.12) {
                break;
            }
            telemetry.addData("Phase", label);
            telemetry.addData("Vel", "%.1f deg/s", DeviceEncoder.getVelocity());
            telemetry.update();
            sleep(8);
        }
    }

    private TimeSample readSample(double powerCmd) {
        return readSampleAt(getRuntime(), powerCmd);
    }

    private TimeSample readSampleAt(double tSec, double powerCmd) {
        clearHubCaches();
        DeviceEncoder.read();
        double pos = DeviceEncoder.getPosition();
        double vBus = readCachedVoltage(false);
        checkSafetyOrAbort(pos, vBus);
        return captureCurrentSample(tSec, vBus, powerCmd);
    }

    private TimeSample captureCurrentSample(double tSec, double vBus, double powerCmd) {
        double mPos = motorTurret.getCurrentPosition() / TurretController.MOTOR_TICKS_PER_TURRET_DEG;
        double mVel = motorTurret.getVelocity() / TurretController.MOTOR_TICKS_PER_TURRET_DEG;
        double fwRadS = (motorExtake.getVelocity() / DeviceExtake.FLYWHEEL_TICKS_PER_REV) * (2.0 * Math.PI);
        return new TimeSample(
                tSec,
                vBus,
                powerCmd,
                DeviceEncoder.getPosition(),
                DeviceEncoder.getVelocity(),
                mPos,
                mVel,
                fwRadS
        );
    }

    private void checkSafetyOrAbort(double posDeg) {
        checkSafetyOrAbort(posDeg, readCachedVoltage(false));
    }

    private void checkSafetyOrAbort(double posDeg, double vBus) {
        if (!DeviceEncoder.isHealthy()) {
            throw new CalibrationAbortException(String.format(Locale.US,
                    "OctoQuad health lost! connected=%s seeded=%s syncErr=%.2f deg",
                    DeviceEncoder.isConnected(), DeviceEncoder.isSeeded(), DeviceEncoder.getSyncError()));
        }
        if (Math.abs(posDeg) >= HARD_ABORT_LIMIT_DEG) {
            throw new CalibrationAbortException(String.format(Locale.US,
                    "HARD SAFETY ABORT: Turret reached %.1f deg (limit +/-%.0f deg, wiring +/-%.0f deg)!",
                    posDeg, HARD_ABORT_LIMIT_DEG, PHYSICAL_WIRING_LIMIT_DEG));
        }
        if (vBus < MIN_SAFE_VOLTAGE) {
            throw new CalibrationAbortException(String.format(Locale.US,
                    "Battery brownout detected (%.2f V < %.1f V)!", vBus, MIN_SAFE_VOLTAGE));
        }
    }

    private void clearHubCaches() {
        for (LynxModule module : lynxModules) {
            module.clearBulkCache();
        }
    }

    private double readCachedVoltage(boolean forceRefresh) {
        long nowNs = System.nanoTime();
        if (forceRefresh || lastVoltageReadNs == 0L || (nowNs - lastVoltageReadNs) >= VOLTAGE_CACHE_NS) {
            cachedBusVoltage = readVoltage();
            lastVoltageReadNs = nowNs;
        }
        return cachedBusVoltage;
    }

    private double readVoltage() {
        double v = (voltageSensor != null) ? voltageSensor.getVoltage() : 12.0;
        return (Double.isFinite(v) && v > 4.0) ? v : 12.0;
    }

    private void stopAllMotors() {
        if (motorTurret != null) motorTurret.setPower(0.0);
        if (motorExtake != null) motorExtake.setPower(0.0);
    }

    private void displayResultsPage(int page, CalibrationResult res, VerifySummary verify) {
        TurretController.Params p = res.params;
        telemetry.addData("CALIBRATION COMPLETE", "Page %d/3 [A]=next page | [B]=exit (full copy block in Logcat)",
                page + 1);
        if (page == 0) {
            telemetry.addLine("=== COPY INTO Configuration.java ===");
            telemetry.addData("MOTOR_ENC_CONN", "%s (ratio=%.4f)", res.stage0.motorEncoderConnected, res.stage0.motorToQuadRatio);
            telemetry.addData("KS_STATIC CW/CCW", "%.4f / %.4f V", p.kSStaticCwVolts, p.kSStaticCcwVolts);
            telemetry.addData("KS_KINETIC CW/CCW", "%.4f / %.4f V", p.kSKineticCwVolts, p.kSKineticCcwVolts);
            telemetry.addData("KV CW/CCW", "%.4f / %.4f V/(rad/s)", p.kVCwVoltsPerRadS, p.kVCcwVoltsPerRadS);
            telemetry.addData("KA", "%.5f V/(rad/s^2) (R^2=%.4f)", p.kAVoltsPerRadS2, res.dynOff.rSquared);
            telemetry.addData("WIRE c0/c1/c3", "%.4f / %.4f / %.5f", p.wireC0Volts, p.wireC1VoltsPerRad, p.wireC3VoltsPerRad3);
            telemetry.addData("FW dKv/dKs (kRad/s)", "%.4f / %.4f", p.flywheelDeltaKvPerKRadS, p.flywheelDeltaKsPerKRadS);
            telemetry.addData("GAIN k/wN/wO/z/col", "%.3f / %.1f / %.1f / %.2f / %.3f",
                    p.brakingHeadroomKappa, p.omegaN, p.omegaO, p.dampingRatio, p.collocatedBlend);
            telemetry.addData("SDTOC b/vSoft/BL", "%.2f / %.2f rad/s / %.2f deg",
                    p.sdTocBrakingBeta, p.sdTocSoftLandingVelRadS, p.measuredBacklashDeg);
            telemetry.addData("I_MAX_PLUG / DCM", "%.1f A / %.3f V", p.maxPluggingCurrentAmps, p.dcmLowDutyBoostVolts);
        } else if (page == 1) {
            telemetry.addLine("=== PHYSICAL & FLYWHEEL DIAGNOSTICS ===");
            telemetry.addData("Backlash / Runout", "BL=%.3f deg | 1x=%.3f | 2x=%.3f deg",
                    res.qs.backlashDeg, res.qs.encoderRunout1xDeg, res.qs.encoderRunout2xDeg);
            telemetry.addData("Timing", "dt=%.2f ms (p99=%.2f) | td=%.1fms | tauEff=%.2f ms",
                    res.dynOff.meanDtSec * 1000.0, res.dynOff.p99DtSec * 1000.0,
                    p.transportDelaySec * 1000.0, res.dynOff.tauEffSec * 1000.0);
            telemetry.addData("Plugging Sag", "minV=%.2f V (sag=%.2f V, Rbatt=%.3f ohm)",
                    res.dynOff.minPluggingVoltage, res.dynOff.pluggingSagVolts, res.dynOff.inferredBatteryResistanceOhms);
            if (res.fw.enabled) {
                telemetry.addData("FW Vibration", "f=%.1f Hz | rms=%.3f deg | 1x=%.3f deg | alias=%s",
                        res.fw.flywheelFreqHz, res.fw.stationaryPosRmsDeg, res.fw.goertzel1xAmpDeg, res.fw.aliasingWarning);
                telemetry.addData("FW Pinch / CombSag", "asym=%.3f V | minV=%.2f V",
                        res.fw.cwCcwPinchAsymmetryVolts, res.fw.combinedMinBusVoltage);
            } else {
                telemetry.addData("FW Pass", "SKIPPED");
            }
            for (int i = 0; i < res.warnings.size(); i++) {
                telemetry.addData("WARN " + (i + 1), res.warnings.get(i));
            }
        } else {
            telemetry.addLine("=== STAGE 5 CLOSED-LOOP VERIFICATION ===");
            if (verify == null) {
                telemetry.addLine("Stage 5 verification was skipped.");
            } else {
                telemetry.addData("Overall Verdict", "%s (maxOS=%.2f deg, maxHoldRms=%.3f deg, maxPos=%.1f deg)",
                        verify.allPassed ? "PASS" : "WARN",
                        verify.maxOvershootDeg, verify.maxHoldRmsDeg, verify.maxAbsPosDeg);
                for (StepVerifyMetric m : verify.steps) {
                    telemetry.addData(m.label, "t90=%.0f tS=%.0f OS=%.2f rms=%.2f std=%.2f %s",
                            m.riseTime10to90Ms, m.settleTime025Ms, m.overshootDeg, m.holdRmsDeg, m.holdStdDeg,
                            m.passed ? "OK" : "WARN");
                }
            }
        }
        telemetry.update();
    }

    // =========================================================================
    // Pure-Java Data Records (package-private for JUnit test suites)
    // =========================================================================
    static final class CalibrationAbortException extends RuntimeException {
        CalibrationAbortException(String message) {
            super(message);
        }
    }

    static final class TimeSample {
        final double tSec;
        final double busVoltage;
        final double powerCmd;
        final double quadPosDeg;
        final double quadVelHwDegS;
        final double motorPosDeg;
        final double motorVelDegS;
        final double flywheelVelRadS;

        TimeSample(double tSec, double busVoltage, double powerCmd,
                   double quadPosDeg, double quadVelHwDegS,
                   double motorPosDeg, double motorVelDegS, double flywheelVelRadS) {
            this.tSec = tSec;
            this.busVoltage = busVoltage;
            this.powerCmd = powerCmd;
            this.quadPosDeg = quadPosDeg;
            this.quadVelHwDegS = quadVelHwDegS;
            this.motorPosDeg = motorPosDeg;
            this.motorVelDegS = motorVelDegS;
            this.flywheelVelRadS = flywheelVelRadS;
        }
    }

    static final class Stage0Result {
        final boolean motorPolarityOk;
        final boolean motorEncoderConnected;
        final double motorToQuadRatio;
        final double maxSyncErrorDeg;

        Stage0Result(boolean motorPolarityOk, boolean motorEncoderConnected,
                     double motorToQuadRatio, double maxSyncErrorDeg) {
            this.motorPolarityOk = motorPolarityOk;
            this.motorEncoderConnected = motorEncoderConnected;
            this.motorToQuadRatio = motorToQuadRatio;
            this.maxSyncErrorDeg = maxSyncErrorDeg;
        }
    }

    static final class QuasiStaticResult {
        final double kSStaticCwVolts;
        final double kSStaticCcwVolts;
        final double wireC0Volts;
        final double wireC1VoltsPerRad;
        final double wireC3VoltsPerRad3;
        final double wireFitRmsVolts;
        final double qsKineticCwVolts;
        final double qsKineticCcwVolts;
        final double frictionTightSpotRangeVolts;
        final double backlashDeg;
        final double encoderRunout1xDeg;
        final double encoderRunout2xDeg;

        QuasiStaticResult(double kSStaticCwVolts, double kSStaticCcwVolts,
                          double wireC0Volts, double wireC1VoltsPerRad, double wireC3VoltsPerRad3,
                          double wireFitRmsVolts, double qsKineticCwVolts, double qsKineticCcwVolts,
                          double frictionTightSpotRangeVolts, double backlashDeg,
                          double encoderRunout1xDeg, double encoderRunout2xDeg) {
            this.kSStaticCwVolts = kSStaticCwVolts;
            this.kSStaticCcwVolts = kSStaticCcwVolts;
            this.wireC0Volts = wireC0Volts;
            this.wireC1VoltsPerRad = wireC1VoltsPerRad;
            this.wireC3VoltsPerRad3 = wireC3VoltsPerRad3;
            this.wireFitRmsVolts = wireFitRmsVolts;
            this.qsKineticCwVolts = qsKineticCwVolts;
            this.qsKineticCcwVolts = qsKineticCcwVolts;
            this.frictionTightSpotRangeVolts = frictionTightSpotRangeVolts;
            this.backlashDeg = backlashDeg;
            this.encoderRunout1xDeg = encoderRunout1xDeg;
            this.encoderRunout2xDeg = encoderRunout2xDeg;
        }

        double wireVolts(double thetaRad) {
            return wireC0Volts + wireC1VoltsPerRad * thetaRad
                    + wireC3VoltsPerRad3 * thetaRad * thetaRad * thetaRad;
        }
    }

    static final class DynamicFitResult {
        final double kA;
        final double kASe;
        final double kVCw;
        final double kVCcw;
        final double kVSe;
        final double kSKineticCw;
        final double kSKineticCcw;
        final double rSquared;
        final double transportDelaySec;
        final double tauEffSec;
        final double meanDtSec;
        final double p99DtSec;
        final double dcmLowDutyBoostVolts;
        final double minPluggingVoltage;
        final double pluggingSagVolts;
        final double inferredBatteryResistanceOhms;

        DynamicFitResult(double kA, double kASe, double kVCw, double kVCcw, double kVSe,
                         double kSKineticCw, double kSKineticCcw, double rSquared,
                         double transportDelaySec, double tauEffSec, double meanDtSec, double p99DtSec,
                         double dcmLowDutyBoostVolts, double minPluggingVoltage,
                         double pluggingSagVolts, double inferredBatteryResistanceOhms) {
            this.kA = kA;
            this.kASe = kASe;
            this.kVCw = kVCw;
            this.kVCcw = kVCcw;
            this.kVSe = kVSe;
            this.kSKineticCw = kSKineticCw;
            this.kSKineticCcw = kSKineticCcw;
            this.rSquared = rSquared;
            this.transportDelaySec = transportDelaySec;
            this.tauEffSec = tauEffSec;
            this.meanDtSec = meanDtSec;
            this.p99DtSec = p99DtSec;
            this.dcmLowDutyBoostVolts = dcmLowDutyBoostVolts;
            this.minPluggingVoltage = minPluggingVoltage;
            this.pluggingSagVolts = pluggingSagVolts;
            this.inferredBatteryResistanceOhms = inferredBatteryResistanceOhms;
        }
    }

    static final class FlywheelCouplingResult {
        final boolean enabled;
        final double measuredFlywheelVelRadS;
        final double flywheelFreqHz;
        final double stationaryPosRmsDeg;
        final double goertzel1xAmpDeg;
        final double goertzel2xAmpDeg;
        final boolean aliasingWarning;
        final double deltaKvPerKRadS;
        final double deltaKsPerKRadS;
        final double cwCcwPinchAsymmetryVolts;
        final double combinedMinBusVoltage;
        final double combinedSagVolts;

        FlywheelCouplingResult(boolean enabled, double measuredFlywheelVelRadS, double flywheelFreqHz,
                               double stationaryPosRmsDeg, double goertzel1xAmpDeg, double goertzel2xAmpDeg,
                               boolean aliasingWarning, double deltaKvPerKRadS, double deltaKsPerKRadS,
                               double cwCcwPinchAsymmetryVolts, double combinedMinBusVoltage,
                               double combinedSagVolts) {
            this.enabled = enabled;
            this.measuredFlywheelVelRadS = measuredFlywheelVelRadS;
            this.flywheelFreqHz = flywheelFreqHz;
            this.stationaryPosRmsDeg = stationaryPosRmsDeg;
            this.goertzel1xAmpDeg = goertzel1xAmpDeg;
            this.goertzel2xAmpDeg = goertzel2xAmpDeg;
            this.aliasingWarning = aliasingWarning;
            this.deltaKvPerKRadS = deltaKvPerKRadS;
            this.deltaKsPerKRadS = deltaKsPerKRadS;
            this.cwCcwPinchAsymmetryVolts = cwCcwPinchAsymmetryVolts;
            this.combinedMinBusVoltage = combinedMinBusVoltage;
            this.combinedSagVolts = combinedSagVolts;
        }

        static FlywheelCouplingResult disabled() {
            return new FlywheelCouplingResult(false, 0, 0, 0, 0, 0, false, 0, 0, 0, 12.0, 0);
        }
    }

    static final class StepVerifyMetric {
        final String label;
        final double startDeg;
        final double targetWrappedDeg;
        final double resolvedTargetDeg;
        final double riseTime10to90Ms;
        final double settleTime025Ms;
        final double overshootDeg;
        final double holdRmsDeg;
        final double holdMeanErrDeg;
        final double holdStdDeg;
        final double minBusVoltage;
        final double maxAbsPosDeg;
        final boolean passed;

        StepVerifyMetric(String label, double startDeg, double targetWrappedDeg, double resolvedTargetDeg,
                         double riseTime10to90Ms, double settleTime025Ms, double overshootDeg,
                         double holdRmsDeg, double holdMeanErrDeg, double holdStdDeg,
                         double minBusVoltage, double maxAbsPosDeg, boolean passed) {
            this.label = label;
            this.startDeg = startDeg;
            this.targetWrappedDeg = targetWrappedDeg;
            this.resolvedTargetDeg = resolvedTargetDeg;
            this.riseTime10to90Ms = riseTime10to90Ms;
            this.settleTime025Ms = settleTime025Ms;
            this.overshootDeg = overshootDeg;
            this.holdRmsDeg = holdRmsDeg;
            this.holdMeanErrDeg = holdMeanErrDeg;
            this.holdStdDeg = holdStdDeg;
            this.minBusVoltage = minBusVoltage;
            this.maxAbsPosDeg = maxAbsPosDeg;
            this.passed = passed;
        }
    }

    static final class VerifySummary {
        final List<StepVerifyMetric> steps;
        final double maxOvershootDeg;
        final double maxHoldRmsDeg;
        final double maxAbsPosDeg;
        final boolean allPassed;

        VerifySummary(List<StepVerifyMetric> steps, double maxOvershootDeg,
                      double maxHoldRmsDeg, double maxAbsPosDeg, boolean allPassed) {
            this.steps = steps;
            this.maxOvershootDeg = maxOvershootDeg;
            this.maxHoldRmsDeg = maxHoldRmsDeg;
            this.maxAbsPosDeg = maxAbsPosDeg;
            this.allPassed = allPassed;
        }
    }

    static final class CalibrationResult {
        final Stage0Result stage0;
        final QuasiStaticResult qs;
        final DynamicFitResult dynOff;
        final FlywheelCouplingResult fw;
        final TurretController.Params params;
        final List<String> warnings;

        CalibrationResult(Stage0Result stage0, QuasiStaticResult qs, DynamicFitResult dynOff,
                          FlywheelCouplingResult fw, TurretController.Params params, List<String> warnings) {
            this.stage0 = stage0;
            this.qs = qs;
            this.dynOff = dynOff;
            this.fw = fw;
            this.params = params;
            this.warnings = warnings;
        }
    }

    // =========================================================================
    // Pure-Java Statistical System-Identification & Gain-Synthesis Math
    // =========================================================================
    static final class CalibrationMath {

        private static final double DEG_TO_RAD = Math.PI / 180.0;

        /**
         * Separates position-dependent wire-loom torque V_wire(theta) = (V_cw + V_ccw) / 2 from
         * kinetic friction kS(theta) = (V_cw - V_ccw) / 2 across angle bins, fits a cubic wire
         * torque model c0 + c1*theta + c3*theta^3, and measures backlash + 1x/2x encoder runout.
         */
        static QuasiStaticResult analyzeQuasiStatic(
                double kSStaticCw, double kSStaticCcw,
                List<TimeSample> cwSweep, List<TimeSample> ccwSweep,
                boolean motorEncConnected
        ) {
            final int numBins = 40; // -200 to +200 deg in 10 deg bins
            final double binMinDeg = -200.0;
            final double binStepDeg = 10.0;

            double[] cwVSum = new double[numBins];
            double[] cwVelSum = new double[numBins];
            double[] cwDiffSum = new double[numBins];
            int[] cwCnt = new int[numBins];

            double[] ccwVSum = new double[numBins];
            double[] ccwVelSum = new double[numBins];
            double[] ccwDiffSum = new double[numBins];
            int[] ccwCnt = new int[numBins];

            double[] cwVelEst = computeSmoothedVelocitiesRadS(cwSweep);
            for (int i = 0; i < cwSweep.size(); i++) {
                TimeSample s = cwSweep.get(i);
                int b = (int) Math.floor((s.quadPosDeg - binMinDeg) / binStepDeg);
                if (b >= 0 && b < numBins && cwVelEst[i] > 0.15) {
                    cwVSum[b] += s.powerCmd * s.busVoltage;
                    cwVelSum[b] += cwVelEst[i];
                    cwDiffSum[b] += (s.motorPosDeg - s.quadPosDeg);
                    cwCnt[b]++;
                }
            }

            double[] ccwVelEst = computeSmoothedVelocitiesRadS(ccwSweep);
            for (int i = 0; i < ccwSweep.size(); i++) {
                TimeSample s = ccwSweep.get(i);
                int b = (int) Math.floor((s.quadPosDeg - binMinDeg) / binStepDeg);
                if (b >= 0 && b < numBins && ccwVelEst[i] < -0.15) {
                    ccwVSum[b] += s.powerCmd * s.busVoltage;
                    ccwVelSum[b] += ccwVelEst[i];
                    ccwDiffSum[b] += (s.motorPosDeg - s.quadPosDeg);
                    ccwCnt[b]++;
                }
            }

            List<Double> binThetaRad = new ArrayList<>();
            List<Double> binWireV = new ArrayList<>();
            List<Double> binFricV = new ArrayList<>();
            List<Double> binBacklash = new ArrayList<>();
            List<Double> binDiffMean = new ArrayList<>();

            for (int b = 0; b < numBins; b++) {
                if (cwCnt[b] >= 2 && ccwCnt[b] >= 2) {
                    double thRad = (binMinDeg + (b + 0.5) * binStepDeg) * DEG_TO_RAD;
                    double vCw = cwVSum[b] / cwCnt[b];
                    double vCcw = ccwVSum[b] / ccwCnt[b];
                    // Equal-and-opposite slow speeds cancel kV*v in (vCw + vCcw)/2
                    double wireV = 0.5 * (vCw + vCcw);
                    double fricPlusKv = 0.5 * (vCw - vCcw);

                    binThetaRad.add(thRad);
                    binWireV.add(wireV);
                    binFricV.add(fricPlusKv);

                    if (motorEncConnected) {
                        double dCw = cwDiffSum[b] / cwCnt[b];
                        double dCcw = ccwDiffSum[b] / ccwCnt[b];
                        binBacklash.add(Math.abs(dCw - dCcw));
                        binDiffMean.add(0.5 * (dCw + dCcw));
                    }
                }
            }

            // Fit wire torque V_wire(theta) = c0 + c1*theta + c3*theta^3 via 3x3 OLS
            double c0 = 0.0, c1 = 0.0, c3 = 0.0, wireRms = 0.0;
            if (binThetaRad.size() >= 6) {
                int m = binThetaRad.size();
                double[][] x = new double[m][3];
                double[] y = new double[m];
                for (int i = 0; i < m; i++) {
                    double th = binThetaRad.get(i);
                    x[i][0] = 1.0;
                    x[i][1] = th;
                    x[i][2] = th * th * th;
                    y[i] = binWireV.get(i);
                }
                double[] beta = solveHuberIrls(x, y, 6);
                c0 = beta[0];
                c1 = beta[1];
                c3 = beta[2];
                double sse = 0.0;
                for (int i = 0; i < m; i++) {
                    double pred = c0 + c1 * x[i][1] + c3 * x[i][2];
                    double r = y[i] - pred;
                    sse += r * r;
                }
                wireRms = Math.sqrt(sse / m);
            }

            double fricMed = binFricV.isEmpty() ? 0.5 * (kSStaticCw + kSStaticCcw) : median(binFricV);
            double fricMin = Double.POSITIVE_INFINITY, fricMax = Double.NEGATIVE_INFINITY;
            for (double v : binFricV) {
                fricMin = Math.min(fricMin, v);
                fricMax = Math.max(fricMax, v);
            }
            double tightSpotRange = binFricV.size() >= 2 ? (fricMax - fricMin) : 0.0;

            double backlashDeg = binBacklash.isEmpty() ? 0.0 : median(binBacklash);

            // Harmonic 1x & 2x runout of motor-minus-quad average angle (cancels backlash)
            double runout1x = 0.0, runout2x = 0.0;
            if (motorEncConnected && binDiffMean.size() >= 8) {
                int m = binDiffMean.size();
                double[][] xh = new double[m][5];
                double[] yh = new double[m];
                for (int i = 0; i < m; i++) {
                    double th = binThetaRad.get(i);
                    xh[i][0] = 1.0;
                    xh[i][1] = Math.cos(th);
                    xh[i][2] = Math.sin(th);
                    xh[i][3] = Math.cos(2.0 * th);
                    xh[i][4] = Math.sin(2.0 * th);
                    yh[i] = binDiffMean.get(i);
                }
                double[] bh = solveOls(xh, yh, null);
                runout1x = Math.hypot(bh[1], bh[2]);
                runout2x = Math.hypot(bh[3], bh[4]);
            }

            return new QuasiStaticResult(
                    kSStaticCw, kSStaticCcw,
                    c0, c1, c3, wireRms,
                    fricMed, fricMed, tightSpotRange,
                    backlashDeg, runout1x, runout2x
            );
        }

        /**
         * Identifies (kA, kV+, kV-, kS+, kS-) using integral-form Huber-IRLS regression across all
         * open-loop step and plugging traces, avoiding noisy double differentiation.
         */
        static DynamicFitResult fitDynamicModel(
                QuasiStaticResult qs,
                List<List<TimeSample>> stepTraces,
                List<List<TimeSample>> plugTraces,
                double restVoltage,
                double nominalArmatureOhm
        ) {
            return fitDynamicModel(qs, stepTraces, plugTraces, restVoltage, nominalArmatureOhm, true);
        }

        static DynamicFitResult fitDynamicModel(
                QuasiStaticResult qs,
                List<List<TimeSample>> stepTraces,
                List<List<TimeSample>> plugTraces,
                double restVoltage,
                double nominalArmatureOhm,
                boolean useMotorEncForDeadtime
        ) {
            // 1. Collect loop timing statistics & step-onset electronic deadtime.
            // Prefer collocated motorPosDeg for onset latency so gear backlash traversal (~10-15 ms)
            // is NEVER mistaken for electronic transport delay!
            List<Double> dts = new ArrayList<>();
            List<Double> onsetDelays = new ArrayList<>();
            for (List<TimeSample> tr : stepTraces) {
                for (int i = 1; i < tr.size(); i++) {
                    double dt = tr.get(i).tSec - tr.get(i - 1).tSec;
                    if (dt > 0.0002 && dt < 0.1) dts.add(dt);
                }
                double onset = estimateStepOnsetLatency(tr, useMotorEncForDeadtime);
                if (Double.isFinite(onset)) onsetDelays.add(onset);
            }

            double meanDt = dts.isEmpty() ? 0.005 : mean(dts);
            double p99Dt = dts.isEmpty() ? 0.010 : percentile(dts, 0.99);
            // Measure true actuator command-to-motion transport delay (~1.8-2.5 ms on Control Hub)
            // separately from conservative effective Nyquist phase lag tauEff (which includes ZOH
            // half-step lag 0.5*dt + p99 jitter margin for bounding omegaN).
            double rawTransportDelay = onsetDelays.isEmpty()
                    ? 0.0022
                    : clamp(median(onsetDelays), 0.0022, 0.0080);
            double jitterMargin = 0.25 * Math.max(0.0, p99Dt - meanDt);
            double tauEff = clamp(Math.max(rawTransportDelay, 0.45 * meanDt) + 0.5 * meanDt + jitterMargin,
                    0.005, 0.030);

            // 2. Build integral-form regression rows across all constant-sign active windows
            //    int(V - V_wire) dt = kA*dv + kV+*dTheta+ + kV-*dTheta- + kS+*dt+ + kS-*dt-
            List<double[]> rowsX = new ArrayList<>();
            List<Double> rowsY = new ArrayList<>();
            List<double[]> steadyPoints = new ArrayList<>(); // {absVApplied, absOmegaRadS}

            List<List<TimeSample>> allTraces = new ArrayList<>(stepTraces.size() + plugTraces.size());
            allTraces.addAll(stepTraces);
            allTraces.addAll(plugTraces);

            for (List<TimeSample> tr : allTraces) {
                if (tr.size() < 12) continue;
                double[] vRadS = computeSmoothedVelocitiesRadS(tr);

                // Find active non-zero-power intervals with consistent velocity sign
                int n = tr.size();
                int idx = 2;
                while (idx < n - 3) {
                    if (Math.abs(tr.get(idx).powerCmd) < 0.05 || Math.abs(vRadS[idx]) < 0.80) {
                        idx++;
                        continue;
                    }
                    int velSign = vRadS[idx] >= 0.0 ? +1 : -1;
                    int segStart = idx;
                    // Skip transport delay + backlash engagement settle after any power transition
                    if (segStart > 0 && Math.abs(tr.get(segStart).powerCmd - tr.get(segStart - 1).powerCmd) > 0.15) {
                        segStart = Math.min(n - 3, segStart + Math.max(2, (int) Math.round(rawTransportDelay / Math.max(0.001, meanDt)) + 1));
                    }
                    int segEnd = segStart;
                    while (segEnd < n - 2
                            && Math.abs(tr.get(segEnd).powerCmd) >= 0.05
                            && (velSign * vRadS[segEnd]) > 0.20
                            && Math.abs(tr.get(segEnd).powerCmd - tr.get(segStart).powerCmd) < 0.05) {
                        segEnd++;
                    }
                    int len = segEnd - segStart;
                    if (len >= 5) {
                        // Extract overlapping windows (both short accel windows and longer steady windows)
                        int winSteps = Math.max(3, Math.min(12, len / 2));
                        int stride = Math.max(1, winSteps / 2);
                        for (int a = segStart; a + winSteps <= segEnd; a += stride) {
                            int b = a + winSteps;
                            double dtWin = tr.get(b).tSec - tr.get(a).tSec;
                            if (dtWin < 0.012 || dtWin > 0.20) continue;

                            double intV = 0.0;
                            for (int k = a; k < b; k++) {
                                TimeSample s0 = tr.get(k);
                                TimeSample s1 = tr.get(k + 1);
                                double h = s1.tSec - s0.tSec;
                                double vNet0 = s0.powerCmd * s0.busVoltage - qs.wireVolts(s0.quadPosDeg * DEG_TO_RAD);
                                double vNet1 = s1.powerCmd * s1.busVoltage - qs.wireVolts(s1.quadPosDeg * DEG_TO_RAD);
                                intV += 0.5 * (vNet0 + vNet1) * h;
                            }

                            double dVel = vRadS[b] - vRadS[a];
                            double dTheta = (tr.get(b).quadPosDeg - tr.get(a).quadPosDeg) * DEG_TO_RAD;

                            double[] row = new double[5];
                            row[0] = dVel;
                            if (velSign > 0) {
                                row[1] = dTheta;
                                row[3] = dtWin;
                            } else {
                                row[2] = dTheta; // negative
                                row[4] = -dtWin; // negative so kS- > 0
                            }
                            rowsX.add(row);
                            rowsY.add(intV);

                            // Collect quasi-steady points (|dVel/dt| < 1.5 rad/s^2) for DCM diagnostic
                            if (Math.abs(dVel / dtWin) < 1.5 && Math.abs(dTheta / dtWin) > 0.5) {
                                steadyPoints.add(new double[]{Math.abs(intV / dtWin), Math.abs(dTheta / dtWin)});
                            }
                        }
                    }
                    idx = Math.max(idx + 1, segEnd);
                }
            }

            if (rowsX.size() < 10) {
                throw new CalibrationAbortException(
                        "Insufficient dynamic excitation windows (" + rowsX.size() + ") for SysId fit.");
            }

            int m = rowsX.size();
            double[][] xMat = new double[m][5];
            double[] yVec = new double[m];
            for (int i = 0; i < m; i++) {
                xMat[i] = rowsX.get(i);
                yVec[i] = rowsY.get(i);
            }

            double[] weights = new double[m];
            Arrays.fill(weights, 1.0);
            double[] beta = solveHuberIrlsWithWeights(xMat, yVec, weights, 8);

            // Compute R^2 and parameter standard errors
            double yMean = mean(rowsY);
            double ssRes = 0.0, ssTot = 0.0;
            for (int i = 0; i < m; i++) {
                double pred = dot(xMat[i], beta);
                double r = yVec[i] - pred;
                ssRes += weights[i] * r * r;
                double dy = yVec[i] - yMean;
                ssTot += weights[i] * dy * dy;
            }
            double r2 = (ssTot > 1e-12) ? (1.0 - ssRes / ssTot) : 0.0;
            double sigma2 = ssRes / Math.max(1, m - 5);
            double[][] cov = computeNormalInverse(xMat, weights);
            double kASe = (cov != null && cov[0][0] > 0) ? Math.sqrt(cov[0][0] * sigma2) : 0.0;
            double kVSe = (cov != null && cov[1][1] > 0) ? Math.sqrt(cov[1][1] * sigma2) : 0.0;

            double kA = clamp(beta[0], 0.005, 2.0);
            double kVCw = clamp(beta[1], 0.15, 5.0);
            double kVCcw = clamp(beta[2], 0.15, 5.0);
            double kSCw = clamp(beta[3], 0.05, 3.0);
            double kSCcw = clamp(beta[4], 0.05, 3.0);

            // 3. DCM low-duty nonlinearity estimate (mean excess voltage needed at low speeds < 3.5 rad/s)
            double kVAvg = 0.5 * (kVCw + kVCcw);
            double kSAvg = 0.5 * (kSCw + kSCcw);
            double lowResidSum = 0.0;
            int lowCnt = 0;
            for (double[] pt : steadyPoints) {
                if (pt[1] < 3.5) {
                    double linearPredV = kSAvg + kVAvg * pt[1];
                    lowResidSum += (pt[0] - linearPredV);
                    lowCnt++;
                }
            }
            double dcmBoost = (lowCnt >= 4 && Math.abs(lowResidSum / lowCnt) > 0.12)
                    ? clamp(lowResidSum / lowCnt, -0.5, 0.5)
                    : 0.0;

            // 4. Plugging minimum bus voltage & battery internal resistance estimate
            double minPlugV = restVoltage;
            double estPlugCurrentAtMin = 0.0;
            for (List<TimeSample> pt : plugTraces) {
                double[] vRadS = computeSmoothedVelocitiesRadS(pt);
                for (int i = 0; i < pt.size(); i++) {
                    TimeSample s = pt.get(i);
                    // Plugging: power opposes velocity
                    if (s.powerCmd * vRadS[i] < -0.5) {
                        if (s.busVoltage < minPlugV) {
                            minPlugV = s.busVoltage;
                            double vAcrossR = Math.abs(s.powerCmd * s.busVoltage - kVAvg * vRadS[i]);
                            estPlugCurrentAtMin = vAcrossR / Math.max(0.5, nominalArmatureOhm);
                        }
                    }
                }
            }
            double sag = Math.max(0.0, restVoltage - minPlugV);
            double rBatt = (estPlugCurrentAtMin > 3.0) ? clamp(sag / estPlugCurrentAtMin, 0.02, 0.80) : 0.15;

            return new DynamicFitResult(
                    kA, kASe, kVCw, kVCcw, kVSe, kSCw, kSCcw, r2,
                    rawTransportDelay, tauEff, meanDt, p99Dt, dcmBoost, minPlugV, sag, rBatt
            );
        }

        /**
         * Analyzes Flywheel-ON stationary vibration (RMS + Goertzel 1x/2x harmonic amplitudes at
         * flywheel spin frequency) and compares Flywheel-ON vs Flywheel-OFF dynamic fits.
         */
        static FlywheelCouplingResult analyzeFlywheelCoupling(
                List<TimeSample> stationarySamples, DynamicFitResult dynOff, DynamicFitResult dynOn
        ) {
            int n = stationarySamples.size();
            if (n < 20) {
                return FlywheelCouplingResult.disabled();
            }

            double fwVelSum = 0.0;
            double posSum = 0.0;
            double dtSum = 0.0;
            double minV = dynOn.minPluggingVoltage;
            for (int i = 0; i < n; i++) {
                TimeSample s = stationarySamples.get(i);
                fwVelSum += Math.abs(s.flywheelVelRadS);
                posSum += s.quadPosDeg;
                minV = Math.min(minV, s.busVoltage);
                if (i > 0) dtSum += (s.tSec - stationarySamples.get(i - 1).tSec);
            }

            double fwRadS = fwVelSum / n;
            double fwFreqHz = fwRadS / (2.0 * Math.PI);
            double posMean = posSum / n;
            double meanDt = dtSum / Math.max(1, n - 1);
            double nyquistHz = 0.5 / Math.max(1e-4, meanDt);
            boolean aliasingWarn = fwFreqHz > 0.90 * nyquistHz;

            double varSum = 0.0;
            for (int i = 0; i < n; i++) {
                double d = stationarySamples.get(i).quadPosDeg - posMean;
                varSum += d * d;
            }
            double posRms = Math.sqrt(varSum / n);

            // Single-frequency DFT (Goertzel-equivalent exact time-stamped projection, immune to dt jitter!)
            double amp1x = computeHarmonicAmplitudeDeg(stationarySamples, posMean, fwFreqHz);
            double amp2x = computeHarmonicAmplitudeDeg(stationarySamples, posMean, 2.0 * fwFreqHz);

            double fwKRadS = Math.max(0.05, fwRadS * 1e-3);
            double kVOffAvg = 0.5 * (dynOff.kVCw + dynOff.kVCcw);
            double kVOnAvg = 0.5 * (dynOn.kVCw + dynOn.kVCcw);
            double kSOffAvg = 0.5 * (dynOff.kSKineticCw + dynOff.kSKineticCcw);
            double kSOnAvg = 0.5 * (dynOn.kSKineticCw + dynOn.kSKineticCcw);

            double deltaKvPerKRadS = (kVOnAvg - kVOffAvg) / fwKRadS;
            double deltaKsPerKRadS = (kSOnAvg - kSOffAvg) / fwKRadS;

            // CW vs CCW pitch-pinch asymmetry difference (on minus off) at ~6 rad/s
            double asymOff = (dynOff.kVCw - dynOff.kVCcw) * 6.0 + (dynOff.kSKineticCw - dynOff.kSKineticCcw);
            double asymOn = (dynOn.kVCw - dynOn.kVCcw) * 6.0 + (dynOn.kSKineticCw - dynOn.kSKineticCcw);
            double pinchAsym = asymOn - asymOff;

            double combinedSag = Math.max(dynOn.pluggingSagVolts, 0.0);

            return new FlywheelCouplingResult(
                    true, fwRadS, fwFreqHz, posRms, amp1x, amp2x, aliasingWarn,
                    deltaKvPerKRadS, deltaKsPerKRadS, pinchAsym, minV, combinedSag
            );
        }

        /**
         * Closed-form optimal Damped-PTOS + ESO + collocated gain synthesis from identified parameters.
         */
        static CalibrationResult synthesizeCalibration(
                Stage0Result stage0, QuasiStaticResult qs, DynamicFitResult dynOff,
                FlywheelCouplingResult fw, double restVoltage
        ) {
            TurretController.Params p = new TurretController.Params();
            List<String> warnings = new ArrayList<>();

            p.minHardLimitDeg = -PHYSICAL_WIRING_LIMIT_DEG;
            p.maxHardLimitDeg = PHYSICAL_WIRING_LIMIT_DEG;
            p.minSoftLimitDeg = -255.0;
            p.maxSoftLimitDeg = 255.0;
            p.barrierLimitDeg = 265.0;

            p.kSStaticCwVolts = Math.max(qs.kSStaticCwVolts, dynOff.kSKineticCw);
            p.kSStaticCcwVolts = Math.max(qs.kSStaticCcwVolts, dynOff.kSKineticCcw);
            p.kSKineticCwVolts = dynOff.kSKineticCw;
            p.kSKineticCcwVolts = dynOff.kSKineticCcw;
            p.kVCwVoltsPerRadS = dynOff.kVCw;
            p.kVCcwVoltsPerRadS = dynOff.kVCcw;
            p.kAVoltsPerRadS2 = dynOff.kA;

            // Only retain wire-loom cubic feedforward if statistically meaningful (> 0.05 V peak)
            double peakWireV = Math.max(
                    Math.abs(qs.wireVolts(3.5)),
                    Math.abs(qs.wireVolts(-3.5))
            );
            if (peakWireV > 0.05) {
                p.wireC0Volts = qs.wireC0Volts;
                p.wireC1VoltsPerRad = qs.wireC1VoltsPerRad;
                p.wireC3VoltsPerRad3 = qs.wireC3VoltsPerRad3;
            }

            // Retain flywheel drag deltas only when raw measured shift clearly exceeds thermal grease drift
            if (fw.enabled) {
                double fwKRadS = Math.max(0.05, fw.measuredFlywheelVelRadS * 1e-3);
                double rawDeltaKv = Math.abs(fw.deltaKvPerKRadS * fwKRadS);
                double rawDeltaKs = Math.abs(fw.deltaKsPerKRadS * fwKRadS);
                p.flywheelDeltaKvPerKRadS = (rawDeltaKv > 0.04)
                        ? clamp(fw.deltaKvPerKRadS, -0.5, 1.5) : 0.0;
                p.flywheelDeltaKsPerKRadS = (rawDeltaKs > 0.14)
                        ? clamp(fw.deltaKsPerKRadS, -0.5, 1.5) : 0.0;
            }

            p.armatureResistanceOhms = NOMINAL_ARMATURE_OHM;
            p.dcmLowDutyBoostVolts = dynOff.dcmLowDutyBoostVolts;
            p.nominalVoltage = clamp(restVoltage, 11.0, 13.5);
            // Use true measured actuator pipeline delay (ZOH ESO already accounts for 0.5*dt ZOH lag;
            // inflating transportDelaySec to tauEff double-counts u_{k-1} in the Smith predictor!).
            p.transportDelaySec = clamp(dynOff.transportDelaySec, 0.0015, 0.0060);

            // Plugging current cap based on worst observed battery voltage sag
            double worstSag = fw.enabled ? Math.max(dynOff.pluggingSagVolts, fw.combinedSagVolts) : dynOff.pluggingSagVolts;
            double worstMinV = fw.enabled ? Math.min(dynOff.minPluggingVoltage, fw.combinedMinBusVoltage) : dynOff.minPluggingVoltage;
            if (worstMinV < 9.8 && dynOff.inferredBatteryResistanceOhms > 0.05) {
                double safeI = (restVoltage - 9.8) / dynOff.inferredBatteryResistanceOhms;
                p.maxPluggingCurrentAmps = clamp(safeI, 9.0, 15.0);
                warnings.add(String.format(Locale.US,
                        "High plugging sag (minV=%.2fV); capped plugging current to %.1fA.", worstMinV, p.maxPluggingCurrentAmps));
            } else {
                p.maxPluggingCurrentAmps = 14.0;
            }

            // Braking headroom kappa: reserves margin for voltage sag + thermal R_a drift
            p.brakingHeadroomKappa = clamp(0.92 - 0.04 * worstSag, 0.82, 0.93);

            // Closed-loop bandwidth omegaN MUST strictly respect:
            //   1. Nyquist delay phase-margin ceiling (0.26 / tauEff)
            //   2. ESO time-scale separation (omegaO >= 2.4 * omegaN, with omegaO bounded by BOTH
            //      meanDt and p99Dt jitter spikes so high-gain ESO never buzzes inside backlash)
            //   3. Vibration noise & worst-case local gear-backlash (BL + 1x runout) ceiling
            double meanDtSafe = Math.max(0.002, dynOff.meanDtSec);
            double p99DtSafe = Math.max(meanDtSafe, dynOff.p99DtSec);
            double omegaOMaxDiscrete = Math.min(0.58 / meanDtSafe, 0.84 / p99DtSafe);
            double omegaNDelay = 0.27 / Math.max(0.004, dynOff.tauEffSec);
            double omegaNEsoBound = omegaOMaxDiscrete / 2.4;

            double omegaNNoise = 60.0;
            if (fw.enabled && fw.stationaryPosRmsDeg > 0.04) {
                double sigmaRad = fw.stationaryPosRmsDeg * DEG_TO_RAD;
                omegaNNoise = Math.sqrt(0.35 / Math.max(1e-7, p.kAVoltsPerRadS2 * sigmaRad));
            }
            double worstLocalBl = qs.backlashDeg + qs.encoderRunout1xDeg;
            double omegaNBacklash = (worstLocalBl > 0.5)
                    ? (32.0 / Math.sqrt(Math.max(1.0, worstLocalBl)))
                    : 50.0;

            double omegaNBound = Math.min(Math.min(omegaNDelay, omegaNEsoBound),
                    Math.min(omegaNNoise, omegaNBacklash));
            p.omegaN = clamp(omegaNBound, 16.0, 42.0);
            p.dampingRatio = (qs.backlashDeg > 0.4) ? (p.omegaN >= 20.5 ? 1.14 : 1.08) : 1.02;

            // ESO bandwidth: 2.4 * omegaN, bounded strictly by discrete observer stability
            p.omegaO = clamp(2.4 * p.omegaN, 32.0, Math.min(140.0, omegaOMaxDiscrete));

            // Dual-encoder collocated velocity blend scaled conservatively to measured backlash
            if (!stage0.motorEncoderConnected) {
                p.collocatedBlend = 0.0;
                warnings.add("motorTurret internal encoder not detected: collocated damping disabled.");
            } else {
                p.collocatedBlend = clamp(0.08 + 0.08 * qs.backlashDeg, 0.10, 0.22);
            }

            // Composite SD-TOC parameters derived directly from measured backlash, loop jitter & plant alpha
            double kVAvg = 0.5 * (p.kVCwVoltsPerRadS + p.kVCcwVoltsPerRadS);
            double alphaAvg = kVAvg / Math.max(1e-4, p.kAVoltsPerRadS2);
            p.enableSdToc = true;
            p.measuredBacklashDeg = clamp(qs.backlashDeg, 0.0, 4.0);
            p.sdTocBrakingBeta = (p99DtSafe > 0.016 || worstLocalBl > 1.2) ? 0.48 : 0.55;
            p.sdTocSoftLandingVelRadS = clamp(0.095 * alphaAvg, 0.8, 2.8);

            // Diagnostic warnings
            if (dynOff.rSquared < 0.85) {
                warnings.add(String.format(Locale.US, "Low dynamic fit R^2=%.3f (check friction/slips).", dynOff.rSquared));
            }
            if (qs.backlashDeg > 2.0) {
                warnings.add(String.format(Locale.US, "Large gear backlash %.2f deg; tighten 64T/176T mesh.", qs.backlashDeg));
            }
            if (qs.encoderRunout1xDeg > 0.6 || qs.encoderRunout2xDeg > 0.6) {
                warnings.add(String.format(Locale.US,
                        "Encoder drive runout 1x=%.2f/2x=%.2f deg; check 2:1 overdrive alignment.",
                        qs.encoderRunout1xDeg, qs.encoderRunout2xDeg));
            }
            if (fw.enabled && fw.aliasingWarning) {
                warnings.add(String.format(Locale.US,
                        "Flywheel %.1f Hz approaches loop Nyquist %.1f Hz; keep loop lean!",
                        fw.flywheelFreqHz, 0.5 / Math.max(1e-4, dynOff.meanDtSec)));
            }
            if (fw.enabled && Math.abs(fw.cwCcwPinchAsymmetryVolts) > 0.45) {
                warnings.add(String.format(Locale.US,
                        "Flywheel gyro pitch-pinch asymmetry %.2f V; check turret bearing preload.",
                        fw.cwCcwPinchAsymmetryVolts));
            }

            return new CalibrationResult(stage0, qs, dynOff, fw, p, warnings);
        }

        static StepVerifyMetric analyzeVerificationStep(
                String label, double startDeg, double targetWrappedDeg, double resolvedTargetDeg,
                List<double[]> trace, double minBusVoltage, double maxAbsPosDeg
        ) {
            double totalMove = resolvedTargetDeg - startDeg;
            double absMove = Math.abs(totalMove);
            double sign = totalMove >= 0 ? 1.0 : -1.0;

            double t10 = Double.NaN, t90 = Double.NaN;
            double maxOvershoot = 0.0;
            double lastOutsideSettle = 0.0;

            for (double[] row : trace) {
                double t = row[0];
                double pos = row[1];
                double err = resolvedTargetDeg - pos;

                if (absMove > 1.0) {
                    double progress = sign * (pos - startDeg) / absMove;
                    if (Double.isNaN(t10) && progress >= 0.10) t10 = t;
                    if (Double.isNaN(t90) && progress >= 0.90) t90 = t;
                    double oversh = sign * (pos - resolvedTargetDeg);
                    if (oversh > maxOvershoot) maxOvershoot = oversh;
                }
                if (Math.abs(err) > 0.25) {
                    lastOutsideSettle = t;
                }
            }

            double riseMs = (!Double.isNaN(t10) && !Double.isNaN(t90)) ? (t90 - t10) * 1000.0 : Double.NaN;
            double settleMs = lastOutsideSettle * 1000.0;

            // Steady-state RMS, mean static error, and oscillation std over final 350 ms
            double endT = trace.isEmpty() ? 0.0 : trace.get(trace.size() - 1)[0];
            double errSum = 0.0;
            double sqSum = 0.0;
            int holdCnt = 0;
            for (double[] row : trace) {
                if (row[0] >= endT - 0.35) {
                    double err = resolvedTargetDeg - row[1];
                    errSum += err;
                    sqSum += err * err;
                    holdCnt++;
                }
            }
            double holdRms = holdCnt > 0 ? Math.sqrt(sqSum / holdCnt) : Double.NaN;
            double holdMean = holdCnt > 0 ? (errSum / holdCnt) : Double.NaN;
            double holdVar = holdCnt > 0 ? Math.max(0.0, (sqSum / holdCnt) - holdMean * holdMean) : Double.NaN;
            double holdStd = holdCnt > 0 ? Math.sqrt(holdVar) : Double.NaN;
            boolean passed = maxOvershoot < 0.8 && holdRms < 0.25 && maxAbsPosDeg < 265.0;

            return new StepVerifyMetric(
                    label, startDeg, targetWrappedDeg, resolvedTargetDeg,
                    riseMs, settleMs, maxOvershoot, holdRms, holdMean, holdStd,
                    minBusVoltage, maxAbsPosDeg, passed
            );
        }

        static VerifySummary summarizeVerification(List<StepVerifyMetric> steps) {
            double maxOs = 0.0, maxRms = 0.0, maxPos = 0.0;
            boolean allOk = !steps.isEmpty();
            for (StepVerifyMetric m : steps) {
                maxOs = Math.max(maxOs, m.overshootDeg);
                maxRms = Math.max(maxRms, m.holdRmsDeg);
                maxPos = Math.max(maxPos, m.maxAbsPosDeg);
                if (!m.passed) allOk = false;
            }
            return new VerifySummary(steps, maxOs, maxRms, maxPos, allOk);
        }

        static String formatConfigurationSnippet(CalibrationResult res, VerifySummary verify) {
            TurretController.Params p = res.params;
            StringBuilder sb = new StringBuilder();
            sb.append("// === CalibrateTurretController Output (copy into Configuration.java) ===\n");
            sb.append(String.format(Locale.US, "public static boolean TURRET_MOTOR_ENCODER_CONNECTED = %s;\n",
                    res.stage0.motorEncoderConnected));
            sb.append(String.format(Locale.US, "public static double TURRET_KS_STATIC_CW_V = %.4f;\n", p.kSStaticCwVolts));
            sb.append(String.format(Locale.US, "public static double TURRET_KS_STATIC_CCW_V = %.4f;\n", p.kSStaticCcwVolts));
            sb.append(String.format(Locale.US, "public static double TURRET_KS_KINETIC_CW_V = %.4f;\n", p.kSKineticCwVolts));
            sb.append(String.format(Locale.US, "public static double TURRET_KS_KINETIC_CCW_V = %.4f;\n", p.kSKineticCcwVolts));
            sb.append(String.format(Locale.US, "public static double TURRET_KV_CW_V_PER_RAD_S = %.5f;\n", p.kVCwVoltsPerRadS));
            sb.append(String.format(Locale.US, "public static double TURRET_KV_CCW_V_PER_RAD_S = %.5f;\n", p.kVCcwVoltsPerRadS));
            sb.append(String.format(Locale.US, "public static double TURRET_KA_V_PER_RAD_S2 = %.5f;\n", p.kAVoltsPerRadS2));
            sb.append(String.format(Locale.US, "public static double TURRET_WIRE_C0_V = %.5f;\n", p.wireC0Volts));
            sb.append(String.format(Locale.US, "public static double TURRET_WIRE_C1_V_PER_RAD = %.5f;\n", p.wireC1VoltsPerRad));
            sb.append(String.format(Locale.US, "public static double TURRET_WIRE_C3_V_PER_RAD3 = %.6f;\n", p.wireC3VoltsPerRad3));
            sb.append(String.format(Locale.US, "public static double TURRET_FW_DELTA_KV_PER_KRAD_S = %.5f;\n", p.flywheelDeltaKvPerKRadS));
            sb.append(String.format(Locale.US, "public static double TURRET_FW_DELTA_KS_PER_KRAD_S = %.5f;\n", p.flywheelDeltaKsPerKRadS));
            sb.append(String.format(Locale.US, "public static double TURRET_MAX_PLUGGING_CURRENT_A = %.2f;\n", p.maxPluggingCurrentAmps));
            sb.append(String.format(Locale.US, "public static double TURRET_DCM_LOW_DUTY_BOOST_V = %.4f;\n", p.dcmLowDutyBoostVolts));
            sb.append(String.format(Locale.US, "public static double TURRET_TRANSPORT_DELAY_SEC = %.5f;\n", p.transportDelaySec));
            sb.append(String.format(Locale.US, "public static double TURRET_BRAKING_KAPPA = %.3f;\n", p.brakingHeadroomKappa));
            sb.append(String.format(Locale.US, "public static double TURRET_OMEGA_N_RAD_S = %.2f;\n", p.omegaN));
            sb.append(String.format(Locale.US, "public static double TURRET_DAMPING_RATIO = %.2f;\n", p.dampingRatio));
            sb.append(String.format(Locale.US, "public static double TURRET_OMEGA_O_RAD_S = %.2f;\n", p.omegaO));
            sb.append(String.format(Locale.US, "public static double TURRET_COLLOCATED_BLEND = %.3f;\n", p.collocatedBlend));
            sb.append(String.format(Locale.US, "public static boolean TURRET_ENABLE_SDTOC = %s;\n", p.enableSdToc));
            sb.append(String.format(Locale.US, "public static double TURRET_BACKLASH_DEG = %.3f;\n", p.measuredBacklashDeg));
            sb.append(String.format(Locale.US, "public static double TURRET_SDTOC_BETA = %.3f;\n", p.sdTocBrakingBeta));
            sb.append(String.format(Locale.US, "public static double TURRET_SDTOC_VSOFT_RAD_S = %.2f;\n", p.sdTocSoftLandingVelRadS));
            if (verify != null) {
                sb.append(String.format(Locale.US,
                        "// Verify: %s | maxOS=%.2f deg | maxHoldRms=%.3f deg | maxPos=%.1f deg\n",
                        verify.allPassed ? "PASS" : "WARN",
                        verify.maxOvershootDeg, verify.maxHoldRmsDeg, verify.maxAbsPosDeg));
            }
            return sb.toString();
        }

        // --- Numerical Primitives ---

        /** Zero-phase local linear-regression velocity estimator (rad/s) over +/-2 neighboring samples. */
        static double[] computeSmoothedVelocitiesRadS(List<TimeSample> trace) {
            int n = trace.size();
            double[] vel = new double[n];
            for (int i = 0; i < n; i++) {
                int lo = Math.max(0, i - 2);
                int hi = Math.min(n - 1, i + 2);
                if (hi - lo < 1) continue;
                double tMean = 0.0, yMean = 0.0;
                int cnt = hi - lo + 1;
                for (int k = lo; k <= hi; k++) {
                    tMean += trace.get(k).tSec;
                    yMean += trace.get(k).quadPosDeg * DEG_TO_RAD;
                }
                tMean /= cnt;
                yMean /= cnt;
                double num = 0.0, den = 0.0;
                for (int k = lo; k <= hi; k++) {
                    double dt = trace.get(k).tSec - tMean;
                    double dy = trace.get(k).quadPosDeg * DEG_TO_RAD - yMean;
                    num += dt * dy;
                    den += dt * dt;
                }
                vel[i] = (den > 1e-12) ? (num / den) : 0.0;
            }
            return vel;
        }

        private static double estimateStepOnsetLatency(List<TimeSample> tr, boolean useMotorEnc) {
            if (tr.size() < 12) return Double.NaN;
            int stepIdx = -1;
            for (int i = 1; i < tr.size(); i++) {
                if (Math.abs(tr.get(i - 1).powerCmd) < 0.02 && Math.abs(tr.get(i).powerCmd) >= 0.45) {
                    stepIdx = i;
                    break;
                }
            }
            if (stepIdx < 0 || stepIdx + 6 >= tr.size()) return Double.NaN;

            double tStep = tr.get(stepIdx).tSec;
            double pos0 = useMotorEnc ? tr.get(stepIdx).motorPosDeg : tr.get(stepIdx).quadPosDeg;
            double dir = tr.get(stepIdx).powerCmd >= 0 ? 1.0 : -1.0;

            // Motor encoder resolution is 0.2435 deg/tick (use 0.50 deg threshold); quad is 0.022 deg (0.25 deg)
            double threshDeg = useMotorEnc ? 0.50 : 0.25;
            for (int i = stepIdx + 1; i < tr.size(); i++) {
                double curPos = useMotorEnc ? tr.get(i).motorPosDeg : tr.get(i).quadPosDeg;
                double prevPos = useMotorEnc ? tr.get(i - 1).motorPosDeg : tr.get(i - 1).quadPosDeg;
                double disp = dir * (curPos - pos0);
                if (disp >= threshDeg) {
                    double tHit = tr.get(i).tSec;
                    double prevDisp = dir * (prevPos - pos0);
                    double frac = (disp > prevDisp) ? (threshDeg - prevDisp) / (disp - prevDisp) : 0.0;
                    double tCross = tr.get(i - 1).tSec + frac * (tHit - tr.get(i - 1).tSec);

                    // Estimate initial acceleration from next ~30 ms to subtract kinematic travel time sqrt(2*d/a)
                    double aEstDegS2 = 5000.0;
                    int refIdx = Math.min(tr.size() - 1, i + 4);
                    double dtRef = tr.get(refIdx).tSec - tCross;
                    if (dtRef > 0.008) {
                        double refPos = useMotorEnc ? tr.get(refIdx).motorPosDeg : tr.get(refIdx).quadPosDeg;
                        double dispRef = dir * (refPos - pos0);
                        aEstDegS2 = clamp((2.0 * dispRef) / (dtRef * dtRef), 500.0, 25000.0);
                    }
                    double kinematicRise = Math.sqrt(2.0 * threshDeg / aEstDegS2);
                    double delay = (tCross - tStep) - kinematicRise;
                    return clamp(delay, 0.0, 0.020);
                }
            }
            return Double.NaN;
        }

        private static double computeHarmonicAmplitudeDeg(
                List<TimeSample> samples, double meanDeg, double freqHz
        ) {
            if (freqHz <= 0.1 || samples.size() < 8) return 0.0;
            double cosSum = 0.0, sinSum = 0.0;
            double twoPiF = 2.0 * Math.PI * freqHz;
            for (TimeSample s : samples) {
                double y = s.quadPosDeg - meanDeg;
                double phi = twoPiF * s.tSec;
                cosSum += y * Math.cos(phi);
                sinSum += y * Math.sin(phi);
            }
            return (2.0 / samples.size()) * Math.hypot(cosSum, sinSum);
        }

        static double[] solveHuberIrls(double[][] x, double[] y, int iterations) {
            double[] w = new double[y.length];
            Arrays.fill(w, 1.0);
            return solveHuberIrlsWithWeights(x, y, w, iterations);
        }

        private static double[] solveHuberIrlsWithWeights(double[][] x, double[] y, double[] w, int iterations) {
            int m = y.length;
            double[] beta = solveOls(x, y, w);
            double[] resid = new double[m];
            for (int iter = 0; iter < iterations; iter++) {
                List<Double> absRes = new ArrayList<>(m);
                for (int i = 0; i < m; i++) {
                    resid[i] = y[i] - dot(x[i], beta);
                    absRes.add(Math.abs(resid[i]));
                }
                double mad = median(absRes) / 0.6745;
                double delta = Math.max(1e-6, 1.345 * mad);
                for (int i = 0; i < m; i++) {
                    double ar = Math.abs(resid[i]);
                    w[i] = (ar <= delta) ? 1.0 : (delta / ar);
                }
                beta = solveOls(x, y, w);
            }
            return beta;
        }

        static double[] solveOls(double[][] x, double[] y, double[] w) {
            int m = x.length;
            int p = x[0].length;
            double[][] a = new double[p][p];
            double[] b = new double[p];
            for (int i = 0; i < m; i++) {
                double wi = (w != null) ? w[i] : 1.0;
                for (int r = 0; r < p; r++) {
                    double wxr = wi * x[i][r];
                    b[r] += wxr * y[i];
                    for (int c = 0; c < p; c++) {
                        a[r][c] += wxr * x[i][c];
                    }
                }
            }
            // Tiny ridge for numerical safety if one direction has sparse excitation
            for (int r = 0; r < p; r++) a[r][r] += 1e-10;
            return gaussianElimination(a, b);
        }

        private static double[][] computeNormalInverse(double[][] x, double[] w) {
            int m = x.length;
            int p = x[0].length;
            double[][] a = new double[p][p];
            for (int i = 0; i < m; i++) {
                double wi = (w != null) ? w[i] : 1.0;
                for (int r = 0; r < p; r++) {
                    for (int c = 0; c < p; c++) {
                        a[r][c] += wi * x[i][r] * x[i][c];
                    }
                }
            }
            for (int r = 0; r < p; r++) a[r][r] += 1e-10;
            return invertMatrix(a);
        }

        private static double[] gaussianElimination(double[][] a, double[] b) {
            int n = b.length;
            double[][] aug = new double[n][n + 1];
            for (int i = 0; i < n; i++) {
                System.arraycopy(a[i], 0, aug[i], 0, n);
                aug[i][n] = b[i];
            }
            for (int col = 0; col < n; col++) {
                int piv = col;
                for (int row = col + 1; row < n; row++) {
                    if (Math.abs(aug[row][col]) > Math.abs(aug[piv][col])) piv = row;
                }
                double[] tmp = aug[col];
                aug[col] = aug[piv];
                aug[piv] = tmp;
                double diag = aug[col][col];
                if (Math.abs(diag) < 1e-15) continue;
                for (int j = col; j <= n; j++) aug[col][j] /= diag;
                for (int row = 0; row < n; row++) {
                    if (row == col) continue;
                    double f = aug[row][col];
                    for (int j = col; j <= n; j++) aug[row][j] -= f * aug[col][j];
                }
            }
            double[] sol = new double[n];
            for (int i = 0; i < n; i++) sol[i] = aug[i][n];
            return sol;
        }

        private static double[][] invertMatrix(double[][] a) {
            int n = a.length;
            double[][] aug = new double[n][2 * n];
            for (int i = 0; i < n; i++) {
                System.arraycopy(a[i], 0, aug[i], 0, n);
                aug[i][n + i] = 1.0;
            }
            for (int col = 0; col < n; col++) {
                int piv = col;
                for (int row = col + 1; row < n; row++) {
                    if (Math.abs(aug[row][col]) > Math.abs(aug[piv][col])) piv = row;
                }
                double[] tmp = aug[col];
                aug[col] = aug[piv];
                aug[piv] = tmp;
                double diag = aug[col][col];
                if (Math.abs(diag) < 1e-15) return null;
                for (int j = 0; j < 2 * n; j++) aug[col][j] /= diag;
                for (int row = 0; row < n; row++) {
                    if (row == col) continue;
                    double f = aug[row][col];
                    for (int j = 0; j < 2 * n; j++) aug[row][j] -= f * aug[col][j];
                }
            }
            double[][] inv = new double[n][n];
            for (int i = 0; i < n; i++) System.arraycopy(aug[i], n, inv[i], 0, n);
            return inv;
        }

        private static double dot(double[] a, double[] b) {
            double s = 0.0;
            for (int i = 0; i < a.length; i++) s += a[i] * b[i];
            return s;
        }

        static double median(List<Double> vals) {
            if (vals.isEmpty()) return 0.0;
            double[] arr = new double[vals.size()];
            for (int i = 0; i < vals.size(); i++) arr[i] = vals.get(i);
            Arrays.sort(arr);
            int mid = arr.length / 2;
            return (arr.length % 2 == 1) ? arr[mid] : 0.5 * (arr[mid - 1] + arr[mid]);
        }

        static double mean(List<Double> vals) {
            if (vals.isEmpty()) return 0.0;
            double s = 0.0;
            for (double v : vals) s += v;
            return s / vals.size();
        }

        static double percentile(List<Double> vals, double p) {
            if (vals.isEmpty()) return 0.0;
            double[] arr = new double[vals.size()];
            for (int i = 0; i < vals.size(); i++) arr[i] = vals.get(i);
            Arrays.sort(arr);
            int idx = (int) Math.min(arr.length - 1, Math.max(0, Math.round(p * (arr.length - 1))));
            return arr[idx];
        }

        private static double clamp(double v, double lo, double hi) {
            return Math.max(lo, Math.min(hi, v));
        }
    }
}
