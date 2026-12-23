package org.technodot.ftc.twentysix.tests;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.technodot.ftc.twentysix.Configuration;
import org.technodot.ftc.twentysix.common.Alliance;
import org.technodot.ftc.twentysix.robocore.DeviceEncoder;
import org.technodot.ftc.twentysix.robocore.DeviceExtake;
import org.technodot.ftc.twentysix.robocore.DeviceOctoQuad;
import org.technodot.ftc.twentysix.roboctrl.ExtakeController;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

/**
 * Self-contained autonomous system-identification & live closed-loop verification OpMode for
 * {@link ExtakeController} on a goBILDA 5203 Series 6000 RPM (28 CPR) shooter connected to a
 * REV Control Hub.
 *
 * <p>Decoupled identification stages:
 * <ol>
 *   <li>Stage 0: Polarity, encoder health, thermal warm-up, rest {@code V_oc}, and loop cadence.</li>
 *   <li>Stage 1: Pure {@code FLOAT} coast-down ({@code u = 0, I == 0}) isolating electrical-free
 *       mechanical drag ratios {@code (c0, c1, c2)} via Huber-IRLS integral-form regression.</li>
 *   <li>Stage 2A: Pure CCM full-on steps ({@code u = 1.0}) separating {@code (kA, kE, V_brush)},
 *       effective transport delay {@code tau_eff}, {@code R_batt}, and {@code R_eff}.</li>
 *   <li>Stage 2B: Current-capped active reverse braking ({@code u < 0}) identifying
 *       {@code reverseBrakeDiodeDropVolts} and checking for belt slip.</li>
 *   <li>Stage 3A: Steady-state PWM staircase identifying VNH5050 CCM/DCM {@code (gamma, V_D)}
 *       (slow-decay vs. fast-decay vs. linear CCM), empirical sensor noise decomposition
 *       {@code (sigma_t_bulk, sigma_Hall)}, and Goertzel harmonic/resonance spectrum.</li>
 *   <li>Stage 3B (optional): Turret-slew gyroscopic drag coupling check.</li>
 *   <li>Stage 4: Closed-form EKF/LQR synthesis, empirical hold-chatter guard, and live step
 *       verification benchmarked against the exact Pontryagin lower bound {@code T*}.</li>
 *   <li>Stage 5 (optional): Interactive live ball-shot tuning via {@code servoTransfer}
 *       measuring {@code deltaOmega_drop}, recovery time, and {@code shotFeedBoostVolts}.</li>
 * </ol>
 */
@TeleOp(name = "CalibrateExtakeController", group = "TechnoCode")
public class CalibrateExtakeController extends LinearOpMode {

    private static final String TAG = "CalibrateExtakeCtrl";
    private static final double TICKS_PER_REV = DeviceExtake.FLYWHEEL_TICKS_PER_REV;
    private static final double TWO_PI = 2.0 * Math.PI;
    private static final double RAD_PER_TICK = TWO_PI / TICKS_PER_REV;
    private static final double MIN_SAFE_VOLTAGE = 8.0;
    private static final long VOLTAGE_CACHE_NS = 25_000_000L; // 40 Hz

    private enum Stage5Mode {
        SKIPPED,
        FULL_THEN_AUTO_SHOTS,
        SHOTS_ONLY
    }

    // Pre-start configurable options
    private Stage5Mode stage5Mode = Stage5Mode.SKIPPED;
    private boolean runTurretCouplingStage = false;
    private int verifyTargetTicksPerSec = 1300;
    private double maxBrakeCurrentAmps = 0.0; // 0 A = belt-safe FLOAT coast (zero belt skip!)
    private double intakeFeedPower = 0.85;
    private boolean quickWarmup = false;

    // Hardware references
    private List<LynxModule> lynxModules;
    private VoltageSensor voltageSensor;
    private DcMotorEx motorExtake;
    private DcMotorEx motorIntakeLeft;
    private DcMotorEx motorIntakeRight;
    private Servo servoIntake;
    private Servo servoTransfer;
    private DcMotorEx motorTurret;
    private DeviceOctoQuad deviceOctoQuad;
    private DeviceEncoder deviceEncoder;

    private double restVocVolts = 12.0;
    private double cachedBusVoltage = 12.0;
    private long lastVoltageReadNs = 0L;

    @Override
    public void runOpMode() {
        try {
            initializeHardware();
            waitForStartWithMenu();
            if (!opModeIsActive()) return;

            // Fast path: SHOTS_ONLY skips Stages 0-4 and tunes Stage 5 directly using Configuration.java!
            if (stage5Mode == Stage5Mode.SHOTS_ONLY) {
                ExtakeController.Params cfgParams = Configuration.buildExtakeParams();
                ShotTuneResult shotTune = runStage5AutonomousShotTuning(cfgParams, false);
                stopAllMotors();
                if (!opModeIsActive()) return;

                String shotSnippet = CalibrationMath.formatShotOnlySnippet(cfgParams, shotTune);
                RobotLog.ii(TAG, "\n" + shotSnippet);
                displayShotOnlyResultsUntilExit(cfgParams, shotTune);
                return;
            }

            // Stage 0: Polarity, warm-up, rest V_oc, and bulk-loop cadence
            Stage0Result stage0 = runStage0SanityAndWarmup();
            if (!opModeIsActive()) return;

            // Stage 1: Electrical-free FLOAT coast-down -> (c0, c1, c2)
            CoastFitResult coast = runStage1FloatCoastDown();
            if (!opModeIsActive()) return;

            // Stage 2A: Pure CCM full-on steps (u = 1.0) -> (kA, kE, vBrush, tauEff, rBatt, rEff)
            CcmFitResult ccm = runStage2ACcmSteps(coast);
            if (!opModeIsActive()) return;

            // Stage 2B (opt-in only): Current-capped reverse active braking (skipped at 0 A to protect belts!)
            BrakeFitResult brake = (maxBrakeCurrentAmps > 0.0)
                    ? runStage2BActiveBraking(coast, ccm)
                    : BrakeFitResult.untested();
            if (!opModeIsActive()) return;

            // Stage 3A: Steady-state PWM staircase -> VNH5050 DCM (gamma, V_D) + noise & spectrum
            DcmNoiseResult dcmNoise = runStage3ADcmAndNoise(coast, ccm);
            if (!opModeIsActive()) return;

            // Stage 3B (optional): Turret-slew gyroscopic bearing drag coupling
            TurretCouplingResult turretCoupling = runTurretCouplingStage
                    ? runStage3BTurretCoupling(coast, ccm, dcmNoise)
                    : TurretCouplingResult.disabled();
            if (!opModeIsActive()) return;

            // Stage 4A: Synthesize closed-form optimal ExtakeController.Params
            CalibrationResult result = CalibrationMath.synthesizeCalibration(
                    stage0, coast, ccm, brake, dcmNoise, turretCoupling, maxBrakeCurrentAmps
            );

            // Stage 4B: Live closed-loop step verification + empirical chatter trim
            VerifySummary verify = runStage4LiveVerification(result);
            if (!opModeIsActive()) return;

            // Stage 5 (optional): Fully autonomous pre-loaded burst ball-shot tuning
            ShotTuneResult shotTune = (stage5Mode == Stage5Mode.FULL_THEN_AUTO_SHOTS)
                    ? runStage5AutonomousShotTuning(result.params, true)
                    : ShotTuneResult.disabled();
            if (shotTune.enabled) {
                result.params.shotFeedBoostVolts = shotTune.shotFeedBoostVolts;
                result.params.shotFeedPulseSec = shotTune.shotFeedPulseSec;
                result.params.shotFeedDelaySec = shotTune.shotFeedDelaySec;
                result.params.qVelImpactRadS2PerS = shotTune.recommendedQVelImpact;
            }

            stopAllMotors();
            String snippet = CalibrationMath.formatConfigurationSnippet(result, verify, shotTune);
            RobotLog.ii(TAG, "\n" + snippet);

            int page = 0;
            boolean prevA = false;
            boolean prevB = false;
            while (opModeIsActive()) {
                if (gamepad1.a && !prevA) page = (page + 1) % 4;
                if (gamepad1.b && !prevB) break;
                prevA = gamepad1.a;
                prevB = gamepad1.b;

                displayResultsPage(page, result, verify, shotTune);
                sleep(40);
            }
        } catch (CalibrationAbortException abort) {
            stopAllMotors();
            RobotLog.ee(TAG, "CALIBRATION ABORTED: " + abort.getMessage());
            while (opModeIsActive()) {
                telemetry.addData("CALIBRATION ABORTED", abort.getMessage());
                telemetry.addLine("Extake safely coasted to stop. Press STOP to exit.");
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
        telemetry.addData("Phase", "INIT - Configuring Control Hub & motorExtake...");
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

        motorExtake = hardwareMap.get(DcMotorEx.class, "motorExtake");
        motorExtake.setDirection(DcMotorEx.Direction.REVERSE);
        motorExtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motorExtake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motorExtake.setPower(0.0);

        motorIntakeLeft = null;
        try {
            motorIntakeLeft = hardwareMap.get(DcMotorEx.class, "motorIntakeLeft");
            motorIntakeLeft.setDirection(DcMotorEx.Direction.REVERSE);
            motorIntakeLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            motorIntakeLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motorIntakeLeft.setPower(0.0);
        } catch (Exception ignored) {
            motorIntakeLeft = null;
        }

        motorIntakeRight = null;
        try {
            motorIntakeRight = hardwareMap.get(DcMotorEx.class, "motorIntakeRight");
            motorIntakeRight.setDirection(DcMotorEx.Direction.REVERSE);
            motorIntakeRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            motorIntakeRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motorIntakeRight.setPower(0.0);
        } catch (Exception ignored) {
            motorIntakeRight = null;
        }

        servoIntake = null;
        try {
            servoIntake = hardwareMap.get(Servo.class, "servoIntake");
            servoIntake.setPosition(Configuration.INTAKE_FLOWER_POSITION_UP);
        } catch (Exception ignored) {
            servoIntake = null;
        }

        servoTransfer = null;
        try {
            servoTransfer = hardwareMap.get(Servo.class, "servoTransfer");
            servoTransfer.setPosition(Configuration.INTAKE_TRANSFER_POSITION_CLOSED);
        } catch (Exception ignored) {
            servoTransfer = null;
        }

        motorTurret = null;
        try {
            motorTurret = hardwareMap.get(DcMotorEx.class, "motorTurret");
            motorTurret.setDirection(DcMotorEx.Direction.REVERSE);
            motorTurret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            motorTurret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motorTurret.setPower(0.0);
        } catch (Exception ignored) {
            motorTurret = null;
        }

        clearHubCaches();
        restVocVolts = readVoltage(true);
    }

    private void waitForStartWithMenu() {
        boolean prevX = false;
        boolean prevY = false;
        boolean prevB = false;
        boolean prevUp = false;
        boolean prevDown = false;
        boolean prevLeft = false;
        boolean prevRight = false;
        boolean prevLb = false;
        boolean prevRb = false;

        while (!isStarted() && !isStopRequested()) {
            if (gamepad1.x && !prevX) {
                if (stage5Mode == Stage5Mode.SKIPPED) stage5Mode = Stage5Mode.SHOTS_ONLY;
                else if (stage5Mode == Stage5Mode.SHOTS_ONLY) stage5Mode = Stage5Mode.FULL_THEN_AUTO_SHOTS;
                else stage5Mode = Stage5Mode.SKIPPED;
            }
            if (gamepad1.y && !prevY) runTurretCouplingStage = !runTurretCouplingStage;
            if (gamepad1.b && !prevB) quickWarmup = !quickWarmup;
            if (gamepad1.dpad_up && !prevUp) {
                verifyTargetTicksPerSec = Math.min(2400, verifyTargetTicksPerSec + 100);
            }
            if (gamepad1.dpad_down && !prevDown) {
                verifyTargetTicksPerSec = Math.max(800, verifyTargetTicksPerSec - 100);
            }
            if (gamepad1.dpad_right && !prevRight) {
                intakeFeedPower = Math.min(1.00, Math.round((intakeFeedPower + 0.05) * 100.0) / 100.0);
            }
            if (gamepad1.dpad_left && !prevLeft) {
                intakeFeedPower = Math.max(0.45, Math.round((intakeFeedPower - 0.05) * 100.0) / 100.0);
            }
            if (gamepad1.right_bumper && !prevRb) {
                if (maxBrakeCurrentAmps <= 0.0) {
                    maxBrakeCurrentAmps = 6.0;
                } else {
                    maxBrakeCurrentAmps = Math.min(14.0, Math.round((maxBrakeCurrentAmps + 1.0) * 10.0) / 10.0);
                }
            }
            if (gamepad1.left_bumper && !prevLb) {
                if (maxBrakeCurrentAmps <= 6.0) {
                    maxBrakeCurrentAmps = 0.0;
                } else {
                    maxBrakeCurrentAmps = Math.round((maxBrakeCurrentAmps - 1.0) * 10.0) / 10.0;
                }
            }

            prevX = gamepad1.x;
            prevY = gamepad1.y;
            prevB = gamepad1.b;
            prevUp = gamepad1.dpad_up;
            prevDown = gamepad1.dpad_down;
            prevLeft = gamepad1.dpad_left;
            prevRight = gamepad1.dpad_right;
            prevLb = gamepad1.left_bumper;
            prevRb = gamepad1.right_bumper;

            clearHubCaches();
            restVocVolts = readVoltage(true);

            boolean shotsOnly = (stage5Mode == Stage5Mode.SHOTS_ONLY);
            boolean feedHwOk = (servoTransfer != null) && (motorIntakeLeft != null || motorIntakeRight != null);

            telemetry.addData("Status", shotsOnly
                    ? "SHOTS ONLY: Pre-load 1-3 balls behind closed gate!"
                    : "FULL CAL: Empty chute! Clear flywheel!");
            telemetry.addData("Battery V_oc", "%.2f V | Raw Ticks=%d",
                    restVocVolts, motorExtake.getCurrentPosition());
            telemetry.addLine("----------------------------------------");
            String stage5Label;
            if (stage5Mode == Stage5Mode.SKIPPED) {
                stage5Label = "SKIPPED (Stages 0-4 only)";
            } else if (stage5Mode == Stage5Mode.SHOTS_ONLY) {
                stage5Label = feedHwOk ? "SHOTS ONLY (auto-burst using Config!)" : "SHOTS ONLY (MISSING FEED HW!)";
            } else {
                stage5Label = feedHwOk ? "FULL + AUTO SHOTS (pauses to load)" : "FULL + SHOTS (MISSING FEED HW!)";
            }
            telemetry.addData("Stage 5 Mode [X]", stage5Label);
            telemetry.addData("Target Speed [U/D]", "%d ticks/s (%.0f RPM)",
                    verifyTargetTicksPerSec, (verifyTargetTicksPerSec / TICKS_PER_REV) * 60.0);
            if (stage5Mode != Stage5Mode.SKIPPED) {
                telemetry.addData("Intake Feed [L/R]", "%.0f%% power (gate=%s intake=%s)",
                        intakeFeedPower * 100.0,
                        servoTransfer != null ? "OK" : "NONE",
                        (motorIntakeLeft != null && motorIntakeRight != null) ? "L+R"
                                : ((motorIntakeLeft != null || motorIntakeRight != null) ? "1-MOTOR" : "NONE"));
            }
            if (!shotsOnly) {
                telemetry.addData("Brake Mode [LB/RB]", maxBrakeCurrentAmps <= 0.0
                        ? "FLOAT COAST ONLY (0 A - belt-safe)"
                        : String.format(Locale.US, "ACTIVE PLUGGING (%.1f A - direct shaft only!)", maxBrakeCurrentAmps));
                telemetry.addData("Warmup [B]", quickWarmup ? "QUICK (5 s)" : "NORMAL (15 s)");
                telemetry.addData("Stage 3B Turret [Y]", runTurretCouplingStage ? "ENABLED" : "SKIPPED");
            }
            telemetry.addLine(shotsOnly
                    ? "Pre-load balls & aim shooter safely, then press START."
                    : "Press START to begin autonomous calibration.");
            telemetry.update();
            sleep(30);
        }
    }

    // =========================================================================
    // Stage 0: Polarity, Encoder Health, Warm-Up & Loop Cadence
    // =========================================================================
    private Stage0Result runStage0SanityAndWarmup() {
        telemetry.addData("Phase", "Stage 0: Polarity & encoder check...");
        telemetry.update();

        restVocVolts = readVoltage(true);
        if (restVocVolts < 9.5) {
            throw new CalibrationAbortException(String.format(Locale.US,
                    "Rest battery voltage %.2f V is too low (< 9.5 V). Charge battery first!", restVocVolts));
        }

        clearHubCaches();
        int startTicks = motorExtake.getCurrentPosition();

        // Brief +0.25 pulse to verify connected encoder and positive polarity
        ElapsedTime timer = new ElapsedTime();
        motorExtake.setPower(0.25);
        while (opModeIsActive() && timer.seconds() < 0.35) {
            clearHubCaches();
            checkVoltageOrAbort(readVoltage(false));
            sleep(5);
        }
        motorExtake.setPower(0.0);
        clearHubCaches();
        int deltaTicks = motorExtake.getCurrentPosition() - startTicks;

        if (Math.abs(deltaTicks) < 4) {
            throw new CalibrationAbortException(String.format(Locale.US,
                    "Extake encoder barely moved on +0.25 power (dTicks=%d). Check encoder cable/port.", deltaTicks));
        }
        if (deltaTicks < 0) {
            throw new CalibrationAbortException(String.format(Locale.US,
                    "POLARITY MISMATCH: motorExtake(+0.25) gave negative ticks (dTicks=%d)! "
                            + "Flip motorExtake direction or encoder wiring.", deltaTicks));
        }

        // Thermal warm-up at 0.55 duty so winding R_a & bearing grease reflect match temperature
        double warmupSec = quickWarmup ? 5.0 : 15.0;
        timer.reset();
        motorExtake.setPower(0.55);
        int loopCount = 0;
        double loopStartSec = 0.0;
        double lastTelemSec = -1.0;

        while (opModeIsActive() && timer.seconds() < warmupSec) {
            double now = timer.seconds();
            clearHubCaches();
            int ticks = motorExtake.getCurrentPosition();
            double vBus = readVoltage(false);
            checkVoltageOrAbort(vBus);

            if (now > 1.0) {
                if (loopCount == 0) loopStartSec = now;
                loopCount++;
            }

            if (now - lastTelemSec > 0.15) {
                lastTelemSec = now;
                telemetry.addData("Phase", "Stage 0: Thermal warm-up (%.1f / %.0f s)", now, warmupSec);
                telemetry.addData("State", "vel=%.0f ticks/s | V=%.2f V | ticks=%d",
                        motorExtake.getVelocity(), vBus, ticks);
                telemetry.update();
            }
        }
        motorExtake.setPower(0.0);

        double meanDt = (loopCount > 20) ? ((warmupSec - loopStartSec) / loopCount) : 0.005;
        waitUntilFlywheelStopped("Stage 0: Coasting to rest");
        restVocVolts = readVoltage(true);

        return new Stage0Result(true, restVocVolts, meanDt, deltaTicks);
    }

    // =========================================================================
    // Stage 1: Electrical-Free FLOAT Coast-Down (u = 0, I == 0)
    // =========================================================================
    private CoastFitResult runStage1FloatCoastDown() {
        List<List<TimeSample>> coastTraces = new ArrayList<>();

        for (int pass = 1; pass <= 2 && opModeIsActive(); pass++) {
            String label = String.format(Locale.US, "Stage 1: FLOAT coast-down (%d/2)", pass);

            // Spin up cleanly to ~95% speed (adapts to heavy flywheels; exits early once settled)
            ElapsedTime spinTimer = new ElapsedTime();
            motorExtake.setPower(0.95);
            double lastTelem = -1.0;
            double lastCheckSec = 0.0;
            double lastCheckVel = 0.0;
            while (opModeIsActive() && spinTimer.seconds() < 3.6) {
                clearHubCaches();
                double vBus = readVoltage(false);
                checkVoltageOrAbort(vBus);
                double vel = motorExtake.getVelocity();
                double now = spinTimer.seconds();
                if (now - lastTelem > 0.15) {
                    lastTelem = now;
                    telemetry.addData("Phase", label + " - spinning up");
                    telemetry.addData("Vel", "%.0f ticks/s | V=%.2f", vel, vBus);
                    telemetry.update();
                }
                if (now > 1.8 && (now - lastCheckSec) >= 0.35) {
                    if (vel > 400.0 && Math.abs(vel - lastCheckVel) < 20.0) break;
                    lastCheckVel = vel;
                    lastCheckSec = now;
                }
            }

            // Cut to u = 0.0 (FLOAT: I == 0!) and log at full bulk loop speed until stopped
            motorExtake.setPower(0.0);
            List<TimeSample> trace = new ArrayList<>(1200);
            ElapsedTime coastTimer = new ElapsedTime();
            int stillTicks = 0;
            clearHubCaches();
            int prevTicks = motorExtake.getCurrentPosition();
            lastTelem = -1.0;

            while (opModeIsActive() && coastTimer.seconds() < 8.0) {
                clearHubCaches();
                int ticks = motorExtake.getCurrentPosition();
                double now = coastTimer.seconds();
                double hwVel = motorExtake.getVelocity();
                double vBus = readVoltage(false);
                trace.add(new TimeSample(now, vBus, 0.0, ticks, hwVel, Double.NaN, 0.0));

                if (ticks == prevTicks && now > 0.3) {
                    stillTicks++;
                    if (stillTicks >= 25) break;
                } else {
                    stillTicks = 0;
                    prevTicks = ticks;
                }

                if (now - lastTelem > 0.15) {
                    lastTelem = now;
                    telemetry.addData("Phase", label + " - logging coast");
                    telemetry.addData("State", "t=%.2f s | vel=%.0f ticks/s | n=%d", now, hwVel, trace.size());
                    telemetry.update();
                }
            }
            coastTraces.add(trace);
            sleep(150);
        }

        CoastFitResult result = CalibrationMath.fitCoastDown(coastTraces, TICKS_PER_REV);
        if (result.windowCount < 8) {
            throw new CalibrationAbortException("Insufficient coast-down windows collected in Stage 1.");
        }
        return result;
    }

    // =========================================================================
    // Stage 2A: Pure CCM Full-On Steps (u = 1.0) + Current/Sag Pass
    // =========================================================================
    private CcmFitResult runStage2ACcmSteps(CoastFitResult coast) {
        List<List<TimeSample>> stepTraces = new ArrayList<>();
        List<TimeSample> currentSamples = new ArrayList<>();

        // Two clean full-rate bulk-only u=1.0 steps for exact kA, kE, vBrush, tauEff
        for (int pass = 1; pass <= 2 && opModeIsActive(); pass++) {
            waitUntilFlywheelStopped(String.format(Locale.US, "Stage 2A (%d/2): Settling at rest", pass));
            double preVoc = readVoltage(true);
            restVocVolts = 0.5 * (restVocVolts + preVoc);

            List<TimeSample> trace = new ArrayList<>(600);
            ElapsedTime timer = new ElapsedTime();
            double lastTelem = -1.0;

            // 50 ms baseline at rest for clean deadtime detection
            while (opModeIsActive() && timer.seconds() < 0.05) {
                motorExtake.setPower(0.0);
                clearHubCaches();
                int ticks = motorExtake.getCurrentPosition();
                double now = timer.seconds();
                trace.add(new TimeSample(now, readVoltage(false), 0.0, ticks, motorExtake.getVelocity(), Double.NaN, 0.0));
            }

            // Full u = 1.0 step (100% ON = pure CCM, zero PWM switching! 3.2 s covers heavy flywheels)
            double stepDuration = 3.2;
            while (opModeIsActive() && timer.seconds() < 0.05 + stepDuration) {
                motorExtake.setPower(1.0);
                clearHubCaches();
                int ticks = motorExtake.getCurrentPosition();
                double now = timer.seconds();
                double vBus = readVoltage(false);
                checkVoltageOrAbort(vBus);
                double hwVel = motorExtake.getVelocity();
                trace.add(new TimeSample(now, vBus, 1.0, ticks, hwVel, Double.NaN, 0.0));

                if (now - lastTelem > 0.15) {
                    lastTelem = now;
                    telemetry.addData("Phase", "Stage 2A: Pure CCM u=1.0 step (%d/2)", pass);
                    telemetry.addData("State", "t=%.2f s | vel=%.0f ticks/s | V=%.2f V", now, hwVel, vBus);
                    telemetry.update();
                }
            }
            motorExtake.setPower(0.0);
            stepTraces.add(trace);
        }

        // Dedicated current + live voltage sag pass (separate from fast bulk timing pass)
        if (opModeIsActive()) {
            waitUntilFlywheelStopped("Stage 2A: Settling before current/sag pass");
            double vocBefore = readVoltage(true);
            restVocVolts = vocBefore;
            ElapsedTime timer = new ElapsedTime();
            motorExtake.setPower(1.0);
            while (opModeIsActive() && timer.seconds() < 2.4) {
                clearHubCaches();
                int ticks = motorExtake.getCurrentPosition();
                double now = timer.seconds();
                double vBus = readVoltage(true); // live ADC to capture instantaneous sag
                double amps = motorExtake.getCurrent(CurrentUnit.AMPS);
                double hwVel = motorExtake.getVelocity();
                checkVoltageOrAbort(vBus);
                currentSamples.add(new TimeSample(now, vBus, 1.0, ticks, hwVel, amps, 0.0));
            }
            motorExtake.setPower(0.0);
        }

        CcmFitResult result = CalibrationMath.fitCcmSteps(coast, stepTraces, currentSamples, restVocVolts, TICKS_PER_REV);
        if (result.windowCount < 8) {
            throw new CalibrationAbortException("Insufficient CCM step windows collected in Stage 2A.");
        }
        return result;
    }

    // =========================================================================
    // Stage 2B: Current-Capped Active Reverse Braking Characterization (u < 0)
    // =========================================================================
    private BrakeFitResult runStage2BActiveBraking(CoastFitResult coast, CcmFitResult ccm) {
        List<List<TimeSample>> brakeTraces = new ArrayList<>();
        double[] desiredNegPowers = {-0.08, -0.22, -0.40};
        double targetSpinRadS = 1800.0 * RAD_PER_TICK;

        for (double reqPower : desiredNegPowers) {
            if (!opModeIsActive()) break;

            // Spin up to ~1800 ticks/s
            ElapsedTime spinTimer = new ElapsedTime();
            motorExtake.setPower(0.85);
            while (opModeIsActive() && spinTimer.seconds() < 2.2) {
                clearHubCaches();
                double velRadS = motorExtake.getVelocity() * RAD_PER_TICK;
                checkVoltageOrAbort(readVoltage(false));
                if (velRadS >= targetSpinRadS) break;
            }

            // Compute safe current-capped reverse power at current speed
            double vBusNow = readVoltage(true);
            double wStart = Math.max(50.0, motorExtake.getVelocity() * RAD_PER_TICK);
            double eStart = ccm.kE * wStart + ccm.vBrush;
            double vMinSafe = Math.max(-vBusNow, eStart - maxBrakeCurrentAmps * ccm.rEffOhms);
            double safeNegPower = Math.max(reqPower, Range.clip((vMinSafe - 0.7) / (vBusNow + 0.7), -0.85, -0.02));

            // Apply reverse braking pulse down to ~600 ticks/s (never crossing 0!)
            List<TimeSample> trace = new ArrayList<>(300);
            ElapsedTime timer = new ElapsedTime();
            double lastTelem = -1.0;

            while (opModeIsActive() && timer.seconds() < 0.75) {
                clearHubCaches();
                int ticks = motorExtake.getCurrentPosition();
                double now = timer.seconds();
                double hwVel = motorExtake.getVelocity();
                double vBus = readVoltage(false);
                checkVoltageOrAbort(vBus);

                if (hwVel < 650.0) {
                    motorExtake.setPower(0.0);
                    trace.add(new TimeSample(now, vBus, 0.0, ticks, hwVel, Double.NaN, 0.0));
                    break;
                }

                // Dynamically enforce current limit as speed drops
                double wCur = hwVel * RAD_PER_TICK;
                double eCur = ccm.kE * wCur + ccm.vBrush;
                double vMinDyn = Math.max(-vBus, eCur - maxBrakeCurrentAmps * ccm.rEffOhms);
                double uBrake = Math.max(safeNegPower, Range.clip((vMinDyn - 0.7) / (vBus + 0.7), -0.85, -0.02));
                motorExtake.setPower(uBrake);
                trace.add(new TimeSample(now, vBus, uBrake, ticks, hwVel, Double.NaN, 0.0));

                if (now - lastTelem > 0.12) {
                    lastTelem = now;
                    telemetry.addData("Phase", "Stage 2B: Active braking pulse u=%.2f", uBrake);
                    telemetry.addData("State", "vel=%.0f ticks/s | V=%.2f V", hwVel, vBus);
                    telemetry.update();
                }
            }
            motorExtake.setPower(0.0);
            brakeTraces.add(trace);
            sleep(120);
        }

        return CalibrationMath.fitActiveBraking(coast, ccm, brakeTraces, TICKS_PER_REV);
    }

    // =========================================================================
    // Stage 3A: Steady-State DCM Staircase + Noise & Spectrum Decomposition
    // =========================================================================
    private DcmNoiseResult runStage3ADcmAndNoise(CoastFitResult coast, CcmFitResult ccm) {
        double[] duties = {0.15, 0.22, 0.30, 0.40, 0.50, 0.62, 0.74, 0.86, 1.00};
        List<List<TimeSample>> plateauTraces = new ArrayList<>();

        for (double duty : duties) {
            if (!opModeIsActive()) break;
            List<TimeSample> trace = new ArrayList<>(600);
            ElapsedTime timer = new ElapsedTime();
            motorExtake.setPower(duty);
            double lastTelem = -1.0;

            // 1.40 s settle + 0.80 s full-rate steady capture (quadratic +kA*accel handles residual settling)
            while (opModeIsActive() && timer.seconds() < 2.20) {
                clearHubCaches();
                int ticks = motorExtake.getCurrentPosition();
                double now = timer.seconds();
                double vBus = readVoltage(false);
                checkVoltageOrAbort(vBus);
                double hwVel = motorExtake.getVelocity();
                trace.add(new TimeSample(now, vBus, duty, ticks, hwVel, Double.NaN, 0.0));

                if (now - lastTelem > 0.15) {
                    lastTelem = now;
                    telemetry.addData("Phase", "Stage 3A: DCM staircase u=%.2f", duty);
                    telemetry.addData("State", "t=%.2f s | vel=%.0f ticks/s | V=%.2f V", now, hwVel, vBus);
                    telemetry.update();
                }
            }
            // Capture 3 end-of-plateau current samples for diagnostic cross-check
            double meanCurrent = 0.0;
            for (int k = 0; k < 3; k++) {
                meanCurrent += motorExtake.getCurrent(CurrentUnit.AMPS);
            }
            meanCurrent /= 3.0;
            if (!trace.isEmpty()) {
                TimeSample last = trace.get(trace.size() - 1);
                trace.set(trace.size() - 1, new TimeSample(
                        last.tSec, last.busVoltage, last.powerCmd,
                        last.encoderTicks, last.hwVelTicksPerSec, meanCurrent, 0.0));
            }
            plateauTraces.add(trace);
        }
        motorExtake.setPower(0.0);

        return CalibrationMath.fitDcmAndNoise(coast, ccm, plateauTraces, TICKS_PER_REV);
    }

    // =========================================================================
    // Stage 3B (Optional): Turret-Slew Gyroscopic Bearing Drag Coupling
    // =========================================================================
    private TurretCouplingResult runStage3BTurretCoupling(
            CoastFitResult coast, CcmFitResult ccm, DcmNoiseResult dcmNoise
    ) {
        if (motorTurret == null) {
            return TurretCouplingResult.disabled();
        }
        try {
            deviceOctoQuad = new DeviceOctoQuad();
            deviceOctoQuad.setup(hardwareMap, telemetry, Alliance.BLUE);
            deviceOctoQuad.init();

            deviceEncoder = new DeviceEncoder();
            deviceEncoder.setup(hardwareMap, telemetry, Alliance.BLUE);
            deviceEncoder.init();
            if (!DeviceOctoQuad.isConnected() || !DeviceEncoder.seedBlocking(1500)) {
                return TurretCouplingResult.disabled();
            }
            DeviceEncoder.read();
            if (Math.abs(DeviceEncoder.getPosition()) > 95.0) {
                return TurretCouplingResult.disabled();
            }
        } catch (Exception e) {
            return TurretCouplingResult.disabled();
        }

        // Hold flywheel steady at verification speed with a preliminary controller
        ExtakeController.Params prelim = CalibrationMath.synthesizeCalibration(
                new Stage0Result(true, restVocVolts, ccm.meanDtSec, 20),
                coast, ccm, BrakeFitResult.untested(), dcmNoise, TurretCouplingResult.disabled(),
                maxBrakeCurrentAmps
        ).params;
        ExtakeController ctrl = new ExtakeController(prelim);
        ctrl.setTargetVelocityTicksPerSec(verifyTargetTicksPerSec);

        // Settle flywheel for 1.5 s with turret stationary
        ElapsedTime timer = new ElapsedTime();
        double prevSec = 0.0;
        double statVdSum = 0.0;
        int statN = 0;

        while (opModeIsActive() && timer.seconds() < 1.8) {
            clearHubCaches();
            int ticks = motorExtake.getCurrentPosition();
            double now = timer.seconds();
            double dt = Math.max(0.001, now - prevSec);
            prevSec = now;
            double u = ctrl.update(ticks, readVoltage(false), dt);
            motorExtake.setPower(u);
            if (now > 1.1) {
                statVdSum += ctrl.getEstimatedDisturbanceVolts();
                statN++;
            }
        }
        double baselineVd = (statN > 0) ? (statVdSum / statN) : 0.0;

        // Gentle safe turret oscillations inside +/-95 deg while logging flywheel disturbance shift
        double slewVdSum = 0.0;
        double rateSum = 0.0;
        int slewN = 0;
        int dir = +1;
        timer.reset();
        prevSec = 0.0;

        while (opModeIsActive() && timer.seconds() < 3.0) {
            clearHubCaches();
            DeviceEncoder.read();
            int ticks = motorExtake.getCurrentPosition();
            double now = timer.seconds();
            double dt = Math.max(0.001, now - prevSec);
            prevSec = now;

            double turretDeg = DeviceEncoder.getPosition();
            if (dir > 0 && turretDeg >= 85.0) dir = -1;
            else if (dir < 0 && turretDeg <= -85.0) dir = +1;
            if (Math.abs(turretDeg) > 125.0) {
                motorTurret.setPower(0.0);
                break;
            }
            motorTurret.setPower(dir * 0.45);

            double turretRateRadS = Math.toRadians(Math.abs(DeviceEncoder.getVelocity()));
            double u = ctrl.update(ticks, readVoltage(false), dt);
            motorExtake.setPower(u);

            if (turretRateRadS > 1.5 && now > 0.3) {
                slewVdSum += ctrl.getEstimatedDisturbanceVolts();
                rateSum += turretRateRadS;
                slewN++;
            }
        }
        motorTurret.setPower(0.0);
        motorExtake.setPower(0.0);

        if (slewN < 20) return TurretCouplingResult.disabled();
        double meanRate = rateSum / slewN;
        double deltaV = Math.max(0.0, (slewVdSum / slewN) - baselineVd);
        double deltaDragPerRadS = Range.clip((deltaV / Math.max(1e-4, ccm.kA)) / meanRate, 0.0, 20.0);
        return new TurretCouplingResult(true, deltaDragPerRadS, meanRate);
    }

    // =========================================================================
    // Stage 4: Reachable Live Hold Auto-Tuner & Pontryagin Benchmark Suite
    // =========================================================================
    private VerifySummary runStage4LiveVerification(CalibrationResult res) {
        ExtakeController.Params p = res.params;
        waitUntilFlywheelStopped("Stage 4: Settling before live hold tune");
        double vStart = readVoltage(true);

        // Compute physically reachable top speed at current battery voltage (with >= 18% headroom!)
        double maxAchTicksS = ExtakeController.estimateMaxSpeedRadPerSec(vStart, p) / RAD_PER_TICK;
        double highTgt = Math.round(Range.clip(
                Math.min(verifyTargetTicksPerSec, 0.80 * maxAchTicksS),
                650.0, 2200.0) / 50.0) * 50.0;
        double lowTgt = Math.round(Range.clip(
                0.55 * maxAchTicksS,
                450.0, Math.max(450.0, highTgt - 200.0)) / 50.0) * 50.0;

        // Stage 4A: Bidirectional steady-state hold auto-tuner AT highTgt (already settled —
        // zero spin-up contamination!). Finds minimum steady-state RMS without PWM chatter.
        ExtakeController holdCtrl = new ExtakeController(p);
        long[] holdClockNs = {0L};
        executeClosedLoopStep(holdCtrl, 0.0, highTgt, holdClockNs,
                String.format(Locale.US, "Stage 4A: Spin-up to %.0f for hold tune", highTgt));

        double bestQuietRu = Double.NaN;
        double bestQuietRms = Double.POSITIVE_INFINITY;
        double quietestRu = p.lqrRu;
        double lowestPowerStd = Double.POSITIVE_INFINITY;
        double curRu = p.lqrRu;

        for (int iter = 0; iter < 4 && opModeIsActive(); iter++) {
            p.lqrRu = curRu;
            ExtakeController probe = new ExtakeController(p);
            probe.setTargetVelocityTicksPerSec(highTgt);
            // Warm EKF for 0.35 s at steady speed, then score pure 1.0 s hold stability
            StepVerifyMetric m = executeSettledHoldProbe(
                    probe, highTgt, 1.35,
                    String.format(Locale.US, "Stage 4A: Hold tune [%d/4] rU=%.1f", iter + 1, curRu));

            RobotLog.ii(TAG, String.format(Locale.US,
                    "Stage 4A iter %d: rU=%.2f -> holdRMS=%.1f t/s, holdStd=%.1f t/s, uStd=%.3f",
                    iter + 1, curRu, m.holdRmsTicksS, m.holdStdTicksS, m.holdPowerStd));

            if (m.holdPowerStd < lowestPowerStd) {
                lowestPowerStd = m.holdPowerStd;
                quietestRu = curRu;
            }
            boolean quiet = (m.holdPowerStd <= 0.065);
            if (quiet && m.holdRmsTicksS < bestQuietRms) {
                bestQuietRms = m.holdRmsTicksS;
                bestQuietRu = curRu;
            }
            if (!quiet) {
                // Too aggressive / chattering -> relax rU upward
                curRu = Math.min(2000.0, curRu * 1.85);
            } else if (m.holdPowerStd < 0.032 && curRu > 0.8) {
                // Very quiet PWM -> probe stiffer rU to see if hold RMS tightens further
                curRu = Math.max(0.5, curRu * 0.55);
            } else {
                break;
            }
        }
        p.lqrRu = Double.isFinite(bestQuietRu) ? bestQuietRu : quietestRu;
        motorExtake.setPower(0.0);

        // Stage 4B: Full multi-step reachable verification sequence with dynamic Pontryagin durations
        waitUntilFlywheelStopped("Stage 4B: Settling for benchmark suite");
        vStart = readVoltage(true);
        ExtakeController ctrl = new ExtakeController(p);
        long[] benchClockNs = {0L};
        List<StepVerifyMetric> metrics = new ArrayList<>();
        String downTag = (p.maxBrakeCurrentAmps > 0.0) ? "Brake" : "Coast";

        metrics.add(executeClosedLoopStep(ctrl, 0.0, lowTgt, benchClockNs,
                String.format(Locale.US, "Verify 0 -> %.0f", lowTgt)));
        metrics.add(executeClosedLoopStep(ctrl, lowTgt, highTgt, benchClockNs,
                String.format(Locale.US, "Verify %.0f -> %.0f", lowTgt, highTgt)));
        metrics.add(executeClosedLoopStep(ctrl, highTgt, lowTgt, benchClockNs,
                String.format(Locale.US, "Verify %.0f -> %.0f (%s)", highTgt, lowTgt, downTag)));

        // Gentle FLOAT coast-to-stop check (target = 0)
        ctrl.setTargetVelocityTicksPerSec(0.0);
        ElapsedTime stopTimer = new ElapsedTime();
        double maxIdlePower = 0.0;
        while (opModeIsActive() && stopTimer.seconds() < 0.4) {
            clearHubCaches();
            int ticks = motorExtake.getCurrentPosition();
            long nowNs = System.nanoTime();
            double dt = (benchClockNs[0] == 0L) ? 0.004 : Math.max(0.001, (nowNs - benchClockNs[0]) * 1e-9);
            benchClockNs[0] = nowNs;
            double u = ctrl.update(ticks, readVoltage(false), dt);
            maxIdlePower = Math.max(maxIdlePower, Math.abs(u));
            motorExtake.setPower(u);
        }
        motorExtake.setPower(0.0);

        return CalibrationMath.summarizeVerify(metrics, maxIdlePower < 1e-6, vStart, maxAchTicksS);
    }

    private StepVerifyMetric executeSettledHoldProbe(
            ExtakeController ctrl, double targetTicksS, double durationSec, String label
    ) {
        ctrl.setTargetVelocityTicksPerSec(targetTicksS);
        ElapsedTime timer = new ElapsedTime();
        long prevNs = 0L;
        double lastTelem = -1.0;

        List<Double> holdErrors = new ArrayList<>(300);
        List<Double> holdPowers = new ArrayList<>(300);

        while (opModeIsActive() && timer.seconds() < durationSec) {
            clearHubCaches();
            int ticks = motorExtake.getCurrentPosition();
            long nowNs = System.nanoTime();
            double now = timer.seconds();
            double dt = (prevNs == 0L) ? 0.004 : Math.max(0.001, (nowNs - prevNs) * 1e-9);
            prevNs = nowNs;

            double vBus = readVoltage(false);
            checkVoltageOrAbort(vBus);
            double adcAge = Math.max(0.0, (nowNs - lastVoltageReadNs) * 1e-9);
            double u = ctrl.update(ticks, vBus, adcAge, 0.0, 0.0, false, dt);
            motorExtake.setPower(u);

            double estTicksS = ctrl.getEstimatedVelocityTicksPerSec();
            if (now >= 0.35) {
                holdErrors.add(targetTicksS - estTicksS);
                holdPowers.add(u);
            }
            if (now - lastTelem > 0.12) {
                lastTelem = now;
                telemetry.addData("Phase", label);
                telemetry.addData("State", "vel=%.0f / %.0f | u=%.2f | mode=%s",
                        estTicksS, targetTicksS, u, ctrl.getMode());
                telemetry.update();
            }
        }
        double meanErr = CalibrationMath.mean(holdErrors);
        double rmsErr = CalibrationMath.rms(holdErrors);
        double stdErr = CalibrationMath.stdDev(holdErrors, meanErr);
        double pStd = CalibrationMath.stdDev(holdPowers, CalibrationMath.mean(holdPowers));
        return new StepVerifyMetric(label, targetTicksS, targetTicksS,
                0.0, 0.0, 100.0, 0.0, meanErr, rmsErr, stdErr, pStd);
    }

    private StepVerifyMetric executeClosedLoopStep(
            ExtakeController ctrl, double startTicksS, double targetTicksS,
            long[] lastUpdateNs, String label
    ) {
        ctrl.setTargetVelocityTicksPerSec(targetTicksS);
        double vStart = readVoltage(false);
        boolean steppingUp = targetTicksS > startTicksS;

        double pontryaginSec = steppingUp
                ? ExtakeController.computePontryaginMinSpinUpSec(
                        startTicksS * RAD_PER_TICK, targetTicksS * RAD_PER_TICK, vStart, ctrl.getParams())
                : ExtakeController.computePontryaginMinStepDownSec(
                        startTicksS * RAD_PER_TICK, targetTicksS * RAD_PER_TICK, vStart, ctrl.getParams());
        // Always allow enough time for theoretical T* PLUS >= 1.35 s of pure post-arrival steady hold!
        double durationSec = Math.max(2.2,
                (Double.isFinite(pontryaginSec) ? 1.45 * pontryaginSec : 2.5) + 1.45);
        durationSec = Math.min(durationSec, 6.0);

        ElapsedTime timer = new ElapsedTime();
        double lastTelem = -1.0;

        double riseThreshold = steppingUp
                ? (startTicksS + 0.95 * (targetTicksS - startTicksS))
                : (startTicksS - 0.95 * (startTicksS - targetTicksS));
        double riseTime = Double.NaN;
        double maxOvershoot = 0.0;
        int impactTicks = 0;

        List<Double> holdErrors = new ArrayList<>(350);
        List<Double> holdPowers = new ArrayList<>(350);

        while (opModeIsActive() && timer.seconds() < durationSec) {
            clearHubCaches();
            int ticks = motorExtake.getCurrentPosition();
            long nowNs = System.nanoTime();
            double now = timer.seconds();
            double dt = (lastUpdateNs[0] == 0L)
                    ? 0.004 : Math.max(0.001, (nowNs - lastUpdateNs[0]) * 1e-9);
            lastUpdateNs[0] = nowNs;

            double vBus = readVoltage(false);
            checkVoltageOrAbort(vBus);
            double adcAge = Math.max(0.0, (nowNs - lastVoltageReadNs) * 1e-9);
            double u = ctrl.update(ticks, vBus, adcAge, 0.0, 0.0, false, dt);
            motorExtake.setPower(u);

            if (ctrl.isBallImpactActive()) impactTicks++;
            double estTicksS = ctrl.getEstimatedVelocityTicksPerSec();
            if (Double.isNaN(riseTime)) {
                if ((steppingUp && estTicksS >= riseThreshold) || (!steppingUp && estTicksS <= riseThreshold)) {
                    riseTime = now;
                }
            }
            if (steppingUp) {
                maxOvershoot = Math.max(maxOvershoot, estTicksS - targetTicksS);
            } else {
                maxOvershoot = Math.max(maxOvershoot, targetTicksS - estTicksS);
            }

            // Collect steady-state hold metrics STRICTLY AFTER arrival (+0.35 s settle)
            // so spin-up/coast-down transit never contaminates steady-state RMS!
            boolean inPureHoldWindow = (!Double.isNaN(riseTime) && now >= riseTime + 0.35)
                    || (Double.isNaN(riseTime) && now >= durationSec - 0.80);
            if (inPureHoldWindow && now >= durationSec - 1.00) {
                holdErrors.add(targetTicksS - estTicksS);
                holdPowers.add(u);
            }

            if (now - lastTelem > 0.12) {
                lastTelem = now;
                telemetry.addData("Phase", label);
                telemetry.addData("State", "vel=%.0f / %.0f | u=%.2f | mode=%s",
                        estTicksS, targetTicksS, u, ctrl.getMode());
                telemetry.update();
            }
        }
        RobotLog.ii(TAG, String.format(Locale.US,
                "Stage 4B [%s]: rise=%.0fms os=%.1f t/s impactTicks=%d",
                label, (Double.isNaN(riseTime) ? durationSec : riseTime) * 1000.0,
                maxOvershoot, impactTicks));

        double effPct = (Double.isFinite(riseTime) && riseTime > 1e-4 && Double.isFinite(pontryaginSec))
                ? Math.min(100.0, 100.0 * (pontryaginSec / riseTime))
                : 0.0;

        double meanErr = CalibrationMath.mean(holdErrors);
        double rmsErr = CalibrationMath.rms(holdErrors);
        double stdErr = CalibrationMath.stdDev(holdErrors, meanErr);
        double pStd = CalibrationMath.stdDev(holdPowers, CalibrationMath.mean(holdPowers));

        return new StepVerifyMetric(label, startTicksS, targetTicksS,
                Double.isNaN(riseTime) ? durationSec : riseTime,
                pontryaginSec, effPct, maxOvershoot, meanErr, rmsErr, stdErr, pStd);
    }

    // =========================================================================
    // Stage 5 (Optional): Fully Autonomous Pre-Loaded Burst Ball-Shot Tuning
    // =========================================================================
    private ShotTuneResult runStage5AutonomousShotTuning(
            ExtakeController.Params baseParams, boolean pauseToLoadFirst
    ) {
        if (servoTransfer == null) {
            return ShotTuneResult.disabled();
        }

        stopAllMotors();
        if (servoIntake != null) {
            servoIntake.setPosition(Configuration.INTAKE_FLOWER_POSITION_UP);
        }

        // If running at the end of a full calibration, stop flywheel safely so user can load balls
        if (pauseToLoadFirst) {
            waitUntilFlywheelStopped("Stage 5: Coasting flywheel to safe stop");
            boolean prevA = gamepad1.a;
            boolean prevB = gamepad1.b;
            while (opModeIsActive()) {
                if (gamepad1.a && !prevA) break;
                if (gamepad1.b && !prevB) return ShotTuneResult.disabled();
                prevA = gamepad1.a;
                prevB = gamepad1.b;

                telemetry.addData("Phase", "Stage 5: SAFE LOAD PAUSE (flywheel stopped)");
                telemetry.addLine("Load 1-3 balls behind closed transfer gate.");
                telemetry.addLine("Aim shooter safely, then:");
                telemetry.addLine("  [A] Start Autonomous Burst   |   [B] Skip Stage 5");
                telemetry.update();
                sleep(30);
            }
            if (!opModeIsActive()) return ShotTuneResult.disabled();
        }

        double vNow = readVoltage(true);
        double maxAchTicksS = ExtakeController.estimateMaxSpeedRadPerSec(vNow, baseParams) / RAD_PER_TICK;
        double shotTarget = Math.round(Range.clip(
                Math.min(verifyTargetTicksPerSec, 0.84 * maxAchTicksS),
                700.0, 2200.0) / 50.0) * 50.0;

        // Burst 1: Baseline autonomous burst (boost = 0 V) to measure pure ball physics & feed latency
        ExtakeController.Params baselineParams = baseParams.copy();
        baselineParams.shotFeedBoostVolts = 0.0;
        baselineParams.shotFeedDelaySec = 0.0;
        List<ShotRecord> baselineShots = executeAutonomousShotBurst(
                baselineParams, shotTarget, "Stage 5 (Baseline Burst)");
        stopAllMotors();

        if (baselineShots.isEmpty() || !opModeIsActive()) {
            return ShotTuneResult.disabled();
        }

        ShotTuneResult initialFit = CalibrationMath.synthesizeShotTuning(
                baselineShots, baseParams, Collections.emptyList());

        // Optional Burst 2: Let user reload 1-3 balls to live-verify the synthesized boost vs baseline!
        waitUntilFlywheelStopped("Stage 5: Coasting before optional verify burst");
        boolean runVerifyBurst = false;
        boolean prevA = gamepad1.a;
        boolean prevB = gamepad1.b;
        while (opModeIsActive()) {
            if (gamepad1.a && !prevA) {
                runVerifyBurst = true;
                break;
            }
            if (gamepad1.b && !prevB) {
                break;
            }
            prevA = gamepad1.a;
            prevB = gamepad1.b;

            telemetry.addData("Stage 5 Baseline Done", "%d shots @ %.0f ticks/s",
                    initialFit.shotCount, shotTarget);
            telemetry.addData("Drop / Recovery", "%.0f ticks/s | %.0f ms (os=%.0f t/s)",
                    initialFit.meanDropTicksS, initialFit.meanRecoverySec * 1000.0,
                    initialFit.maxPostShotOvershootTicksS);
            telemetry.addData("Feed Delay / Contact", "%.0f ms (±%.0f ms) | %.0f ms",
                    initialFit.meanFeedDelaySec * 1000.0, initialFit.feedDelayStdSec * 1000.0,
                    initialFit.shotFeedPulseSec * 1000.0);
            telemetry.addData("Synthesized Boost", initialFit.feedTimingConsistent
                    ? String.format(Locale.US, "+%.2f V @ %.0f ms for %.0f ms (Qimp=%.0f)",
                    initialFit.shotFeedBoostVolts, initialFit.shotFeedDelaySec * 1000.0,
                    initialFit.shotFeedPulseSec * 1000.0, initialFit.recommendedQVelImpact)
                    : String.format(Locale.US, "0.00 V (feed jitter > 45ms -> reactive Qimp=%.0f)",
                    initialFit.recommendedQVelImpact));
            telemetry.addLine("----------------------------------------");
            telemetry.addLine("[A] Reload 1-3 balls & Verify Tuned Boost   |   [B] Finish");
            telemetry.update();
            sleep(30);
        }

        List<ShotRecord> verifyShots = Collections.emptyList();
        if (runVerifyBurst && opModeIsActive()) {
            ExtakeController.Params tunedParams = baseParams.copy();
            tunedParams.shotFeedBoostVolts = initialFit.shotFeedBoostVolts;
            tunedParams.shotFeedPulseSec = initialFit.shotFeedPulseSec;
            tunedParams.shotFeedDelaySec = initialFit.shotFeedDelaySec;
            tunedParams.qVelImpactRadS2PerS = initialFit.recommendedQVelImpact;
            verifyShots = executeAutonomousShotBurst(
                    tunedParams, shotTarget, "Stage 5 (Verify Tuned Burst)");
            stopAllMotors();
        }

        ShotTuneResult finalFit = CalibrationMath.synthesizeShotTuning(baselineShots, baseParams, verifyShots);
        baseParams.shotFeedBoostVolts = finalFit.shotFeedBoostVolts;
        baseParams.shotFeedPulseSec = finalFit.shotFeedPulseSec;
        baseParams.shotFeedDelaySec = finalFit.shotFeedDelaySec;
        baseParams.qVelImpactRadS2PerS = finalFit.recommendedQVelImpact;
        return finalFit;
    }

    /**
     * Autonomously spins up the flywheel, feeds pre-loaded balls one-by-one using intake +
     * {@code servoTransfer}, singulates each ball by closing the gate the instant flywheel impact
     * is detected, waits for clean recovery, and auto-terminates when the chute is empty.
     */
    private List<ShotRecord> executeAutonomousShotBurst(
            ExtakeController.Params params, double targetTicksS, String phaseLabel
    ) {
        final double IMPACT_DROP_THRESHOLD_TICKS_S = 38.0;
        final double MIN_LOG_DROP_TICKS_S = 45.0;
        final double MIN_FEED_BLANKING_SEC = 0.065;
        final double MIN_SHOT_RECOVERY_SEC = 0.040;
        final double EMPTY_CHUTE_TIMEOUT_SEC = 2.20;
        final int MAX_SHOTS_PER_BURST = 6;

        ExtakeController ctrl = new ExtakeController(params);
        ctrl.setTargetVelocityTicksPerSec(targetTicksS);
        servoTransfer.setPosition(Configuration.INTAKE_TRANSFER_POSITION_CLOSED);
        setIntakePower(0.0);
        if (servoIntake != null) {
            servoIntake.setPosition(Configuration.INTAKE_FLOWER_POSITION_UP);
        }

        List<ShotRecord> records = new ArrayList<>();
        // 0 = SPIN_UP_SETTLE, 1 = FEEDING_BALL, 2 = TRACKING_RECOVERY
        int state = 0;

        ElapsedTime timer = new ElapsedTime();
        long prevNs = 0L;
        double stateEnterSec = 0.0;
        double settleAccumSec = 0.0;
        double baselineVelSum = 0.0;
        int baselineVelCount = 0;
        double baselineVelTicksS = targetTicksS;

        double feedOpenSec = 0.0;
        double contactSec = 0.0;
        double minVelTicksS = targetTicksS;
        double troughSec = 0.0;
        double recoverySec = Double.NaN;
        double maxPostVelTicksS = targetTicksS;
        double recoverDwellSec = 0.0;

        boolean prevB = gamepad1.b;
        double lastTelem = -1.0;

        while (opModeIsActive()) {
            clearHubCaches();
            int ticks = motorExtake.getCurrentPosition();
            long nowNs = System.nanoTime();
            double now = timer.seconds();
            double dt = (prevNs == 0L) ? 0.004 : Math.max(0.001, (nowNs - prevNs) * 1e-9);
            prevNs = nowNs;

            if (gamepad1.b && !prevB) break;
            prevB = gamepad1.b;

            // Only feed transferOpen preview into controller once delay/boost are configured;
            // during Baseline Burst (delay=0, boost=0), feeding transferOpen=true at t=0 arms
            // qVelImpact ~230 ms early right during intake-motor startup sag and creates ghost blips!
            boolean transferOpen = (state == 1)
                    && (params.shotFeedBoostVolts > 0.0 || params.shotFeedDelaySec > 0.0);
            double vBus = readVoltage(false);
            checkVoltageOrAbort(vBus);
            double adcAge = Math.max(0.0, (nowNs - lastVoltageReadNs) * 1e-9);
            double u = ctrl.update(ticks, vBus, adcAge, 0.0, 0.0, transferOpen, dt);
            motorExtake.setPower(u);

            double estVel = ctrl.getEstimatedVelocityTicksPerSec();

            if (state == 0) {
                // SPIN_UP_SETTLE: wait for quiet target hold before opening gate
                servoTransfer.setPosition(Configuration.INTAKE_TRANSFER_POSITION_CLOSED);
                setIntakePower(0.0);

                double neededDwell = records.isEmpty() ? 0.35 : 0.25;
                if (ctrl.isAtTarget() || Math.abs(targetTicksS - estVel) <= 18.0) {
                    settleAccumSec += dt;
                    if (settleAccumSec >= Math.max(0.0, neededDwell - 0.20)) {
                        baselineVelSum += estVel;
                        baselineVelCount++;
                    }
                } else {
                    settleAccumSec = 0.0;
                    baselineVelSum = 0.0;
                    baselineVelCount = 0;
                }

                boolean timedOutReady = (now - stateEnterSec) >= 4.5 && Math.abs(targetTicksS - estVel) <= 60.0;
                if (settleAccumSec >= neededDwell || timedOutReady) {
                    baselineVelTicksS = (baselineVelCount >= 5) ? (baselineVelSum / baselineVelCount) : estVel;
                    // Open transfer & drive intake motors to feed 1 ball
                    servoTransfer.setPosition(Configuration.INTAKE_TRANSFER_POSITION_OPEN);
                    setIntakePower(intakeFeedPower);
                    feedOpenSec = now;
                    stateEnterSec = now;
                    state = 1;
                } else if ((now - stateEnterSec) >= 5.5) {
                    // Unable to reach target velocity -> stop safely
                    break;
                }
            } else if (state == 1) {
                // FEEDING_BALL: wait past mechanical gate-travel blanking, then singulate on real drop!
                double dropNow = baselineVelTicksS - estVel;
                if ((now - feedOpenSec) >= MIN_FEED_BLANKING_SEC
                        && dropNow >= IMPACT_DROP_THRESHOLD_TICKS_S) {
                    // Singulate! Immediately close transfer gate and stop intake motors
                    servoTransfer.setPosition(Configuration.INTAKE_TRANSFER_POSITION_CLOSED);
                    setIntakePower(0.0);

                    contactSec = now;
                    minVelTicksS = estVel;
                    troughSec = now;
                    recoverySec = Double.NaN;
                    maxPostVelTicksS = baselineVelTicksS;
                    recoverDwellSec = 0.0;
                    stateEnterSec = now;
                    state = 2;
                } else if ((now - feedOpenSec) >= EMPTY_CHUTE_TIMEOUT_SEC) {
                    // Chute is empty! Cleanly finish autonomous burst
                    servoTransfer.setPosition(Configuration.INTAKE_TRANSFER_POSITION_CLOSED);
                    setIntakePower(0.0);
                    break;
                }
            } else {
                // TRACKING_RECOVERY: gate closed, intake stopped; measure trough, recovery & overshoot
                if (estVel < minVelTicksS) {
                    minVelTicksS = estVel;
                    troughSec = now;
                }
                double dropSoFar = baselineVelTicksS - minVelTicksS;
                if (dropSoFar >= MIN_LOG_DROP_TICKS_S) {
                    if (Double.isNaN(recoverySec) && estVel >= baselineVelTicksS - 20.0) {
                        recoverySec = now - contactSec;
                    }
                    if (!Double.isNaN(recoverySec)) {
                        maxPostVelTicksS = Math.max(maxPostVelTicksS, estVel);
                        if (Math.abs(estVel - baselineVelTicksS) <= 22.0) {
                            recoverDwellSec += dt;
                        } else {
                            recoverDwellSec = 0.0;
                        }
                    }
                }

                double elapsed = now - contactSec;
                boolean doneRecovering = (!Double.isNaN(recoverySec) && elapsed >= 0.40 && recoverDwellSec >= 0.22)
                        || elapsed >= 1.60;
                if (doneRecovering) {
                    double rec = Double.isNaN(recoverySec) ? elapsed : recoverySec;
                    double rawFeedDelay = Math.max(0.0, contactSec - feedOpenSec);
                    if (dropSoFar >= MIN_LOG_DROP_TICKS_S
                            && rec >= MIN_SHOT_RECOVERY_SEC
                            && rawFeedDelay >= MIN_FEED_BLANKING_SEC) {
                        // Crossing -38 t/s in the quiet EKF lags actual first ball touch by ~20 ms;
                        // back-date feedDelay and extend contactDur by 20 ms so boost aligns on touch!
                        double onsetLagSec = 0.020;
                        double feedDelay = Math.max(0.0, rawFeedDelay - onsetLagSec);
                        double contactDur = Range.clip((troughSec - contactSec) + onsetLagSec, 0.020, 0.080);
                        double postOs = Math.max(0.0, maxPostVelTicksS - baselineVelTicksS);
                        ShotRecord sr = new ShotRecord(dropSoFar, feedDelay, contactDur, rec, postOs);
                        records.add(sr);
                        RobotLog.ii(TAG, String.format(Locale.US,
                                "%s Shot #%d: drop=%.0f t/s feed=%.0fms contact=%.0fms rec=%.0fms os=%.0f t/s",
                                phaseLabel, records.size(), sr.dropTicksS, sr.feedDelaySec * 1000.0,
                                sr.contactDurationSec * 1000.0, sr.recoverySec * 1000.0, sr.postOvershootTicksS));
                    }

                    if (records.size() >= MAX_SHOTS_PER_BURST) {
                        break;
                    }
                    // Immediately ready for next pre-loaded ball!
                    state = 0;
                    stateEnterSec = now;
                    settleAccumSec = 0.0;
                    baselineVelSum = 0.0;
                    baselineVelCount = 0;
                }
            }

            if (now - lastTelem > 0.10) {
                lastTelem = now;
                String stName = (state == 0) ? "SPIN_UP/SETTLE"
                        : ((state == 1) ? "AUTO-FEEDING BALL..." : "MEASURING RECOVERY");
                telemetry.addData("Phase", "%s [B=Stop]", phaseLabel);
                telemetry.addData("State", stName);
                telemetry.addData("Flywheel", "%.0f / %.0f ticks/s | u=%.2f | mode=%s",
                        estVel, targetTicksS, u, ctrl.getMode());
                if (!records.isEmpty()) {
                    ShotRecord last = records.get(records.size() - 1);
                    telemetry.addData("Logged Shots", "%d (last: drop=%.0f t/s, feed=%.0fms, rec=%.0fms)",
                            records.size(), last.dropTicksS, last.feedDelaySec * 1000.0, last.recoverySec * 1000.0);
                } else {
                    telemetry.addData("Logged Shots", "0 (waiting for Ball #1)");
                }
                telemetry.update();
            }
        }

        servoTransfer.setPosition(Configuration.INTAKE_TRANSFER_POSITION_CLOSED);
        setIntakePower(0.0);
        motorExtake.setPower(0.0);
        return records;
    }

    private void displayShotOnlyResultsUntilExit(ExtakeController.Params params, ShotTuneResult shot) {
        boolean prevB = gamepad1.b;
        while (opModeIsActive()) {
            if (gamepad1.b && !prevB) break;
            prevB = gamepad1.b;

            if (!shot.enabled) {
                telemetry.addData("SHOTS ONLY COMPLETE [B=Exit]", "No ball impacts detected!");
                telemetry.addLine("Check balls are loaded behind gate & intake power [L/R] feeds cleanly.");
            } else {
                telemetry.addData("SHOTS ONLY COMPLETE [B=Exit]", "Paste snippet from Logcat!");
                telemetry.addData("Baseline (" + shot.shotCount + " shots)",
                        "drop=%.0f t/s | rec=%.0f ms | os=%.0f t/s",
                        shot.meanDropTicksS, shot.meanRecoverySec * 1000.0, shot.maxPostShotOvershootTicksS);
                telemetry.addData("Feed Timing", "delay=%.0f ms (±%.0f ms) | contact=%.0f ms | consistent=%s",
                        shot.meanFeedDelaySec * 1000.0, shot.feedDelayStdSec * 1000.0,
                        shot.shotFeedPulseSec * 1000.0, shot.feedTimingConsistent);
                telemetry.addData("Tuned Boost", "+%.2f V @ %.0f ms for %.0f ms | Qimp=%.0f",
                        params.shotFeedBoostVolts, params.shotFeedDelaySec * 1000.0,
                        params.shotFeedPulseSec * 1000.0, params.qVelImpactRadS2PerS);
                if (shot.verifyShotCount > 0) {
                    telemetry.addData("Verified (" + shot.verifyShotCount + " shots)",
                            "rec=%.0f ms (vs %.0f ms base) | os=%.0f t/s",
                            shot.verifyRecoverySec * 1000.0, shot.meanRecoverySec * 1000.0,
                            shot.verifyMaxOvershootTicksS);
                }
            }
            telemetry.update();
            sleep(40);
        }
    }

    private void setIntakePower(double power) {
        if (motorIntakeLeft != null) motorIntakeLeft.setPower(power);
        if (motorIntakeRight != null) motorIntakeRight.setPower(power);
    }

    // =========================================================================
    // Hardware Helpers & Telemetry Pages
    // =========================================================================
    private void waitUntilFlywheelStopped(String label) {
        motorExtake.setPower(0.0);
        ElapsedTime timer = new ElapsedTime();
        clearHubCaches();
        int prevTicks = motorExtake.getCurrentPosition();
        int still = 0;
        double lastTelem = -1.0;

        while (opModeIsActive() && timer.seconds() < 6.0) {
            clearHubCaches();
            int ticks = motorExtake.getCurrentPosition();
            if (ticks == prevTicks) {
                still++;
                if (still >= 18) break;
            } else {
                still = 0;
                prevTicks = ticks;
            }
            if (timer.seconds() - lastTelem > 0.2) {
                lastTelem = timer.seconds();
                telemetry.addData("Phase", label);
                telemetry.addData("Vel", "%.0f ticks/s", motorExtake.getVelocity());
                telemetry.update();
            }
            sleep(8);
        }
    }

    private void clearHubCaches() {
        for (LynxModule module : lynxModules) {
            module.clearBulkCache();
        }
    }

    private double readVoltage(boolean forceLive) {
        long nowNs = System.nanoTime();
        if (voltageSensor != null && (forceLive || lastVoltageReadNs == 0L
                || (nowNs - lastVoltageReadNs) >= VOLTAGE_CACHE_NS)) {
            double v = voltageSensor.getVoltage();
            if (Double.isFinite(v) && v > 4.0) {
                cachedBusVoltage = v;
                lastVoltageReadNs = nowNs;
            }
        }
        return cachedBusVoltage;
    }

    private void checkVoltageOrAbort(double vBus) {
        if (vBus < MIN_SAFE_VOLTAGE) {
            throw new CalibrationAbortException(String.format(Locale.US,
                    "Bus voltage dropped to %.2f V (< %.1f V safe floor)!", vBus, MIN_SAFE_VOLTAGE));
        }
    }

    private void stopAllMotors() {
        if (motorExtake != null) motorExtake.setPower(0.0);
        if (motorIntakeLeft != null) motorIntakeLeft.setPower(0.0);
        if (motorIntakeRight != null) motorIntakeRight.setPower(0.0);
        if (motorTurret != null) motorTurret.setPower(0.0);
        if (servoTransfer != null) {
            servoTransfer.setPosition(Configuration.INTAKE_TRANSFER_POSITION_CLOSED);
        }
    }

    private void displayResultsPage(
            int page, CalibrationResult res, VerifySummary verify, ShotTuneResult shot
    ) {
        telemetry.addData("COMPLETE [A=Next Page, B=Exit]", "Page %d / 4 (Full snippet in Logcat)", page + 1);
        if (page == 0) {
            telemetry.addData("Coast c0/c1/c2", "%.3f / %.4f / %.6f (R2=%.3f)",
                    res.coast.c0RadS2, res.coast.c1PerSec, res.coast.c2PerRad, res.coast.rSquared);
            telemetry.addData("CCM kA / kE / Vb", "%.5f / %.5f / %.3f (R2=%.3f)",
                    res.ccm.kA, res.ccm.kE, res.ccm.vBrush, res.ccm.rSquared);
            telemetry.addData("Delay / R_a / R_b", "%.1f ms | %.2f Ohm | %.3f Ohm",
                    res.ccm.tauEffSec * 1000.0, res.ccm.rEffOhms, res.ccm.rBattOhms);
            telemetry.addData("Brake Mode", res.brake.tested
                    ? String.format(Locale.US, "PLUG Vd=%.2fV | ratio=%.2fx (slip=%s)",
                    res.brake.reverseDiodeDropVolts, res.brake.brakeKaRatio, res.brake.beltSlipWarning)
                    : "FLOAT COAST (0 A - belt-safe)");
        } else if (page == 1) {
            telemetry.addData("DCM Model", "gamma=%.4f Vd=%.2fV fast=%s",
                    res.dcmNoise.dcmGamma, res.dcmNoise.diodeDropVolts, res.dcmNoise.fastDecay);
            telemetry.addData("DCM vs Linear RMS", "%.3f V vs %.3f V",
                    res.dcmNoise.modelRmsVolts, res.dcmNoise.linearRmsVolts);
            telemetry.addData("Noise Jitter/Hall", "%.2f ms | %.3f rad",
                    res.dcmNoise.bulkJitterSec * 1000.0, res.dcmNoise.hallNoiseRad);
            telemetry.addData("Spectrum 1x/7x/Pk", "%.3f / %.3f / %.3f rad @ %.1f Hz",
                    res.dcmNoise.maxGoertzel1xRad, res.dcmNoise.maxGoertzel7xRad,
                    res.dcmNoise.peakResonanceRad, res.dcmNoise.peakResonanceHz);
        } else if (page == 2) {
            telemetry.addData("EKF Qv/Qd/Qimp", "%.1f / %.1f / %.0f",
                    res.params.qVelQuietRadS2PerS, res.params.qDistQuietRadS4PerS, res.params.qVelImpactRadS2PerS);
            telemetry.addData("LQR qE/rU/pLand", "%.2f / %.2f / %.2f",
                    res.params.lqrQe, res.params.lqrRu, res.params.landingPole);
            telemetry.addData("Guards H/B (rad/s)", "H=%.1f/%.1f | B=%.1f/%.1f",
                    res.params.holdEnterTolRadS, res.params.holdExitTolRadS,
                    res.params.brakeEngageTolRadS, res.params.brakeReleaseTolRadS);
            telemetry.addData("Max @ V_bus / Shot", "%.0f t/s @ %.1fV | boost=%.2f V",
                    verify.maxAchievableTicksPerSec, verify.verifyBusVoltage, res.params.shotFeedBoostVolts);
        } else {
            telemetry.addData("Max Speed (u=1.0)", "%.0f ticks/s @ %.1f V",
                    verify.maxAchievableTicksPerSec, verify.verifyBusVoltage);
            for (StepVerifyMetric m : verify.steps) {
                telemetry.addData(m.label, "t=%.0fms (%.0f%% T*) os=%.0f rms=%.1f uStd=%.3f",
                        m.riseTimeSec * 1000.0, m.speedEfficiencyPct, m.overshootTicksS,
                        m.holdRmsTicksS, m.holdPowerStd);
            }
            if (shot.enabled) {
                telemetry.addData("Shots (" + shot.shotCount + ")",
                        "drop=%.0f t/s rec=%.0f ms os=%.0f boost=%.2fV@%.0fms",
                        shot.meanDropTicksS, shot.meanRecoverySec * 1000.0, shot.maxPostShotOvershootTicksS,
                        shot.shotFeedBoostVolts, shot.shotFeedDelaySec * 1000.0);
            }
        }
        telemetry.update();
    }

    // =========================================================================
    // Pure-Java Immutable Data Models & CalibrationMath (100% Unit-Testable)
    // =========================================================================

    public static final class CalibrationAbortException extends RuntimeException {
        public CalibrationAbortException(String message) {
            super(message);
        }
    }

    public static final class TimeSample {
        public final double tSec;
        public final double busVoltage;
        public final double powerCmd;
        public final int encoderTicks;
        public final double hwVelTicksPerSec;
        public final double motorCurrentAmps;
        public final double turretVelRadS;

        public TimeSample(double tSec, double busVoltage, double powerCmd, int encoderTicks,
                          double hwVelTicksPerSec, double motorCurrentAmps, double turretVelRadS) {
            this.tSec = tSec;
            this.busVoltage = busVoltage;
            this.powerCmd = powerCmd;
            this.encoderTicks = encoderTicks;
            this.hwVelTicksPerSec = hwVelTicksPerSec;
            this.motorCurrentAmps = motorCurrentAmps;
            this.turretVelRadS = turretVelRadS;
        }
    }

    public static final class Stage0Result {
        public final boolean polarityOk;
        public final double restVocVolts;
        public final double meanDtSec;
        public final double pulseDeltaTicks;

        public Stage0Result(boolean polarityOk, double restVocVolts, double meanDtSec, double pulseDeltaTicks) {
            this.polarityOk = polarityOk;
            this.restVocVolts = restVocVolts;
            this.meanDtSec = meanDtSec;
            this.pulseDeltaTicks = pulseDeltaTicks;
        }
    }

    public static final class CoastFitResult {
        public final double c0RadS2;
        public final double c1PerSec;
        public final double c2PerRad;
        public final double rSquared;
        public final int windowCount;
        public final double peakOmegaRadS;

        public CoastFitResult(double c0RadS2, double c1PerSec, double c2PerRad,
                              double rSquared, int windowCount, double peakOmegaRadS) {
            this.c0RadS2 = c0RadS2;
            this.c1PerSec = c1PerSec;
            this.c2PerRad = c2PerRad;
            this.rSquared = rSquared;
            this.windowCount = windowCount;
            this.peakOmegaRadS = peakOmegaRadS;
        }
    }

    public static final class CcmFitResult {
        public final double kA;
        public final double kE;
        public final double vBrush;
        public final double tauEffSec;
        public final double rEffOhms;
        public final double rBattOhms;
        public final double peakSagVolts;
        public final double rSquared;
        public final double meanDtSec;
        public final int windowCount;

        public CcmFitResult(double kA, double kE, double vBrush, double tauEffSec,
                            double rEffOhms, double rBattOhms, double peakSagVolts,
                            double rSquared, double meanDtSec, int windowCount) {
            this.kA = kA;
            this.kE = kE;
            this.vBrush = vBrush;
            this.tauEffSec = tauEffSec;
            this.rEffOhms = rEffOhms;
            this.rBattOhms = rBattOhms;
            this.peakSagVolts = peakSagVolts;
            this.rSquared = rSquared;
            this.meanDtSec = meanDtSec;
            this.windowCount = windowCount;
        }
    }

    public static final class BrakeFitResult {
        public final boolean tested;
        public final double reverseDiodeDropVolts;
        public final double brakeKaRatio;
        public final double peakBrakeCurrentAmps;
        public final boolean beltSlipWarning;

        public BrakeFitResult(boolean tested, double reverseDiodeDropVolts, double brakeKaRatio,
                              double peakBrakeCurrentAmps, boolean beltSlipWarning) {
            this.tested = tested;
            this.reverseDiodeDropVolts = reverseDiodeDropVolts;
            this.brakeKaRatio = brakeKaRatio;
            this.peakBrakeCurrentAmps = peakBrakeCurrentAmps;
            this.beltSlipWarning = beltSlipWarning;
        }

        public static BrakeFitResult untested() {
            return new BrakeFitResult(false, 0.90, 1.0, 0.0, false);
        }
    }

    public static final class PlateauSample {
        public final double duty;
        public final double meanBusVoltage;
        public final double meanOmegaRadS;
        public final double meanAccelRadS2;
        public final double meanCurrentAmps;
        public final double posResidualVarRad2;
        public final double goertzel1xRad;
        public final double goertzel7xRad;
        public final double peakFreqHz;
        public final double peakAmpRad;

        public PlateauSample(double duty, double meanBusVoltage, double meanOmegaRadS,
                             double meanAccelRadS2, double meanCurrentAmps, double posResidualVarRad2,
                             double goertzel1xRad, double goertzel7xRad,
                             double peakFreqHz, double peakAmpRad) {
            this.duty = duty;
            this.meanBusVoltage = meanBusVoltage;
            this.meanOmegaRadS = meanOmegaRadS;
            this.meanAccelRadS2 = meanAccelRadS2;
            this.meanCurrentAmps = meanCurrentAmps;
            this.posResidualVarRad2 = posResidualVarRad2;
            this.goertzel1xRad = goertzel1xRad;
            this.goertzel7xRad = goertzel7xRad;
            this.peakFreqHz = peakFreqHz;
            this.peakAmpRad = peakAmpRad;
        }
    }

    public static final class DcmNoiseResult {
        public final double dcmGamma;
        public final double diodeDropVolts;
        public final boolean fastDecay;
        public final double modelRmsVolts;
        public final double linearRmsVolts;
        public final double bulkJitterSec;
        public final double hallNoiseRad;
        public final double maxGoertzel1xRad;
        public final double maxGoertzel7xRad;
        public final double peakResonanceHz;
        public final double peakResonanceRad;
        public final List<PlateauSample> plateaus;

        public DcmNoiseResult(double dcmGamma, double diodeDropVolts, boolean fastDecay,
                              double modelRmsVolts, double linearRmsVolts,
                              double bulkJitterSec, double hallNoiseRad,
                              double maxGoertzel1xRad, double maxGoertzel7xRad,
                              double peakResonanceHz, double peakResonanceRad,
                              List<PlateauSample> plateaus) {
            this.dcmGamma = dcmGamma;
            this.diodeDropVolts = diodeDropVolts;
            this.fastDecay = fastDecay;
            this.modelRmsVolts = modelRmsVolts;
            this.linearRmsVolts = linearRmsVolts;
            this.bulkJitterSec = bulkJitterSec;
            this.hallNoiseRad = hallNoiseRad;
            this.maxGoertzel1xRad = maxGoertzel1xRad;
            this.maxGoertzel7xRad = maxGoertzel7xRad;
            this.peakResonanceHz = peakResonanceHz;
            this.peakResonanceRad = peakResonanceRad;
            this.plateaus = plateaus;
        }
    }

    public static final class TurretCouplingResult {
        public final boolean enabled;
        public final double deltaDragPerRadS;
        public final double meanTurretRateRadS;

        public TurretCouplingResult(boolean enabled, double deltaDragPerRadS, double meanTurretRateRadS) {
            this.enabled = enabled;
            this.deltaDragPerRadS = deltaDragPerRadS;
            this.meanTurretRateRadS = meanTurretRateRadS;
        }

        public static TurretCouplingResult disabled() {
            return new TurretCouplingResult(false, 0.0, 0.0);
        }
    }

    public static final class StepVerifyMetric {
        public final String label;
        public final double startTicksS;
        public final double targetTicksS;
        public final double riseTimeSec;
        public final double pontryaginMinSec;
        public final double speedEfficiencyPct;
        public final double overshootTicksS;
        public final double holdMeanErrTicksS;
        public final double holdRmsTicksS;
        public final double holdStdTicksS;
        public final double holdPowerStd;

        public StepVerifyMetric(String label, double startTicksS, double targetTicksS,
                                double riseTimeSec, double pontryaginMinSec, double speedEfficiencyPct,
                                double overshootTicksS, double holdMeanErrTicksS,
                                double holdRmsTicksS, double holdStdTicksS, double holdPowerStd) {
            this.label = label;
            this.startTicksS = startTicksS;
            this.targetTicksS = targetTicksS;
            this.riseTimeSec = riseTimeSec;
            this.pontryaginMinSec = pontryaginMinSec;
            this.speedEfficiencyPct = speedEfficiencyPct;
            this.overshootTicksS = overshootTicksS;
            this.holdMeanErrTicksS = holdMeanErrTicksS;
            this.holdRmsTicksS = holdRmsTicksS;
            this.holdStdTicksS = holdStdTicksS;
            this.holdPowerStd = holdPowerStd;
        }
    }

    public static final class VerifySummary {
        public final List<StepVerifyMetric> steps;
        public final boolean idleCoastZeroPowerOk;
        public final double verifyBusVoltage;
        public final double maxAchievableTicksPerSec;

        public VerifySummary(List<StepVerifyMetric> steps, boolean idleCoastZeroPowerOk,
                             double verifyBusVoltage, double maxAchievableTicksPerSec) {
            this.steps = steps;
            this.idleCoastZeroPowerOk = idleCoastZeroPowerOk;
            this.verifyBusVoltage = verifyBusVoltage;
            this.maxAchievableTicksPerSec = maxAchievableTicksPerSec;
        }
    }

    public static final class ShotRecord {
        public final double dropTicksS;
        public final double feedDelaySec;
        public final double contactDurationSec;
        public final double recoverySec;
        public final double postOvershootTicksS;

        public ShotRecord(double dropTicksS, double feedDelaySec, double contactDurationSec,
                          double recoverySec, double postOvershootTicksS) {
            this.dropTicksS = dropTicksS;
            this.feedDelaySec = feedDelaySec;
            this.contactDurationSec = contactDurationSec;
            this.recoverySec = recoverySec;
            this.postOvershootTicksS = postOvershootTicksS;
        }
    }

    public static final class ShotTuneResult {
        public final boolean enabled;
        public final int shotCount;
        public final double meanDropTicksS;
        public final double meanRecoverySec;
        public final double maxPostShotOvershootTicksS;
        public final double meanFeedDelaySec;
        public final double feedDelayStdSec;
        public final boolean feedTimingConsistent;
        public final double shotFeedBoostVolts;
        public final double shotFeedPulseSec;
        public final double shotFeedDelaySec;
        public final double recommendedQVelImpact;
        public final int verifyShotCount;
        public final double verifyRecoverySec;
        public final double verifyMaxOvershootTicksS;

        public ShotTuneResult(boolean enabled, int shotCount, double meanDropTicksS,
                              double meanRecoverySec, double maxPostShotOvershootTicksS,
                              double meanFeedDelaySec, double feedDelayStdSec,
                              boolean feedTimingConsistent, double shotFeedBoostVolts,
                              double shotFeedPulseSec, double shotFeedDelaySec,
                              double recommendedQVelImpact, int verifyShotCount,
                              double verifyRecoverySec, double verifyMaxOvershootTicksS) {
            this.enabled = enabled;
            this.shotCount = shotCount;
            this.meanDropTicksS = meanDropTicksS;
            this.meanRecoverySec = meanRecoverySec;
            this.maxPostShotOvershootTicksS = maxPostShotOvershootTicksS;
            this.meanFeedDelaySec = meanFeedDelaySec;
            this.feedDelayStdSec = feedDelayStdSec;
            this.feedTimingConsistent = feedTimingConsistent;
            this.shotFeedBoostVolts = shotFeedBoostVolts;
            this.shotFeedPulseSec = shotFeedPulseSec;
            this.shotFeedDelaySec = shotFeedDelaySec;
            this.recommendedQVelImpact = recommendedQVelImpact;
            this.verifyShotCount = verifyShotCount;
            this.verifyRecoverySec = verifyRecoverySec;
            this.verifyMaxOvershootTicksS = verifyMaxOvershootTicksS;
        }

        public static ShotTuneResult disabled() {
            return new ShotTuneResult(false, 0, 0.0, 0.0, 0.0,
                    0.0, 0.0, false, 0.0, 0.030, 0.0, 1500.0, 0, 0.0, 0.0);
        }
    }

    public static final class CalibrationResult {
        public final Stage0Result stage0;
        public final CoastFitResult coast;
        public final CcmFitResult ccm;
        public final BrakeFitResult brake;
        public final DcmNoiseResult dcmNoise;
        public final TurretCouplingResult turretCoupling;
        public final ExtakeController.Params params;

        public CalibrationResult(Stage0Result stage0, CoastFitResult coast, CcmFitResult ccm,
                                 BrakeFitResult brake, DcmNoiseResult dcmNoise,
                                 TurretCouplingResult turretCoupling, ExtakeController.Params params) {
            this.stage0 = stage0;
            this.coast = coast;
            this.ccm = ccm;
            this.brake = brake;
            this.dcmNoise = dcmNoise;
            this.turretCoupling = turretCoupling;
            this.params = params;
        }
    }

    /**
     * Pure-Java numerical identification, physics model selection, and optimal controller synthesis
     * algorithms (zero Android/SDK dependencies so every stage is covered by JVM unit tests).
     */
    public static final class CalibrationMath {

        private static final double TWO_PI = 2.0 * Math.PI;
        private static final double NOMINAL_ARMATURE_OHM = 1.304;

        private CalibrationMath() {}

        /**
         * Stage 1: Integral-form Huber-IRLS regression with non-negativity projection on pure
         * FLOAT coast-down traces ({@code u = 0, I == 0}):
         * {@code -(omega_b - omega_a) = c0 * dt + c1 * dTheta + c2 * int(omega^2 dt)}.
         */
        public static CoastFitResult fitCoastDown(List<List<TimeSample>> coastTraces, double ticksPerRev) {
            double radPerTick = TWO_PI / Math.max(1.0, ticksPerRev);
            List<double[]> rowsX = new ArrayList<>();
            List<Double> rowsY = new ArrayList<>();
            double peakOmega = 0.0;

            for (List<TimeSample> trace : coastTraces) {
                if (trace == null || trace.size() < 25) continue;
                int n = trace.size();
                double[] t = new double[n];
                double[] theta = new double[n];
                extractUnwrappedTimePos(trace, radPerTick, t, theta);
                // Smooth passive coast-down lasts several seconds; wider zero-lag SG window
                // (120 ms) + 0.50 s integral macro-windows boost 28-CPR SNR by >20x.
                double[] omega = estimateZeroLagVelocity(t, theta, 0.12);

                double dtEst = Math.max(0.002, (t[n - 1] - t[0]) / Math.max(1, n - 1));
                int margin = Math.max(6, (int) Math.round(0.13 / dtEst));
                int winSamples = Math.max(16, (int) Math.round(0.50 / dtEst));
                int step = Math.max(4, winSamples / 6);

                for (int a = margin; a + winSamples < n - margin; a += step) {
                    int b = a + winSamples;
                    // Stay strictly above stiction stop zone and purely coasting
                    if (omega[a] < 35.0 || omega[b] < 25.0) continue;
                    if (Math.abs(trace.get(a).powerCmd) > 1e-4 || Math.abs(trace.get(b).powerCmd) > 1e-4) continue;

                    peakOmega = Math.max(peakOmega, omega[a]);
                    double dtWin = t[b] - t[a];
                    double dTheta = theta[b] - theta[a];
                    double intW2 = integrateSquared(t, omega, a, b);
                    double y = omega[a] - omega[b]; // positive deceleration drop

                    if (dtWin > 0.03 && y > 0.0) {
                        rowsX.add(new double[]{dtWin, dTheta, intW2});
                        rowsY.add(y);
                    }
                }
            }

            if (rowsX.size() < 5) {
                return new CoastFitResult(6.5, 0.085, 0.00018, 0.0, rowsX.size(), peakOmega);
            }

            double[] beta = solveNonNegativeHuberIrls(rowsX, rowsY, 3);
            double r2 = computeRSquared(rowsX, rowsY, beta);
            return new CoastFitResult(beta[0], beta[1], beta[2], r2, rowsX.size(), peakOmega);
        }

        /**
         * Stage 2A: Sweeps transport delay {@code tau_eff in [0, 18] ms} and runs Huber-IRLS
         * integral-form regression predicting mechanical impulse {@code y = dOmega + c_drag}
         * from pure-CCM {@code u = 1.0} steps using Stage 1's known {@code (c0, c1, c2)}.
         *
         * <p>Putting mechanical impulse on the LHS avoids collinearity between {@code int(V dt)}
         * and {@code dt} at near-constant bus voltage, giving a condition number ~3 for
         * {@code (1/kA, kE/kA)}. When {@code currentSamples} are available, regressing
         * {@code V_bus - kE*omega = vBrush + R_eff * I} across the 1A..9A current sweep separates
         * {@code vBrush} and {@code R_eff} cleanly, followed by one refinement pass.
         */
        public static CcmFitResult fitCcmSteps(
                CoastFitResult coast,
                List<List<TimeSample>> stepTraces,
                List<TimeSample> currentSamples,
                double restVoc,
                double ticksPerRev
        ) {
            double radPerTick = TWO_PI / Math.max(1.0, ticksPerRev);
            double dtSum = 0.0;
            int dtCount = 0;
            double minBusV = restVoc;

            List<double[]> allT = new ArrayList<>();
            List<double[]> allTheta = new ArrayList<>();
            List<double[]> allOmega = new ArrayList<>();
            List<double[]> allCmdV = new ArrayList<>();

            for (List<TimeSample> trace : stepTraces) {
                if (trace == null || trace.size() < 30) continue;
                int n = trace.size();
                double[] t = new double[n];
                double[] theta = new double[n];
                double[] cmdV = new double[n];
                extractUnwrappedTimePos(trace, radPerTick, t, theta);
                for (int i = 0; i < n; i++) {
                    TimeSample s = trace.get(i);
                    cmdV[i] = s.powerCmd * s.busVoltage;
                    minBusV = Math.min(minBusV, s.busVoltage);
                    if (i > 0) {
                        double dt = t[i] - t[i - 1];
                        if (dt > 0.0005 && dt < 0.05) {
                            dtSum += dt;
                            dtCount++;
                        }
                    }
                }
                allT.add(t);
                allTheta.add(theta);
                allOmega.add(estimateZeroLagVelocity(t, theta, 0.045));
                allCmdV.add(cmdV);
            }

            double meanDt = (dtCount > 10) ? (dtSum / dtCount) : 0.005;

            // Two-pass fit: pass 0 uses nominal vBrush = 0.55 V -> identifies (kA, kE, tau),
            // separates (vBrush, R_eff) from currentSamples, then pass 1 refines (kA, kE, tau).
            double vBrush = 0.55;
            double rEff = NOMINAL_ARMATURE_OHM;
            double rBatt = 0.14;

            double bestTau = 0.006;
            double bestKA = 0.0165;
            double bestKE = 0.01858;
            double bestR2 = 0.0;
            int bestWinCount = 0;

            for (int pass = 0; pass < 2; pass++) {
                double bestRms = Double.POSITIVE_INFINITY;

                // Sweep candidate transport delays at 1 ms resolution across [0, 18] ms
                for (int tauMs = 0; tauMs <= 18; tauMs++) {
                    double tau = tauMs * 0.001;
                    double[] fit = fitCcmAtDelay(coast, allT, allTheta, allOmega, allCmdV, meanDt, tau, vBrush);
                    if (fit == null) continue;
                    if (fit[3] < bestRms) {
                        bestRms = fit[3];
                        bestTau = tau;
                        bestKA = fit[0];
                        bestKE = fit[1];
                        bestR2 = fit[2];
                        bestWinCount = (int) fit[4];
                    }
                }

                // Refine tau_eff at 0.25 ms resolution around bestTau
                double coarseTau = bestTau;
                for (int ds = -3; ds <= 3; ds++) {
                    double tau = Math.max(0.0, coarseTau + ds * 0.00025);
                    double[] fit = fitCcmAtDelay(coast, allT, allTheta, allOmega, allCmdV, meanDt, tau, vBrush);
                    if (fit == null) continue;
                    if (fit[3] < bestRms) {
                        bestRms = fit[3];
                        bestTau = tau;
                        bestKA = fit[0];
                        bestKE = fit[1];
                        bestR2 = fit[2];
                        bestWinCount = (int) fit[4];
                    }
                }

                // On pass 0, separate vBrush & R_eff from current sweep V_bus - kE*w = vBrush + R_eff*I
                if (pass == 0 && currentSamples != null && currentSamples.size() >= 8) {
                    int nc = currentSamples.size();
                    double[] tc = new double[nc];
                    double[] thc = new double[nc];
                    extractUnwrappedTimePos(currentSamples, radPerTick, tc, thc);
                    double[] wc = estimateZeroLagVelocity(tc, thc, 0.045);

                    List<double[]> viX = new ArrayList<>();
                    List<Double> viY = new ArrayList<>();
                    List<Double> rBattList = new ArrayList<>();

                    for (int i = 2; i < nc - 2; i++) {
                        TimeSample s = currentSamples.get(i);
                        minBusV = Math.min(minBusV, s.busVoltage);
                        if (!Double.isFinite(s.motorCurrentAmps) || s.motorCurrentAmps < 0.8) continue;
                        if (s.powerCmd < 0.9 || wc[i] < 15.0) continue;
                        double iMotor = s.motorCurrentAmps;
                        double vDrop = s.busVoltage - bestKE * wc[i];
                        if (vDrop > 0.5) {
                            viX.add(new double[]{1.0, iMotor});
                            viY.add(vDrop);
                        }
                        double sag = restVoc - s.busVoltage;
                        if (sag > 0.12 && iMotor > 1.5) {
                            rBattList.add(sag / (Math.abs(s.powerCmd) * iMotor));
                        }
                    }

                    if (viX.size() >= 5) {
                        double[] viBeta = solveHuberIrls(viX, viY, 2);
                        if (viBeta[1] >= 0.70 && viBeta[1] <= 2.60) {
                            rEff = viBeta[1];
                            vBrush = clamp(viBeta[0], 0.0, 2.0);
                        }
                    }
                    if (rBattList.size() >= 3) {
                        rBatt = clamp(median(rBattList), 0.03, 0.45);
                    }
                } else {
                    break;
                }
            }

            double peakSag = Math.max(0.0, restVoc - minBusV);
            return new CcmFitResult(
                    clamp(bestKA, 0.001, 0.5),
                    clamp(bestKE, 0.008, 0.045),
                    clamp(vBrush, 0.0, 2.0),
                    // REV Control Hub bulk + Lynx + armature delay is physically >= 3.5 ms
                    // (floor prevents random resting Hall-edge phase on heavy flywheels from yielding 1 ms)
                    clamp(bestTau, 0.0035, 0.020),
                    rEff, rBatt, peakSag, bestR2, meanDt, bestWinCount);
        }

        /** Returns {@code [kA, kE, rSquared, rmsResidual, windowCount]} for a candidate delay {@code tau}. */
        private static double[] fitCcmAtDelay(
                CoastFitResult coast,
                List<double[]> allT,
                List<double[]> allTheta,
                List<double[]> allOmega,
                List<double[]> allCmdV,
                double meanDt,
                double tau,
                double vBrush
        ) {
            List<double[]> rowsX = new ArrayList<>();
            List<Double> rowsY = new ArrayList<>();

            for (int tr = 0; tr < allT.size(); tr++) {
                double[] t = allT.get(tr);
                double[] theta = allTheta.get(tr);
                double[] omega = allOmega.get(tr);
                double[] cmdV = allCmdV.get(tr);
                int n = t.length;

                int onset = -1;
                for (int i = 0; i < n; i++) {
                    if (cmdV[i] > 4.0) {
                        onset = i;
                        break;
                    }
                }
                if (onset < 0) continue;

                int winSamples = Math.max(8, (int) Math.round(0.15 / meanDt));
                int stride = Math.max(2, winSamples / 5);
                int marginEnd = Math.max(5, (int) Math.round(0.05 / meanDt));

                // Start slightly before onset so the step-entry window cleanly identifies tau_eff
                int startIdx = Math.max(0, onset - Math.max(1, (int) Math.round(0.01 / meanDt)));
                for (int a = startIdx; a + winSamples < n - marginEnd; a += stride) {
                    int b = a + winSamples;
                    if (omega[b] < 25.0) continue;

                    double activeDt = computeActiveDuration(t, cmdV, a, b, tau);
                    if (activeDt < 0.04) continue;

                    double intV = integrateShifted(t, cmdV, a, b, tau);
                    double intVNet = intV - vBrush * activeDt;
                    double dTheta = theta[b] - theta[a];
                    double dOmega = omega[b] - omega[a];
                    double intW2 = integrateSquared(t, omega, a, b);

                    // LHS = total mechanical impulse (rad/s); RHS = (1/kA)*intVNet + (-kE/kA)*dTheta
                    double y = dOmega + coast.c0RadS2 * activeDt
                            + coast.c1PerSec * dTheta + coast.c2PerRad * intW2;
                    rowsX.add(new double[]{intVNet, -dTheta});
                    rowsY.add(y);
                }
            }

            if (rowsX.size() < 6) return null;
            double[] beta = solveHuberIrls(rowsX, rowsY, 2);
            if (beta[0] <= 1.0 || beta[1] <= 0.1) return null;

            double kA = 1.0 / beta[0];
            double kE = beta[1] / beta[0];
            if (kA < 0.001 || kA > 0.5 || kE < 0.006 || kE > 0.055) return null;

            double r2 = computeRSquared(rowsX, rowsY, beta);
            double rms = computeRmsResidual(rowsX, rowsY, beta);
            return new double[]{kA, kE, r2, rms, rowsX.size()};
        }

        /**
         * Stage 2B: Characterizes reverse plugging ({@code u < 0}) diode drop
         * {@code V_D_rev} and verifies braking inertia consistency (belt-slip check).
         */
        public static BrakeFitResult fitActiveBraking(
                CoastFitResult coast, CcmFitResult ccm, List<List<TimeSample>> brakeTraces, double ticksPerRev
        ) {
            double radPerTick = TWO_PI / Math.max(1.0, ticksPerRev);
            List<Double> vdRevSamples = new ArrayList<>();
            List<Double> kaRatioSamples = new ArrayList<>();
            double peakBrakeAmps = 0.0;

            for (List<TimeSample> trace : brakeTraces) {
                if (trace == null || trace.size() < 16) continue;
                int n = trace.size();
                double[] t = new double[n];
                double[] theta = new double[n];
                extractUnwrappedTimePos(trace, radPerTick, t, theta);
                double[] omega = estimateZeroLagVelocity(t, theta, 0.024);

                double dtEst = Math.max(0.002, (t[n - 1] - t[0]) / Math.max(1, n - 1));
                int win = Math.max(4, (int) Math.round(0.055 / dtEst));
                int margin = Math.max(3, (int) Math.round(0.025 / dtEst));

                for (int a = margin; a + win < n - margin; a += Math.max(2, win / 3)) {
                    int b = a + win;
                    double uA = trace.get(a).powerCmd;
                    double uB = trace.get(b).powerCmd;
                    if (uA >= -0.01 || uB >= -0.01) continue;
                    if (omega[b] < 40.0) continue;

                    double dtWin = t[b] - t[a];
                    double dTheta = theta[b] - theta[a];
                    double dOmega = omega[b] - omega[a];
                    double intW2 = integrateSquared(t, omega, a, b);

                    double uMean = 0.0;
                    double vBusMean = 0.0;
                    for (int k = a; k <= b; k++) {
                        uMean += trace.get(k).powerCmd;
                        vBusMean += trace.get(k).busVoltage;
                    }
                    uMean /= (b - a + 1);
                    vBusMean /= (b - a + 1);

                    // Implied effective voltage from measured deceleration
                    double impliedVeff = (ccm.kA * (dOmega + coast.c0RadS2 * dtWin
                            + coast.c1PerSec * dTheta + coast.c2PerRad * intW2)
                            + ccm.kE * dTheta + ccm.vBrush * dtWin) / dtWin;

                    double denom = 1.0 + uMean;
                    if (denom > 0.15) {
                        double vdRev = (impliedVeff - uMean * vBusMean) / denom;
                        vdRevSamples.add(clamp(vdRev, 0.0, 3.5));
                    }

                    double wMid = 0.5 * (omega[a] + omega[b]);
                    double eMid = ccm.kE * wMid + ccm.vBrush;
                    peakBrakeAmps = Math.max(peakBrakeAmps, Math.abs((impliedVeff - eMid) / Math.max(0.2, ccm.rEffOhms)));

                    // Predicted deceleration assuming nominal Vd_rev = 0.9 V
                    double predVeff = uMean * vBusMean + (1.0 + uMean) * 0.90;
                    double predDrop = (eMid - predVeff + ccm.kA * (coast.c0RadS2 + coast.c1PerSec * wMid
                            + coast.c2PerRad * wMid * wMid)) * dtWin / ccm.kA;
                    double measDrop = -dOmega;
                    if (predDrop > 5.0 && measDrop > 2.0) {
                        kaRatioSamples.add(predDrop / measDrop);
                    }
                }
            }

            if (vdRevSamples.isEmpty()) {
                return BrakeFitResult.untested();
            }
            double vdRev = clamp(median(vdRevSamples), 0.0, 3.0);
            double kaRatio = kaRatioSamples.isEmpty() ? 1.0 : median(kaRatioSamples);
            boolean slipWarn = (kaRatio < 0.72 || kaRatio > 1.38);
            return new BrakeFitResult(true, vdRev, kaRatio, peakBrakeAmps, slipWarn);
        }

        /**
         * Stage 3A: Identifies VNH5050 CCM/DCM parameters {@code (gamma, V_D)} (comparing slow-decay,
         * fast-decay, and pure linear CCM), separates {@code (sigma_t_bulk, sigma_Hall)} from
         * steady-state detrended position variance vs. {@code omega^2}, and scans Goertzel harmonics.
         */
        public static DcmNoiseResult fitDcmAndNoise(
                CoastFitResult coast, CcmFitResult ccm, List<List<TimeSample>> plateauTraces, double ticksPerRev
        ) {
            double radPerTick = TWO_PI / Math.max(1.0, ticksPerRev);
            double quantVar = (radPerTick * radPerTick) / 12.0;

            ExtakeController.Params baseParams = new ExtakeController.Params();
            baseParams.ticksPerRev = ticksPerRev;
            baseParams.coastC0RadS2 = coast.c0RadS2;
            baseParams.coastC1PerSec = coast.c1PerSec;
            baseParams.coastC2PerRad = coast.c2PerRad;
            baseParams.kAVoltsPerRadS2 = ccm.kA;
            baseParams.kEVoltsPerRadS = ccm.kE;
            baseParams.vBrushVolts = ccm.vBrush;

            List<PlateauSample> plateaus = new ArrayList<>();
            double max1x = 0.0;
            double max7x = 0.0;
            double peakResHz = 0.0;
            double peakResRad = 0.0;

            for (List<TimeSample> trace : plateauTraces) {
                if (trace == null || trace.size() < 40) continue;
                int n = trace.size();
                double[] t = new double[n];
                double[] theta = new double[n];
                extractUnwrappedTimePos(trace, radPerTick, t, theta);

                // Analyze settled second half of the plateau
                double tEnd = t[n - 1];
                int start = n / 2;
                for (int i = 0; i < n; i++) {
                    if (t[i] >= tEnd - 0.80) {
                        start = i;
                        break;
                    }
                }
                int m = n - start;
                if (m < 25) continue;

                double duty = trace.get(n - 1).powerCmd;
                double vSum = 0.0;
                double curAmps = trace.get(n - 1).motorCurrentAmps;
                for (int i = start; i < n; i++) {
                    vSum += trace.get(i).busVoltage;
                }
                double meanV = vSum / m;

                // Quadratic detrend theta(t) = a0 + a1*dt + a2*dt^2 on the settled window so tiny
                // battery-droop or asymptotic settling curvature never inflates sensor noise variance.
                double t0 = t[start];
                double s0 = m, s1 = 0.0, s2 = 0.0, s3 = 0.0, s4 = 0.0;
                double y0 = 0.0, y1 = 0.0, y2 = 0.0;
                for (int i = start; i < n; i++) {
                    double dt = t[i] - t0;
                    double dt2 = dt * dt;
                    double y = theta[i] - theta[start];
                    s1 += dt;
                    s2 += dt2;
                    s3 += dt2 * dt;
                    s4 += dt2 * dt2;
                    y0 += y;
                    y1 += y * dt;
                    y2 += y * dt2;
                }
                double[] poly = solveLinearSystem(
                        new double[][]{{s0, s1, s2}, {s1, s2, s3}, {s2, s3, s4}},
                        new double[]{y0, y1, y2});
                if (poly == null) continue;
                double tMid = 0.5 * (t[n - 1] - t0);
                double meanOmega = poly[1] + 2.0 * poly[2] * tMid;
                double meanAccel = 2.0 * poly[2];
                if (meanOmega < 15.0) continue;

                double[] resid = new double[m];
                double rSqSum = 0.0;
                for (int i = 0; i < m; i++) {
                    double dt = t[start + i] - t0;
                    double fitY = poly[0] + poly[1] * dt + poly[2] * dt * dt;
                    resid[i] = (theta[start + i] - theta[start]) - fitY;
                    rSqSum += resid[i] * resid[i];
                }
                double residVar = rSqSum / Math.max(1, m - 3);

                double fs = (m - 1) / Math.max(0.05, t[n - 1] - t[start]);
                double f1x = meanOmega / TWO_PI;
                double f7x = 7.0 * f1x;
                double g1x = (f1x < 0.45 * fs) ? goertzelAmp(resid, fs, f1x) : 0.0;
                double g7x = (f7x < 0.45 * fs) ? goertzelAmp(resid, fs, f7x) : 0.0;

                double pHz = 0.0;
                double pAmp = 0.0;
                double maxScanHz = Math.min(95.0, 0.44 * fs);
                for (double f = 15.0; f <= maxScanHz; f += 2.5) {
                    // Exclude narrow neighborhood of 1x shaft speed when scanning torsional modes
                    if (Math.abs(f - f1x) < 4.0) continue;
                    double amp = goertzelAmp(resid, fs, f);
                    if (amp > pAmp) {
                        pAmp = amp;
                        pHz = f;
                    }
                }

                max1x = Math.max(max1x, g1x);
                max7x = Math.max(max7x, g7x);
                if (pAmp > peakResRad) {
                    peakResRad = pAmp;
                    peakResHz = pHz;
                }

                plateaus.add(new PlateauSample(duty, meanV, meanOmega, meanAccel,
                        curAmps, residVar, g1x, g7x, pHz, pAmp));
            }

            if (plateaus.size() < 3) {
                return new DcmNoiseResult(0.12, 0.70, false, 0.0, 0.0,
                        0.00045, 0.035, max1x, max7x, peakResHz, peakResRad, plateaus);
            }

            // 1. Evaluate linear CCM baseline RMS (both duty and voltage, compensating any
            //    residual slow DCM settling acceleration via +kA * meanAccelRadS2)
            double linDutySq = 0.0;
            double linVoltSq = 0.0;
            for (PlateauSample pl : plateaus) {
                double vTarget = ExtakeController.steadyStateVoltage(pl.meanOmegaRadS, baseParams)
                        + baseParams.kAVoltsPerRadS2 * pl.meanAccelRadS2;
                double uLin = clamp(vTarget / Math.max(4.0, pl.meanBusVoltage), 0.0, 1.0);
                double dErr = uLin - pl.duty;
                linDutySq += dErr * dErr;
                double vErr = pl.duty * pl.meanBusVoltage - vTarget;
                linVoltSq += vErr * vErr;
            }
            double linearDutyRms = Math.sqrt(linDutySq / plateaus.size());
            double linearRms = Math.sqrt(linVoltSq / plateaus.size());

            // 2. Grid + coordinate refinement over (gamma, V_D) minimizing inverse duty RMS
            //    (weights deep-DCM and CCM equally in the controller's actual PWM domain!)
            double bestDutyRms = linearDutyRms;
            double bestVoltRms = linearRms;
            double bestGamma = 0.0; // <= 0 means linear CCM
            double bestVd = 0.70;
            boolean bestFast = false;

            for (int modeIdx = 0; modeIdx < 2; modeIdx++) {
                boolean fast = (modeIdx == 1);
                double localBestDutyRms = Double.POSITIVE_INFINITY;
                double localGamma = 0.12;
                double localVd = 0.70;

                // Coarse log-grid over gamma in [0.004, 4.0], physical MOSFET body diode V_D in [0.45, 1.25] V
                for (int gi = 0; gi <= 36; gi++) {
                    double gamma = 0.004 * Math.pow(1000.0, gi / 36.0);
                    for (int vi = 0; vi <= 16; vi++) {
                        double vd = 0.45 + vi * 0.05;
                        double dRms = evaluateDcmPlateauDutyRms(plateaus, baseParams, gamma, vd, fast);
                        if (dRms < localBestDutyRms) {
                            localBestDutyRms = dRms;
                            localGamma = gamma;
                            localVd = vd;
                        }
                    }
                }

                // Local coordinate refinement around best coarse point
                double gStep = localGamma * 0.25;
                double vStep = 0.04;
                for (int iter = 0; iter < 8; iter++) {
                    for (int sg : new int[]{-1, 0, 1}) {
                        for (int sv : new int[]{-1, 0, 1}) {
                            double gCand = clamp(localGamma + sg * gStep, 0.002, 8.0);
                            double vCand = clamp(localVd + sv * vStep, 0.40, 1.35);
                            double dRms = evaluateDcmPlateauDutyRms(plateaus, baseParams, gCand, vCand, fast);
                            if (dRms < localBestDutyRms) {
                                localBestDutyRms = dRms;
                                localGamma = gCand;
                                localVd = vCand;
                            }
                        }
                    }
                    gStep *= 0.55;
                    vStep *= 0.55;
                }

                // Only adopt DCM model if linear CCM has non-negligible error (> 0.15 V / > 0.012 duty)
                // AND DCM slashes duty RMS by >= 20% (prevents fitting DCM to millivolt noise).
                double localVoltRms = evaluateDcmPlateauVoltRms(plateaus, baseParams, localGamma, localVd, fast);
                if (linearRms > 0.15 && linearDutyRms > 0.012
                        && localBestDutyRms < bestDutyRms && localBestDutyRms < 0.80 * linearDutyRms) {
                    bestDutyRms = localBestDutyRms;
                    bestVoltRms = localVoltRms;
                    bestGamma = localGamma;
                    bestVd = localVd;
                    bestFast = fast;
                }
            }

            // 3. Separate bulk-read timestamp jitter sigma_t and Hall noise sigma_Hall from:
            //    residVar - quantVar = sigma_Hall^2 + (1e3 * sigma_t)^2 * (omega / 1e3)^2
            //    (scaling omega to krad/s keeps X^T*X condition number ~5 instead of 10^11!)
            List<double[]> nX = new ArrayList<>();
            List<Double> nY = new ArrayList<>();
            for (PlateauSample pl : plateaus) {
                double excess = Math.max(0.0, pl.posResidualVarRad2 - quantVar);
                double wKilo = pl.meanOmegaRadS * 1e-3;
                nX.add(new double[]{1.0, wKilo * wKilo});
                nY.add(excess);
            }
            double[] nBeta = solveNonNegativeHuberIrls(nX, nY, 2);
            // Include measured 1x/7x periodic shaft & Hall magnet harmonics so R_theta reflects
            // total steady-state angle variance (preventing underestimated NIS variance).
            double harmonicRmsRad = Math.hypot(max1x, max7x) / Math.sqrt(2.0);
            double hallNoiseRad = clamp(
                    Math.max(Math.sqrt(Math.max(0.0, nBeta[0])), harmonicRmsRad), 0.005, 0.15);
            double bulkJitterSec = clamp(Math.sqrt(Math.max(0.0, nBeta[1])) * 1e-3, 0.0001, 0.003);

            return new DcmNoiseResult(bestGamma, bestVd, bestFast, bestVoltRms, linearRms,
                    bulkJitterSec, hallNoiseRad, max1x, max7x, peakResHz, peakResRad, plateaus);
        }

        private static double evaluateDcmPlateauDutyRms(
                List<PlateauSample> plateaus, ExtakeController.Params base,
                double gamma, double vd, boolean fastDecay
        ) {
            base.dcmGamma = gamma;
            base.diodeDropVolts = vd;
            base.dcmFastDecay = fastDecay;
            double sq = 0.0;
            for (PlateauSample pl : plateaus) {
                double vTarget = ExtakeController.steadyStateVoltage(pl.meanOmegaRadS, base)
                        + base.kAVoltsPerRadS2 * pl.meanAccelRadS2;
                double uPred = ExtakeController.voltageToPower(
                        vTarget, pl.meanOmegaRadS, pl.meanBusVoltage, false, base);
                double err = uPred - pl.duty;
                sq += err * err;
            }
            // Gentle physical prior toward silicon MOSFET body-diode drop (~0.72 V) breaks the
            // flat (gamma, V_D) ridge when all steady-state flywheel plateaus lie inside DCM.
            double vdReg = 0.015 * (vd - 0.72);
            return Math.sqrt(sq / plateaus.size() + vdReg * vdReg);
        }

        private static double evaluateDcmPlateauVoltRms(
                List<PlateauSample> plateaus, ExtakeController.Params base,
                double gamma, double vd, boolean fastDecay
        ) {
            base.dcmGamma = gamma;
            base.diodeDropVolts = vd;
            base.dcmFastDecay = fastDecay;
            double sq = 0.0;
            for (PlateauSample pl : plateaus) {
                double vTarget = ExtakeController.steadyStateVoltage(pl.meanOmegaRadS, base)
                        + base.kAVoltsPerRadS2 * pl.meanAccelRadS2;
                double vPred = ExtakeController.powerToEffectiveVoltage(
                        pl.duty, pl.meanOmegaRadS, pl.meanBusVoltage, base);
                double err = vPred - vTarget;
                sq += err * err;
            }
            return Math.sqrt(sq / plateaus.size());
        }

        /**
         * Stage 4: Synthesizes closed-form optimal {@link ExtakeController.Params} directly from
         * identified plant, CCM/DCM, timing, and noise measurements.
         */
        public static CalibrationResult synthesizeCalibration(
                Stage0Result stage0,
                CoastFitResult coast,
                CcmFitResult ccm,
                BrakeFitResult brake,
                DcmNoiseResult dcmNoise,
                TurretCouplingResult turretCoupling,
                double maxBrakeCurrentAmps
        ) {
            ExtakeController.Params p = new ExtakeController.Params();
            p.ticksPerRev = TICKS_PER_REV;

            p.coastC0RadS2 = coast.c0RadS2;
            p.coastC1PerSec = coast.c1PerSec;
            p.coastC2PerRad = coast.c2PerRad;

            p.kAVoltsPerRadS2 = ccm.kA;
            p.kEVoltsPerRadS = ccm.kE;
            p.vBrushVolts = ccm.vBrush;
            p.armatureResistanceOhms = ccm.rEffOhms;
            p.batteryResistanceOhms = ccm.rBattOhms;

            p.dcmGamma = dcmNoise.dcmGamma;
            p.diodeDropVolts = dcmNoise.diodeDropVolts;
            p.dcmFastDecay = dcmNoise.fastDecay;
            p.reverseBrakeDiodeDropVolts = brake.tested ? brake.reverseDiodeDropVolts : 0.90;

            p.transportDelaySec = ccm.tauEffSec;
            p.nominalVoltage = clamp(stage0.restVocVolts, 11.5, 13.5);
            p.maxAccelCurrentAmps = 14.0;
            p.maxBrakeCurrentAmps = (maxBrakeCurrentAmps <= 0.0) ? 0.0 : clamp(maxBrakeCurrentAmps, 6.0, 14.0);

            p.bulkTimestampJitterSec = dcmNoise.bulkJitterSec;
            p.hallNoiseRad = dcmNoise.hallNoiseRad;
            p.turretDeltaDragPerRadS = turretCoupling.enabled ? turretCoupling.deltaDragPerRadS : 0.0;

            // Size EKF covariances relative to empirical noise & actual reachable speed range
            double dtNom = clamp(ccm.meanDtSec, 0.002, 0.015);
            double wMaxEst = ExtakeController.estimateMaxSpeedRadPerSec(p.nominalVoltage, p);
            double wNom = clamp(0.65 * wMaxEst, 140.0, 420.0);
            double radPerTick = TWO_PI / TICKS_PER_REV;
            double rNom = (radPerTick * radPerTick) / 12.0
                    + Math.pow(wNom * p.bulkTimestampJitterSec, 2)
                    + p.hallNoiseRad * p.hallNoiseRad;

            // Exact continuous-time measurement spectral density S_theta = R_theta * dt (rad^2 * s).
            // Optimal 2nd/3rd-order Kalman scaling: q_vel = S_theta * omega_o^4 (rad^2/s^3),
            // q_dist = S_theta * omega_d^6 (rad^2/s^5) with omega_d = 0.48 * omega_o.
            double sTheta = rNom * dtNom;
            double omegaObs = clamp(Math.min(26.0, 0.20 / Math.max(0.004, ccm.tauEffSec)), 14.0, 26.0);
            double omegaDist = 0.48 * omegaObs;
            p.qVelQuietRadS2PerS = clamp(sTheta * Math.pow(omegaObs, 4), 25.0, 220.0);
            p.qDistQuietRadS4PerS = clamp(sTheta * Math.pow(omegaDist, 6), 120.0, 1200.0);
            // Physically bounded impact tracking bandwidth (~65-75 rad/s -> ~15 ms ball snap)
            // instead of differentiating raw 28-CPR ticks at Nyquist!
            double omegaImp = clamp(Math.min(75.0, 0.65 / Math.max(0.004, ccm.tauEffSec)), 50.0, 75.0);
            p.qVelImpactRadS2PerS = clamp(sTheta * Math.pow(omegaImp, 4), 1500.0, 6000.0);

            // Simulate steady-state EKF velocity std dev sigma_w at wNom
            double sigmaW = computeSteadyStateEkfVelStd(p, wNom, dtNom);

            // Size Scalar-DARE LQR r_u so:
            //   1) Closed-loop hold bandwidth stays safely below delay & belt-torsion ceilings
            //   2) Voltage ripple fits comfortably inside BOTH bottom drag margin and top bus headroom
            //   3) Actual PWM duty ripple (via local du/dV across DCM/CCM) stays quiet (sigma_u <= 0.032)
            double alphaNom = (p.kEVoltsPerRadS / p.kAVoltsPerRadS2)
                    + p.coastC1PerSec + 2.0 * p.coastC2PerRad * wNom;
            double aNom = Math.exp(-alphaNom * dtNom);
            double bNom = ExtakeController.computeQ1(dtNom, alphaNom) / p.kAVoltsPerRadS2;

            double maxHoldBw = Math.min(8.5, 0.15 / Math.max(0.004, p.transportDelaySec));
            if (dcmNoise.peakResonanceRad > 0.025 && dcmNoise.peakResonanceHz > 12.0) {
                maxHoldBw = Math.min(maxHoldBw, (TWO_PI * dcmNoise.peakResonanceHz) / 6.0);
            }
            double kMaxBw = Math.max(0.01, (aNom - Math.exp(-maxHoldBw * dtNom)) / Math.max(1e-9, bNom));
            double vSsNom = ExtakeController.steadyStateVoltage(wNom, p);
            double dragHeadroom = Math.max(0.4, vSsNom - ExtakeController.coastEffectiveVoltage(wNom, p));
            double topHeadroom = Math.max(0.6, p.nominalVoltage - vSsNom);
            double minMargin = Math.min(dragHeadroom, topHeadroom);
            double kMaxVoltRipple = (0.35 * minMargin) / Math.max(0.5, 3.0 * sigmaW);

            // Local PWM sensitivity du/dV at operating point (captures DCM slope amplification!)
            double uPlus = ExtakeController.voltageToPower(vSsNom + 0.25, wNom, p.nominalVoltage, false, p);
            double uMinus = ExtakeController.voltageToPower(
                    Math.max(ExtakeController.coastEffectiveVoltage(wNom, p) + 0.05, vSsNom - 0.25),
                    wNom, p.nominalVoltage, false, p);
            double duDv = Math.max(1.0 / p.nominalVoltage, Math.abs(uPlus - uMinus) / 0.50);
            double kMaxDutyRipple = 0.032 / Math.max(1e-4, sigmaW * duDv);

            double kMaxInertia = clamp(12.0 * p.kAVoltsPerRadS2, 0.12, 0.65);
            double targetK = clamp(Math.min(kMaxBw, Math.min(kMaxVoltRipple, kMaxDutyRipple)), 0.015, kMaxInertia);

            // Solve inverse DARE for r_u (with q_e = 1.0) matching targetK
            p.lqrQe = 1.0;
            p.lqrRu = solveRuForTargetGain(aNom, bNom, targetK);

            // Ground hysteretic mode thresholds in exact sigma_w & minimum reverse-brake step
            double minRevDrop = Math.max(0.0,
                    (ExtakeController.coastEffectiveVoltage(wNom, p) - p.reverseBrakeDiodeDropVolts)
                            * (dtNom / p.kAVoltsPerRadS2));

            p.landingPole = 0.18;
            p.overshootGuardRadS = clamp(0.85 * sigmaW, 0.8, 3.5);
            p.holdEnterTolRadS = clamp(2.2 * sigmaW, 3.0, 6.5);
            p.holdExitTolRadS = Math.max(3.5 * p.holdEnterTolRadS, 14.0);
            p.brakeEngageTolRadS = clamp(Math.max(1.5 * p.holdExitTolRadS, 1.5 * minRevDrop), 14.0, 30.0);
            p.brakeReleaseTolRadS = clamp(0.35 * p.brakeEngageTolRadS, 3.0, 9.0);

            p.readyVelTolRadS = clamp(2.8 * sigmaW, 3.5, 9.0);
            p.readyAccelTolRadS2 = 160.0;
            p.readyDwellSec = 0.020;

            return new CalibrationResult(stage0, coast, ccm, brake, dcmNoise, turretCoupling, p);
        }

        private static double computeSteadyStateEkfVelStd(ExtakeController.Params p, double wNom, double dt) {
            double alpha = (p.kEVoltsPerRadS / p.kAVoltsPerRadS2)
                    + p.coastC1PerSec + 2.0 * p.coastC2PerRad * wNom;
            double e = Math.exp(-alpha * dt);
            double q1 = ExtakeController.computeQ1(dt, alpha);
            double q2 = ExtakeController.computeQ2(dt, alpha);
            double radPerTick = TWO_PI / Math.max(1.0, p.ticksPerRev);
            double rTheta = (radPerTick * radPerTick) / 12.0
                    + Math.pow(wNom * p.bulkTimestampJitterSec, 2)
                    + p.hallNoiseRad * p.hallNoiseRad;

            double p00 = 0.05, p01 = 0.0, p02 = 0.0, p11 = 400.0, p12 = 0.0, p22 = 4000.0;
            double qDt = p.qVelQuietRadS2PerS * dt;
            double q00 = (qDt * dt * dt) / 3.0;
            double q01 = 0.5 * qDt * dt;
            double q11 = qDt;
            double q22 = p.qDistQuietRadS4PerS * dt;

            for (int iter = 0; iter < 300; iter++) {
                double t00 = p00 + q1 * p01 - q2 * p02;
                double t01 = p01 + q1 * p11 - q2 * p12;
                double t02 = p02 + q1 * p12 - q2 * p22;
                double t11 = e * p11 - q1 * p12;
                double t12 = e * p12 - q1 * p22;

                double pm00 = t00 + q1 * t01 - q2 * t02 + q00;
                double pm01 = e * t01 - q1 * t02 + q01;
                double pm02 = t02;
                double pm11 = e * t11 - q1 * t12 + q11;
                double pm12 = t12;
                double pm22 = p22 + q22;

                double s = Math.max(1e-12, pm00 + rTheta);
                double k0 = pm00 / s;
                double k1 = pm01 / s;
                double k2 = pm02 / s;

                double m0 = 1.0 - k0;
                double a00 = m0 * pm00, a01 = m0 * pm01, a02 = m0 * pm02;
                double a10 = pm01 - k1 * pm00, a11 = pm11 - k1 * pm01, a12 = pm12 - k1 * pm02;
                double a20 = pm02 - k2 * pm00, a22 = pm22 - k2 * pm02;

                p00 = Math.max(1e-10, a00 * m0 + rTheta * k0 * k0);
                p01 = -a00 * k1 + a01 + rTheta * k0 * k1;
                p02 = -a00 * k2 + a02 + rTheta * k0 * k2;
                p11 = Math.max(1e-6, -a10 * k1 + a11 + rTheta * k1 * k1);
                p12 = -a10 * k2 + a12 + rTheta * k1 * k2;
                p22 = Math.max(1e-4, -a20 * k2 + a22 + rTheta * k2 * k2);
            }
            return Math.sqrt(Math.max(1e-6, p11));
        }

        private static double solveRuForTargetGain(double a, double b, double targetK) {
            // Bisection on log(r_u) over [1e-2, 1e6] so computeScalarDareGain(a, b, 1, rU) == targetK
            double lo = -2.0;
            double hi = 6.0;
            for (int i = 0; i < 32; i++) {
                double mid = 0.5 * (lo + hi);
                double k = ExtakeController.computeScalarDareGain(a, b, 1.0, Math.pow(10.0, mid));
                if (k > targetK) {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            return Math.pow(10.0, 0.5 * (lo + hi));
        }

        public static VerifySummary summarizeVerify(
                List<StepVerifyMetric> steps, boolean idleCoastOk, double busV
        ) {
            return new VerifySummary(steps, idleCoastOk, busV, 0.0);
        }

        public static VerifySummary summarizeVerify(
                List<StepVerifyMetric> steps, boolean idleCoastOk, double busV, double maxAchTicksS
        ) {
            return new VerifySummary(steps, idleCoastOk, busV, maxAchTicksS);
        }

        /** Formats a ready-to-paste {@code Configuration.java} constants block + diagnostic summary. */
        public static String formatConfigurationSnippet(
                CalibrationResult res, VerifySummary verify, ShotTuneResult shot
        ) {
            ExtakeController.Params p = res.params;
            StringBuilder sb = new StringBuilder(1400);
            sb.append("// === CalibrateExtakeController Summary ===\n");
            sb.append(String.format(Locale.US,
                    "// Coast R^2=%.4f (n=%d) | CCM R^2=%.4f (n=%d) | DCM RMS=%.3fV (Linear=%.3fV)\n",
                    res.coast.rSquared, res.coast.windowCount,
                    res.ccm.rSquared, res.ccm.windowCount,
                    res.dcmNoise.modelRmsVolts, res.dcmNoise.linearRmsVolts));
            sb.append(String.format(Locale.US,
                    "// Brake: tested=%s VdRev=%.2fV kARatio=%.2f slipWarn=%s | ResPk=%.3frad @ %.1fHz\n",
                    res.brake.tested, res.brake.reverseDiodeDropVolts, res.brake.brakeKaRatio,
                    res.brake.beltSlipWarning, res.dcmNoise.peakResonanceRad, res.dcmNoise.peakResonanceHz));
            if (verify != null) {
                if (verify.maxAchievableTicksPerSec > 0.0) {
                    sb.append(String.format(Locale.US,
                            "// Max u=1.0 Speed @ %.2fV: %.0f ticks/s (recommended target <= %.0f ticks/s)\n",
                            verify.verifyBusVoltage, verify.maxAchievableTicksPerSec,
                            0.82 * verify.maxAchievableTicksPerSec));
                }
                for (StepVerifyMetric m : verify.steps) {
                    sb.append(String.format(Locale.US,
                            "// Verify [%s]: rise=%.0fms (T*=%.0fms, %.1f%%) os=%.1f t/s holdRMS=%.1f t/s uStd=%.3f\n",
                            m.label, m.riseTimeSec * 1000.0, m.pontryaginMinSec * 1000.0,
                            m.speedEfficiencyPct, m.overshootTicksS, m.holdRmsTicksS, m.holdPowerStd));
                }
                sb.append(String.format(Locale.US, "// Idle FLOAT zero-power verified=%s\n",
                        verify.idleCoastZeroPowerOk));
            }
            if (shot != null && shot.enabled) {
                sb.append(String.format(Locale.US,
                        "// Shots (%d): drop=%.0f t/s feed=%.0fms(+-%.0fms) rec=%.0fms maxPostOS=%.0f t/s consistent=%s\n",
                        shot.shotCount, shot.meanDropTicksS, shot.meanFeedDelaySec * 1000.0,
                        shot.feedDelayStdSec * 1000.0, shot.meanRecoverySec * 1000.0,
                        shot.maxPostShotOvershootTicksS, shot.feedTimingConsistent));
                if (shot.verifyShotCount > 0) {
                    sb.append(String.format(Locale.US,
                            "// Shots Verify (%d): rec=%.0fms (vs %.0fms baseline) maxPostOS=%.0f t/s\n",
                            shot.verifyShotCount, shot.verifyRecoverySec * 1000.0,
                            shot.meanRecoverySec * 1000.0, shot.verifyMaxOvershootTicksS));
                }
            }
            sb.append("// Paste into Configuration.java:\n");
            sb.append(String.format(Locale.US, "public static double EXTAKE_COAST_C0_RAD_S2 = %.4f;\n", p.coastC0RadS2));
            sb.append(String.format(Locale.US, "public static double EXTAKE_COAST_C1_PER_SEC = %.5f;\n", p.coastC1PerSec));
            sb.append(String.format(Locale.US, "public static double EXTAKE_COAST_C2_PER_RAD = %.7f;\n", p.coastC2PerRad));
            sb.append(String.format(Locale.US, "public static double EXTAKE_KA_V_PER_RAD_S2 = %.6f;\n", p.kAVoltsPerRadS2));
            sb.append(String.format(Locale.US, "public static double EXTAKE_KE_V_PER_RAD_S = %.6f;\n", p.kEVoltsPerRadS));
            sb.append(String.format(Locale.US, "public static double EXTAKE_VBRUSH_V = %.4f;\n", p.vBrushVolts));
            sb.append(String.format(Locale.US, "public static double EXTAKE_ARMATURE_OHM = %.4f;\n", p.armatureResistanceOhms));
            sb.append(String.format(Locale.US, "public static double EXTAKE_BATTERY_OHM = %.4f;\n", p.batteryResistanceOhms));
            sb.append(String.format(Locale.US, "public static double EXTAKE_DCM_GAMMA = %.5f;\n", p.dcmGamma));
            sb.append(String.format(Locale.US, "public static double EXTAKE_DIODE_DROP_V = %.4f;\n", p.diodeDropVolts));
            sb.append(String.format(Locale.US, "public static boolean EXTAKE_DCM_FAST_DECAY = %s;\n", p.dcmFastDecay));
            sb.append(String.format(Locale.US, "public static double EXTAKE_REV_BRAKE_DIODE_V = %.4f;\n", p.reverseBrakeDiodeDropVolts));
            sb.append(String.format(Locale.US, "public static double EXTAKE_TRANSPORT_DELAY_SEC = %.5f;\n", p.transportDelaySec));
            sb.append(String.format(Locale.US, "public static double EXTAKE_MAX_ACCEL_CURRENT_A = %.2f;\n", p.maxAccelCurrentAmps));
            sb.append(String.format(Locale.US, "public static double EXTAKE_MAX_BRAKE_CURRENT_A = %.2f;\n", p.maxBrakeCurrentAmps));
            sb.append(String.format(Locale.US, "public static double EXTAKE_BULK_JITTER_SEC = %.6f;\n", p.bulkTimestampJitterSec));
            sb.append(String.format(Locale.US, "public static double EXTAKE_HALL_NOISE_RAD = %.5f;\n", p.hallNoiseRad));
            sb.append(String.format(Locale.US, "public static double EXTAKE_Q_VEL_QUIET = %.2f;\n", p.qVelQuietRadS2PerS));
            sb.append(String.format(Locale.US, "public static double EXTAKE_Q_DIST_QUIET = %.2f;\n", p.qDistQuietRadS4PerS));
            sb.append(String.format(Locale.US, "public static double EXTAKE_Q_VEL_IMPACT = %.1f;\n", p.qVelImpactRadS2PerS));
            sb.append(String.format(Locale.US, "public static double EXTAKE_LQR_QE = %.3f;\n", p.lqrQe));
            sb.append(String.format(Locale.US, "public static double EXTAKE_LQR_RU = %.3f;\n", p.lqrRu));
            sb.append(String.format(Locale.US, "public static double EXTAKE_LANDING_POLE = %.3f;\n", p.landingPole));
            sb.append(String.format(Locale.US, "public static double EXTAKE_OVERSHOOT_GUARD_RAD_S = %.3f;\n", p.overshootGuardRadS));
            sb.append(String.format(Locale.US, "public static double EXTAKE_HOLD_ENTER_RAD_S = %.3f;\n", p.holdEnterTolRadS));
            sb.append(String.format(Locale.US, "public static double EXTAKE_HOLD_EXIT_RAD_S = %.3f;\n", p.holdExitTolRadS));
            sb.append(String.format(Locale.US, "public static double EXTAKE_BRAKE_ENGAGE_RAD_S = %.3f;\n", p.brakeEngageTolRadS));
            sb.append(String.format(Locale.US, "public static double EXTAKE_BRAKE_RELEASE_RAD_S = %.3f;\n", p.brakeReleaseTolRadS));
            sb.append(String.format(Locale.US, "public static double EXTAKE_TURRET_DELTA_DRAG_PER_RAD_S = %.4f;\n", p.turretDeltaDragPerRadS));
            sb.append(String.format(Locale.US, "public static double EXTAKE_SHOT_FEED_BOOST_V = %.4f;\n", p.shotFeedBoostVolts));
            sb.append(String.format(Locale.US, "public static double EXTAKE_SHOT_FEED_PULSE_SEC = %.4f;\n", p.shotFeedPulseSec));
            sb.append(String.format(Locale.US, "public static double EXTAKE_SHOT_FEED_DELAY_SEC = %.4f;\n", p.shotFeedDelaySec));
            return sb.toString();
        }

        /**
         * Stage 5 pure-Java synthesis: derives optimal delay-aligned pre-shot feedforward
         * {@code (shotFeedDelaySec, shotFeedBoostVolts, shotFeedPulseSec)} and impact tracking
         * bandwidth {@code qVelImpactRadS2PerS} from logged autonomous burst shots.
         *
         * <p>Uses robust medians (immune to a single double-feed outlier) and disables open-loop
         * pre-shot voltage boost whenever feed-delay jitter exceeds {@code 45 ms} so an irregular
         * hopper can never cause pre-shot overshoot.
         */
        public static ShotTuneResult synthesizeShotTuning(
                List<ShotRecord> baselineShots,
                ExtakeController.Params plantParams,
                List<ShotRecord> verifyShots
        ) {
            if (baselineShots == null || baselineShots.isEmpty()) {
                return ShotTuneResult.disabled();
            }

            // Filter out intake-startup air / ghost blips (tiny drop, ultra-fast <40 ms recovery,
            // or impossible <65 ms feed time) before computing medians & timing consistency.
            List<ShotRecord> validBase = new ArrayList<>(baselineShots.size());
            for (ShotRecord sr : baselineShots) {
                if (sr.dropTicksS >= 45.0 && sr.recoverySec >= 0.040 && sr.feedDelaySec >= 0.065) {
                    validBase.add(sr);
                }
            }
            if (validBase.isEmpty()) {
                validBase.addAll(baselineShots);
            }

            List<Double> drops = new ArrayList<>(validBase.size());
            List<Double> delays = new ArrayList<>(validBase.size());
            List<Double> contacts = new ArrayList<>(validBase.size());
            List<Double> recs = new ArrayList<>(validBase.size());
            List<Double> overshoots = new ArrayList<>(validBase.size());

            for (ShotRecord sr : validBase) {
                drops.add(sr.dropTicksS);
                delays.add(sr.feedDelaySec);
                contacts.add(sr.contactDurationSec);
                recs.add(sr.recoverySec);
                overshoots.add(sr.postOvershootTicksS);
            }

            double medDrop = median(drops);
            double medDelay = median(delays);
            double delayStd = (delays.size() >= 2) ? stdDev(delays, mean(delays)) : 0.0;
            double medContact = clamp(median(contacts), 0.020, 0.065);
            double medRec = median(recs);
            double maxOs = max(overshoots);

            // Consistent mechanical feed timing? (std <= 45 ms across valid ball shots)
            boolean consistent = (delays.size() == 1) || (delayStd <= 0.045);

            double radPerTick = TWO_PI / Math.max(1.0, plantParams.ticksPerRev);
            double dropRadS = medDrop * radPerTick;
            double kA = Math.max(1e-4, plantParams.kAVoltsPerRadS2);

            double feedDelayCmd = 0.0;
            double boostVolts = 0.0;
            if (consistent) {
                // Lead actual ball contact by transportDelay + 8 ms so armature current ramps
                // right as the ball compresses into the launcher wheel.
                feedDelayCmd = clamp(medDelay - plantParams.transportDelaySec - 0.008, 0.0, 0.50);
                // Feed ~60% of ball energy impulse over measured contact duration, capped at 3.2 V
                // so full headroom is applied during contact while keeping empty-chute air bump <14 t/s.
                boostVolts = clamp(0.60 * kA * (dropRadS / medContact), 0.0, 3.2);
            }

            // Tune reactive impact Q_vel from true ball deceleration energy (helps EVERY shot,
            // including Ball #2/#3 in a continuous hold burst where transferOpen stays high!).
            double aBall = dropRadS / Math.max(0.015, medContact);
            double recQImp = clamp(
                    Math.max(plantParams.qVelImpactRadS2PerS, 0.015 * aBall * aBall * medContact),
                    1500.0, 6000.0);

            int vCount = 0;
            double vRec = 0.0;
            double vMaxOs = 0.0;
            if (verifyShots != null && !verifyShots.isEmpty()) {
                List<ShotRecord> validVerify = new ArrayList<>(verifyShots.size());
                for (ShotRecord sr : verifyShots) {
                    if (sr.dropTicksS >= 45.0 && sr.recoverySec >= 0.040 && sr.feedDelaySec >= 0.065) {
                        validVerify.add(sr);
                    }
                }
                if (validVerify.isEmpty()) validVerify.addAll(verifyShots);
                vCount = validVerify.size();
                List<Double> vRecs = new ArrayList<>(vCount);
                List<Double> vOs = new ArrayList<>(vCount);
                for (ShotRecord sr : validVerify) {
                    vRecs.add(sr.recoverySec);
                    vOs.add(sr.postOvershootTicksS);
                }
                vRec = median(vRecs);
                vMaxOs = max(vOs);
            }

            return new ShotTuneResult(true, validBase.size(), medDrop, medRec, maxOs,
                    medDelay, delayStd, consistent, boostVolts, medContact, feedDelayCmd,
                    recQImp, vCount, vRec, vMaxOs);
        }

        /** Formats a compact paste-ready snippet for SHOTS_ONLY runs. */
        public static String formatShotOnlySnippet(ExtakeController.Params p, ShotTuneResult shot) {
            StringBuilder sb = new StringBuilder(512);
            sb.append("// === CalibrateExtakeController (Stage 5 SHOTS ONLY) ===\n");
            if (shot != null && shot.enabled) {
                sb.append(String.format(Locale.US,
                        "// Baseline (%d shots): drop=%.0f t/s | feed=%.0fms (+-%.0fms) | contact=%.0fms | rec=%.0fms | os=%.0f t/s\n",
                        shot.shotCount, shot.meanDropTicksS, shot.meanFeedDelaySec * 1000.0,
                        shot.feedDelayStdSec * 1000.0, shot.shotFeedPulseSec * 1000.0,
                        shot.meanRecoverySec * 1000.0, shot.maxPostShotOvershootTicksS));
                if (shot.verifyShotCount > 0) {
                    sb.append(String.format(Locale.US,
                            "// Verified (%d shots): rec=%.0fms (vs %.0fms base) | os=%.0f t/s\n",
                            shot.verifyShotCount, shot.verifyRecoverySec * 1000.0,
                            shot.meanRecoverySec * 1000.0, shot.verifyMaxOvershootTicksS));
                }
            }
            sb.append("// Update in Configuration.java:\n");
            sb.append(String.format(Locale.US, "public static double EXTAKE_Q_VEL_IMPACT = %.1f;\n", p.qVelImpactRadS2PerS));
            sb.append(String.format(Locale.US, "public static double EXTAKE_SHOT_FEED_BOOST_V = %.4f;\n", p.shotFeedBoostVolts));
            sb.append(String.format(Locale.US, "public static double EXTAKE_SHOT_FEED_PULSE_SEC = %.4f;\n", p.shotFeedPulseSec));
            sb.append(String.format(Locale.US, "public static double EXTAKE_SHOT_FEED_DELAY_SEC = %.4f;\n", p.shotFeedDelaySec));
            return sb.toString();
        }

        // --- Signal Processing & Robust Linear Algebra Utilities ---

        private static void extractUnwrappedTimePos(
                List<TimeSample> trace, double radPerTick, double[] tOut, double[] thetaOut
        ) {
            int prevTicks = trace.get(0).encoderTicks;
            double pos = 0.0;
            for (int i = 0; i < trace.size(); i++) {
                TimeSample s = trace.get(i);
                int dticks = s.encoderTicks - prevTicks;
                prevTicks = s.encoderTicks;
                pos += dticks * radPerTick;
                tOut[i] = s.tSec;
                thetaOut[i] = pos;
            }
        }

        /**
         * Symmetric local quadratic Savitzky-Golay velocity estimator on non-uniformly sampled
         * unwrapped position {@code theta(t)}: zero phase lag and zero acceleration bias.
         */
        static double[] estimateZeroLagVelocity(double[] t, double[] theta, double halfWinSec) {
            int n = t.length;
            double[] vel = new double[n];
            for (int i = 0; i < n; i++) {
                double ti = t[i];
                int lo = i;
                while (lo > 0 && ti - t[lo - 1] <= halfWinSec) lo--;
                int hi = i;
                while (hi < n - 1 && t[hi + 1] - ti <= halfWinSec) hi++;

                // Ensure at least 5 samples for a well-conditioned quadratic fit
                while (hi - lo < 4 && (lo > 0 || hi < n - 1)) {
                    if (lo > 0) lo--;
                    if (hi < n - 1) hi++;
                }

                // Normal equations for theta(tau) = a0 + a1*tau + a2*tau^2
                double s0 = 0.0, s1 = 0.0, s2 = 0.0, s3 = 0.0, s4 = 0.0;
                double y0 = 0.0, y1 = 0.0, y2 = 0.0;
                for (int k = lo; k <= hi; k++) {
                    double d = t[k] - ti;
                    double d2 = d * d;
                    double y = theta[k] - theta[i];
                    s0 += 1.0;
                    s1 += d;
                    s2 += d2;
                    s3 += d2 * d;
                    s4 += d2 * d2;
                    y0 += y;
                    y1 += y * d;
                    y2 += y * d2;
                }
                double[][] a = {
                        {s0, s1, s2},
                        {s1, s2, s3},
                        {s2, s3, s4}
                };
                double[] b = {y0, y1, y2};
                double[] sol = solveLinearSystem(a, b);
                if (sol != null && Double.isFinite(sol[1])) {
                    vel[i] = sol[1];
                } else {
                    double denom = Math.max(1e-6, t[hi] - t[lo]);
                    vel[i] = (theta[hi] - theta[lo]) / denom;
                }
            }
            return vel;
        }

        private static double integrateSquared(double[] t, double[] omega, int a, int b) {
            double sum = 0.0;
            for (int i = a; i < b; i++) {
                double dt = t[i + 1] - t[i];
                sum += 0.5 * (omega[i] * omega[i] + omega[i + 1] * omega[i + 1]) * dt;
            }
            return sum;
        }

        private static double integrateShifted(double[] t, double[] vals, int a, int b, double delay) {
            double sum = 0.0;
            for (int i = a; i < b; i++) {
                double dt = t[i + 1] - t[i];
                double v0 = sampleAtTime(t, vals, t[i] - delay);
                double v1 = sampleAtTime(t, vals, t[i + 1] - delay);
                sum += 0.5 * (v0 + v1) * dt;
            }
            return sum;
        }

        private static double computeActiveDuration(double[] t, double[] cmdV, int a, int b, double delay) {
            double active = 0.0;
            for (int i = a; i < b; i++) {
                double dt = t[i + 1] - t[i];
                double vMid = sampleAtTime(t, cmdV, 0.5 * (t[i] + t[i + 1]) - delay);
                if (vMid > 4.0) {
                    active += dt;
                }
            }
            return active;
        }

        private static double sampleAtTime(double[] t, double[] vals, double queryT) {
            int n = t.length;
            if (queryT <= t[0]) return vals[0];
            if (queryT >= t[n - 1]) return vals[n - 1];
            int lo = 0;
            int hi = n - 1;
            while (hi - lo > 1) {
                int mid = (lo + hi) >>> 1;
                if (t[mid] <= queryT) lo = mid;
                else hi = mid;
            }
            double span = Math.max(1e-9, t[hi] - t[lo]);
            double frac = (queryT - t[lo]) / span;
            return vals[lo] + frac * (vals[hi] - vals[lo]);
        }

        static double goertzelAmp(double[] samples, double sampleRateHz, double targetFreqHz) {
            int n = samples.length;
            if (n < 8 || targetFreqHz <= 0.0 || targetFreqHz >= 0.5 * sampleRateHz) return 0.0;
            double omega = (TWO_PI * targetFreqHz) / sampleRateHz;
            double coeff = 2.0 * Math.cos(omega);
            double sPrev = 0.0;
            double sPrev2 = 0.0;
            // Hann window reduces spectral leakage across non-integer cycles
            double winSum = 0.0;
            for (int i = 0; i < n; i++) {
                double w = 0.5 * (1.0 - Math.cos(TWO_PI * i / (n - 1)));
                winSum += w;
                double s = samples[i] * w + coeff * sPrev - sPrev2;
                sPrev2 = sPrev;
                sPrev = s;
            }
            double real = sPrev - sPrev2 * Math.cos(omega);
            double imag = sPrev2 * Math.sin(omega);
            return (2.0 * Math.hypot(real, imag)) / Math.max(1e-9, winSum);
        }

        static double[] solveNonNegativeHuberIrls(List<double[]> rowsX, List<Double> rowsY, int cols) {
            boolean[] active = new boolean[cols];
            Arrays.fill(active, true);
            double[] full = new double[cols];

            for (int pass = 0; pass < cols; pass++) {
                int activeCount = 0;
                for (boolean a : active) if (a) activeCount++;
                if (activeCount == 0) return new double[cols];

                int[] map = new int[activeCount];
                int idx = 0;
                for (int c = 0; c < cols; c++) if (active[c]) map[idx++] = c;

                List<double[]> subX = new ArrayList<>(rowsX.size());
                for (double[] row : rowsX) {
                    double[] sub = new double[activeCount];
                    for (int j = 0; j < activeCount; j++) sub[j] = row[map[j]];
                    subX.add(sub);
                }

                double[] subBeta = solveHuberIrls(subX, rowsY, activeCount);
                Arrays.fill(full, 0.0);
                int worstNeg = -1;
                double worstVal = 0.0;
                for (int j = 0; j < activeCount; j++) {
                    full[map[j]] = subBeta[j];
                    if (subBeta[j] < worstVal) {
                        worstVal = subBeta[j];
                        worstNeg = map[j];
                    }
                }
                if (worstNeg < 0) return full;
                active[worstNeg] = false;
            }
            for (int c = 0; c < cols; c++) full[c] = Math.max(0.0, full[c]);
            return full;
        }

        static double[] solveHuberIrls(List<double[]> rowsX, List<Double> rowsY, int cols) {
            int m = rowsX.size();
            double[] weights = new double[m];
            Arrays.fill(weights, 1.0);
            double[] beta = new double[cols];
            double[] resid = new double[m];

            for (int iter = 0; iter < 12; iter++) {
                double[][] xtx = new double[cols][cols];
                double[] xty = new double[cols];
                for (int i = 0; i < m; i++) {
                    double[] x = rowsX.get(i);
                    double w = weights[i];
                    double y = rowsY.get(i);
                    for (int r = 0; r < cols; r++) {
                        xty[r] += w * x[r] * y;
                        for (int c = r; c < cols; c++) {
                            xtx[r][c] += w * x[r] * x[c];
                        }
                    }
                }
                for (int r = 0; r < cols; r++) {
                    for (int c = 0; c < r; c++) xtx[r][c] = xtx[c][r];
                    xtx[r][r] += 1e-12;
                }
                double[] sol = solveLinearSystem(xtx, xty);
                if (sol == null) break;
                beta = sol;

                double[] absRes = new double[m];
                for (int i = 0; i < m; i++) {
                    double[] x = rowsX.get(i);
                    double pred = 0.0;
                    for (int c = 0; c < cols; c++) pred += x[c] * beta[c];
                    resid[i] = rowsY.get(i) - pred;
                    absRes[i] = Math.abs(resid[i]);
                }
                Arrays.sort(absRes);
                double mad = absRes[m / 2];
                double delta = Math.max(1e-6, 1.345 * 1.4826 * mad);
                for (int i = 0; i < m; i++) {
                    double ar = Math.abs(resid[i]);
                    weights[i] = (ar <= delta) ? 1.0 : (delta / ar);
                }
            }
            return beta;
        }

        private static double[] solveLinearSystem(double[][] aIn, double[] bIn) {
            int n = bIn.length;
            double[][] a = new double[n][n];
            double[] b = Arrays.copyOf(bIn, n);
            for (int i = 0; i < n; i++) a[i] = Arrays.copyOf(aIn[i], n);

            for (int col = 0; col < n; col++) {
                int piv = col;
                double maxAbs = Math.abs(a[col][col]);
                for (int row = col + 1; row < n; row++) {
                    double v = Math.abs(a[row][col]);
                    if (v > maxAbs) {
                        maxAbs = v;
                        piv = row;
                    }
                }
                if (maxAbs < 1e-15) return null;
                if (piv != col) {
                    double[] tmp = a[col];
                    a[col] = a[piv];
                    a[piv] = tmp;
                    double tb = b[col];
                    b[col] = b[piv];
                    b[piv] = tb;
                }
                double diag = a[col][col];
                for (int row = col + 1; row < n; row++) {
                    double f = a[row][col] / diag;
                    b[row] -= f * b[col];
                    for (int k = col + 1; k < n; k++) {
                        a[row][k] -= f * a[col][k];
                    }
                }
            }

            double[] x = new double[n];
            for (int row = n - 1; row >= 0; row--) {
                double sum = b[row];
                for (int k = row + 1; k < n; k++) sum -= a[row][k] * x[k];
                x[row] = sum / a[row][row];
            }
            return x;
        }

        private static double computeRmsResidual(List<double[]> rowsX, List<Double> rowsY, double[] beta) {
            double sq = 0.0;
            for (int i = 0; i < rowsX.size(); i++) {
                double[] x = rowsX.get(i);
                double pred = 0.0;
                for (int c = 0; c < beta.length; c++) pred += x[c] * beta[c];
                double e = rowsY.get(i) - pred;
                sq += e * e;
            }
            return Math.sqrt(sq / Math.max(1, rowsX.size()));
        }

        private static double computeRSquared(List<double[]> rowsX, List<Double> rowsY, double[] beta) {
            double meanY = mean(rowsY);
            double ssRes = 0.0;
            double ssTot = 0.0;
            for (int i = 0; i < rowsX.size(); i++) {
                double[] x = rowsX.get(i);
                double pred = 0.0;
                for (int c = 0; c < beta.length; c++) pred += x[c] * beta[c];
                double y = rowsY.get(i);
                ssRes += (y - pred) * (y - pred);
                ssTot += (y - meanY) * (y - meanY);
            }
            return (ssTot > 1e-12) ? (1.0 - ssRes / ssTot) : 0.0;
        }

        static double median(List<Double> values) {
            if (values == null || values.isEmpty()) return 0.0;
            double[] arr = new double[values.size()];
            for (int i = 0; i < values.size(); i++) arr[i] = values.get(i);
            Arrays.sort(arr);
            int mid = arr.length / 2;
            return (arr.length % 2 == 1) ? arr[mid] : 0.5 * (arr[mid - 1] + arr[mid]);
        }

        static double mean(List<Double> values) {
            if (values == null || values.isEmpty()) return 0.0;
            double s = 0.0;
            for (double v : values) s += v;
            return s / values.size();
        }

        static double rms(List<Double> values) {
            if (values == null || values.isEmpty()) return 0.0;
            double s = 0.0;
            for (double v : values) s += v * v;
            return Math.sqrt(s / values.size());
        }

        static double stdDev(List<Double> values, double mean) {
            if (values == null || values.size() < 2) return 0.0;
            double s = 0.0;
            for (double v : values) {
                double d = v - mean;
                s += d * d;
            }
            return Math.sqrt(s / (values.size() - 1));
        }

        static double max(List<Double> values) {
            if (values == null || values.isEmpty()) return 0.0;
            double m = Double.NEGATIVE_INFINITY;
            for (double v : values) m = Math.max(m, v);
            return m;
        }

        private static double clamp(double v, double lo, double hi) {
            return Math.max(lo, Math.min(hi, v));
        }
    }
}
