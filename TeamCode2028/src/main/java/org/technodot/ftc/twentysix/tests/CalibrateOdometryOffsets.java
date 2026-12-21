package org.technodot.ftc.twentysix.tests;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

// kinematics, algorithm, and proof authored by `google/gemini-4-neon` xhigh

/**
 * Self-contained autonomous odometry pod offset calibration OpMode for:
 * - goBILDA Pinpoint V2 Odometry Computer ("pinpoint")
 * - 2x goBILDA Swingarm Odometry Pods (48 mm wheel, 2000 CPR -> 13.26291192 ticks/mm)
 * - 4-motor Mecanum drivetrain on REV Control Hub ports 0-3
 *
 * <p>Implements:
 * <ul>
 *   <li>Init hardware diagnostics: REV Control Hub port diagonal-symmetry verification
 *       (ports 0 &amp; 3 hardware QEI vs. ports 1 &amp; 2 software GPT), Pinpoint V2 FW v3+
 *       CRC8 protection, and board tilt check.</li>
 *   <li>Step 1: Out-and-back forward and strafe-left jogs for polarity detection, swapped-cable
 *       detection, effective motor wheel scale (r_w) and strafe scale (kappa_y * r_w), and
 *       Left-Right wheel asymmetry diagnostics.</li>
 *   <li>Step 2: 8 palindromic multi-speed bidirectional spin segments bracketed by 9 shared
 *       stationary gyro-bias regression windows, solved with bias-corrected Iteratively Reweighted
 *       Errors-in-Variables Maximum Likelihood Estimation (IR-EIV MLE) plus two-speed dynamic-slip
 *       testing and zero-speed extrapolation.</li>
 *   <li>Step 3A: Automated live Pinpoint 1x CCW + 1x CW verification spin separating 180-deg
 *       residual offset error from 360-deg floor translation.</li>
 *   <li>Step 3B: Optional interactive 180-deg field-corner flip verification solving
 *       (R(theta1) - R(theta0))^-1 * (P1 - P0) to measure geometric-center offsets and
 *       quantify the unobservable spin-center shift.</li>
 * </ul>
 */
@TeleOp(name = "CalibrateOdometryOffsets", group = "TechnoCode")
public class CalibrateOdometryOffsets extends LinearOpMode {

    // =========================================================================
    // Hardware Configuration (matches robot wiring table)
    // =========================================================================
    private static final String PINPOINT_NAME = "pinpoint";
    private static final String MOTOR_FL_NAME = "motorFrontLeft";   // FORWARD, Port 0 (HW QEI)
    private static final String MOTOR_FR_NAME = "motorFrontRight";  // FORWARD, Port 1 (SW GPT)
    private static final String MOTOR_BL_NAME = "motorBackLeft";    // FORWARD, Port 2 (SW GPT)
    private static final String MOTOR_BR_NAME = "motorBackRight";   // REVERSE, Port 3 (HW QEI)

    private static final DcMotorSimple.Direction DIR_FL = DcMotorSimple.Direction.FORWARD;
    private static final DcMotorSimple.Direction DIR_FR = DcMotorSimple.Direction.FORWARD;
    private static final DcMotorSimple.Direction DIR_BL = DcMotorSimple.Direction.FORWARD;
    private static final DcMotorSimple.Direction DIR_BR = DcMotorSimple.Direction.REVERSE;

    // goBILDA Swingarm Pod nominal resolution: 2000 / (48 * pi) ticks/mm
    static final double SWINGARM_TICKS_PER_MM = 13.262911924324612;
    static final double MM_PER_INCH = 25.4;

    // =========================================================================
    // Calibration Protocol Parameters
    // =========================================================================
    private static final double JOG_DISTANCE_MM = 400.0;
    private static final int MIN_JOG_MOTOR_TICKS = 50;
    private static final int MIN_JOG_POD_TICKS = 500;
    private static final double JOG_MIN_POWER = 0.12;
    private static final double JOG_CRUISE_POWER = 0.22;
    private static final double JOG_RAMP_SEC = 0.40;
    private static final double JOG_SLOWDOWN_MM = 110.0;

    private static final double SPEED_LOW_RAD_S = 1.5;
    private static final double SPEED_HIGH_RAD_S = 2.5;
    private static final double SPIN_ACCEL_RAD_S2 = 2.0;
    private static final double SPIN_DECEL_RAD_S2 = 2.0;
    private static final double OMEGA_MIN_RAD_S = 0.25;
    private static final double OMEGA_STOP_TOL_RAD = 0.025;
    private static final double SPIN_MAX_POWER = 0.55;

    // Cross-coupled 4-motor encoder synchronization gain (power per tick error)
    private static final double K_MOTOR_SYNC = 0.0025;
    private static final double MAX_MOTOR_SYNC_CORR = 0.08;

    // Angular velocity PI + adaptive feedforward gains for spin tracking
    private static final double SPIN_KS_INIT = 0.06;
    private static final double SPIN_KV_INIT = 0.11;
    private static final double SPIN_KP = 0.14;
    private static final double SPIN_KI = 0.35;
    private static final double SPIN_INTEGRAL_CLAMP = 0.20;

    private static final double STATIONARY_WINDOW_SEC = 2.0;
    private static final long SETTLE_MIN_MS = 350;
    private static final long SETTLE_QUIET_MS = 150;
    private static final long SETTLE_TIMEOUT_MS = 2200;
    private static final double SETTLE_OMEGA_TOL_RAD_S = 0.015;
    private static final double STALL_TIMEOUT_SEC = 2.5;
    private static final double CORNER_TELEOP_SCALE = 0.35;

    // Nominal fallback motor scale if Step 1 is manually disabled during init
    private static final double FALLBACK_MOTOR_MM_PER_TICK = 0.561; // ~96mm wheel / 537.7 PPR
    private static final double FALLBACK_STRAFE_SCALE = 0.90;

    // Default pre-start user options (adjustable via gamepad1 during init)
    private int turnsPerSegment = 4;
    private boolean runStep1PreCalib = true;

    // =========================================================================
    // Hardware Fields
    // =========================================================================
    private DcMotorEx motorFL, motorFR, motorBL, motorBR;
    private DcMotorEx[] motors;
    private List<LynxModule> lynxModules;
    private List<VoltageSensor> voltageSensors;
    private GoBildaPinpointDriver pinpoint;

    private int pinpointFwVersion = 0;
    private boolean pinpointCrcEnabled = false;
    private double pinpointYawScalar = 1.0;
    private double boardTiltDeg = Double.NaN;
    private double initialLoopFreqHz = 0.0;
    private String portLayoutSummary = "";
    private boolean portsDiagonalSymmetric = false;

    // Adaptive spin feedforward learned across segments
    private double learnedSpinKv = SPIN_KV_INIT;

    // =========================================================================
    // Main OpMode Entry Point
    // =========================================================================
    @Override
    public void runOpMode() {
        try {
            initializeHardware();
            waitForStartWithMenu();
            if (!opModeIsActive()) {
                return;
            }

            // Step 1: Polarity, motor scale, strafe scale, asymmetry pre-calibration
            PreCalibData preCalib;
            if (runStep1PreCalib) {
                preCalib = runStep1PreCalibration();
            } else {
                preCalib = PreCalibData.skippedFallback(FALLBACK_MOTOR_MM_PER_TICK,
                        FALLBACK_MOTOR_MM_PER_TICK * FALLBACK_STRAFE_SCALE);
            }
            if (!opModeIsActive()) {
                return;
            }

            // Step 2: 8 palindromic multi-speed spins with 9 shared stationary bias windows
            List<SpinSegmentData> segments = runStep2SpinSequence(preCalib);
            if (!opModeIsActive()) {
                return;
            }

            CalibrationConfig mathConfig = CalibrationConfig.defaults();
            CalibrationResult result = CalibrationMath.solve(preCalib, segments, mathConfig);

            // Step 3A: Automated live Pinpoint pose drift verification (1 CCW + 1 CW)
            SpinVerifyMetrics spinVerify = runStep3SpinVerification(result);
            if (!opModeIsActive()) {
                return;
            }

            // Display full report & offer Step 3B interactive 180-deg corner-flip verification
            CornerFlipResult cornerFlip = null;
            boolean prevA = false;
            boolean prevB = false;

            while (opModeIsActive()) {
                displayFullSummary(preCalib, result, spinVerify, cornerFlip);
                telemetry.addLine("----------------------------------------");
                telemetry.addLine("Press [A] for Step 3B: 180-deg Corner-Flip Verification");
                telemetry.addLine("Press [B] or STOP to exit.");
                telemetry.update();

                boolean aNow = gamepad1.a;
                boolean bNow = gamepad1.b;
                if (aNow && !prevA) {
                    cornerFlip = runStep3CornerFlip(result);
                } else if (bNow && !prevB) {
                    break;
                }
                prevA = aNow;
                prevB = bNow;
                sleep(25);
            }
        } catch (CalibrationAbortException abort) {
            stopAllMotors();
            while (opModeIsActive()) {
                telemetry.addData("CALIBRATION ABORTED", abort.getMessage());
                telemetry.addLine("Press STOP to exit.");
                telemetry.update();
                sleep(50);
            }
        } finally {
            stopAllMotors();
        }
    }

    // =========================================================================
    // Initialization & Pre-Start Menu
    // =========================================================================
    private void initializeHardware() {
        telemetry.addData("Phase", "INIT - Mapping hardware...");
        telemetry.update();

        lynxModules = hardwareMap.getAll(LynxModule.class);
        for (LynxModule module : lynxModules) {
            module.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
        voltageSensors = new ArrayList<>();
        for (VoltageSensor vs : hardwareMap.voltageSensor) {
            voltageSensors.add(vs);
        }

        motorFL = hardwareMap.get(DcMotorEx.class, MOTOR_FL_NAME);
        motorFR = hardwareMap.get(DcMotorEx.class, MOTOR_FR_NAME);
        motorBL = hardwareMap.get(DcMotorEx.class, MOTOR_BL_NAME);
        motorBR = hardwareMap.get(DcMotorEx.class, MOTOR_BR_NAME);
        motors = new DcMotorEx[]{motorFL, motorFR, motorBL, motorBR};

        motorFL.setDirection(DIR_FL);
        motorFR.setDirection(DIR_FR);
        motorBL.setDirection(DIR_BL);
        motorBR.setDirection(DIR_BR);

        for (DcMotorEx m : motors) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setPower(0.0);
        }

        inspectPortLayout();

        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, PINPOINT_NAME);
        pinpointFwVersion = pinpoint.getDeviceVersion();
        if (pinpointFwVersion >= 3) {
            pinpoint.setErrorDetectionType(GoBildaPinpointDriver.ErrorDetectionType.CRC);
            pinpointCrcEnabled = true;
        } else {
            pinpoint.setErrorDetectionType(GoBildaPinpointDriver.ErrorDetectionType.LOCAL_TEST);
            pinpointCrcEnabled = false;
        }

        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_SWINGARM_POD);
        // Keep Pinpoint in deterministic (FORWARD, FORWARD) through Steps 1 & 2; apply detected
        // directions explicitly right before Step 3 so raw deltas are firmware-behavior agnostic.
        pinpoint.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD
        );
        pinpoint.setOffsets(0.0, 0.0, DistanceUnit.MM);
        pinpointYawScalar = pinpoint.getYawScalar();

        telemetry.addData("Phase", "INIT - Calibrating Pinpoint IMU (KEEP ROBOT STILL!)");
        telemetry.update();
        sleep(250);
        pinpoint.resetPosAndIMU();

        ElapsedTime initTimer = new ElapsedTime();
        while (!isStopRequested()) {
            sleep(30);
            pinpoint.update();
            GoBildaPinpointDriver.DeviceStatus status = pinpoint.getDeviceStatus();
            if (status == GoBildaPinpointDriver.DeviceStatus.READY) {
                break;
            }
            if (status == GoBildaPinpointDriver.DeviceStatus.FAULT_NO_PODS_DETECTED
                    || status == GoBildaPinpointDriver.DeviceStatus.FAULT_X_POD_NOT_DETECTED
                    || status == GoBildaPinpointDriver.DeviceStatus.FAULT_Y_POD_NOT_DETECTED
                    || status == GoBildaPinpointDriver.DeviceStatus.FAULT_IMU_RUNAWAY) {
                throw new CalibrationAbortException("Pinpoint fault during init: " + status);
            }
            if (initTimer.seconds() > 5.0) {
                throw new CalibrationAbortException("Pinpoint failed to reach READY within 5s (status=" + status + ")");
            }
        }

        sleep(500);
        updatePinpointStrict();
        initialLoopFreqHz = pinpoint.getFrequency();

        if (pinpointFwVersion >= 3) {
            double pitchDeg = pinpoint.getPitch(AngleUnit.DEGREES);
            double rollDeg = pinpoint.getRoll(AngleUnit.DEGREES);
            boardTiltDeg = Math.hypot(pitchDeg, rollDeg);
        }
    }

    private void inspectPortLayout() {
        int pFL = motorFL.getPortNumber();
        int pFR = motorFR.getPortNumber();
        int pBL = motorBL.getPortNumber();
        int pBR = motorBR.getPortNumber();
        boolean flSoft = isSoftwarePort(pFL);
        boolean frSoft = isSoftwarePort(pFR);
        boolean blSoft = isSoftwarePort(pBL);
        boolean brSoft = isSoftwarePort(pBR);

        portsDiagonalSymmetric = (frSoft && blSoft && !flSoft && !brSoft)
                || (flSoft && brSoft && !frSoft && !blSoft);
        portLayoutSummary = String.format(Locale.US,
                "FL:%d(%s) FR:%d(%s) BL:%d(%s) BR:%d(%s) -> %s",
                pFL, flSoft ? "SW" : "HW",
                pFR, frSoft ? "SW" : "HW",
                pBL, blSoft ? "SW" : "HW",
                pBR, brSoft ? "SW" : "HW",
                portsDiagonalSymmetric ? "DIAGONAL_OK" : "NON_DIAGONAL_WARN");
    }

    private static boolean isSoftwarePort(int port) {
        return port == 1 || port == 2;
    }

    private void waitForStartWithMenu() {
        boolean prevUp = false;
        boolean prevDown = false;
        boolean prevX = false;

        while (!isStarted() && !isStopRequested()) {
            boolean up = gamepad1.dpad_up;
            boolean down = gamepad1.dpad_down;
            boolean x = gamepad1.x;

            if (up && !prevUp) {
                turnsPerSegment = Math.min(6, turnsPerSegment + 1);
            }
            if (down && !prevDown) {
                turnsPerSegment = Math.max(2, turnsPerSegment - 1);
            }
            if (x && !prevX) {
                runStep1PreCalib = !runStep1PreCalib;
            }
            prevUp = up;
            prevDown = down;
            prevX = x;

            pinpoint.update();
            double estMin = (runStep1PreCalib ? 16.0 : 0.0)
                    + 9.0 * STATIONARY_WINDOW_SEC
                    + 4.0 * (2.0 * Math.PI * turnsPerSegment / SPEED_LOW_RAD_S + 2.5)
                    + 4.0 * (2.0 * Math.PI * turnsPerSegment / SPEED_HIGH_RAD_S + 2.5)
                    + 12.0;

            telemetry.addData("Status", "READY - Center robot on flat tile (>= 2 ft clear)");
            telemetry.addData("Pinpoint", "FW v%d | CRC=%s | %.0f Hz | yawScalar=%.5f",
                    pinpointFwVersion, pinpointCrcEnabled ? "ON" : "LOCAL",
                    initialLoopFreqHz, pinpointYawScalar);
            if (!Double.isNaN(boardTiltDeg)) {
                telemetry.addData("Board Tilt", "%.2f deg%s", boardTiltDeg,
                        boardTiltDeg > 2.0 ? " [WARN > 2 deg!]" : " [OK]");
            }
            telemetry.addData("Motor Ports", portLayoutSummary);
            telemetry.addData("Battery", "%.2f V", getBatteryVoltage());
            telemetry.addLine("----------------------------------------");
            telemetry.addData("Turns/Segment [dpad U/D]", "%d (8 segs = %d total turns, ~%.1f min)",
                    turnsPerSegment, turnsPerSegment * 8, estMin / 60.0);
            telemetry.addData("Step 1 Jogs [X]", runStep1PreCalib ? "ENABLED (recommended)" : "SKIPPED (fallback scales)");
            telemetry.addLine("Press START when ready.");
            telemetry.update();
            sleep(30);
        }
    }

    // =========================================================================
    // Step 1: Forward/Back & Strafe-Left/Right Pre-Calibration
    // =========================================================================
    private PreCalibData runStep1PreCalibration() {
        // --- Step 1A: Forward (+400 mm) and Backward (-400 mm) ---
        waitUntilSettled("Step 1A: Settling before forward jog");
        SensorSnapshot s0 = captureRestSnapshot();

        executeJog(new int[]{+1, +1, +1, +1}, true, JOG_DISTANCE_MM, -1.0,
                "Step 1A: Forward jog (+400 mm)");
        waitUntilSettled("Step 1A: Settling after forward jog");
        SensorSnapshot s1 = captureRestSnapshot();

        // Validate all 4 motor encoders moved positively
        int dqFL = s1.qFL - s0.qFL;
        int dqFR = s1.qFR - s0.qFR;
        int dqBL = s1.qBL - s0.qBL;
        int dqBR = s1.qBR - s0.qBR;
        validateForwardMotorEncoders(dqFL, dqFR, dqBL, dqBR);

        int rawDXFwd = s1.rawX - s0.rawX;
        int rawDYFwd = s1.rawY - s0.rawY;
        if (Math.abs(rawDYFwd) > 2 * Math.abs(rawDXFwd) && Math.abs(rawDYFwd) > MIN_JOG_POD_TICKS) {
            throw new CalibrationAbortException(String.format(Locale.US,
                    "SWAPPED X/Y POD CABLES detected on forward jog! rawDX=%d, rawDY=%d",
                    rawDXFwd, rawDYFwd));
        }
        if (Math.abs(rawDXFwd) < MIN_JOG_POD_TICKS) {
            throw new CalibrationAbortException(String.format(Locale.US,
                    "X pod barely moved on forward jog (rawDX=%d ticks). Check X pod cable/contact.",
                    rawDXFwd));
        }
        int xRawSign = rawDXFwd >= 0 ? +1 : -1;
        double fwdAvgMotorTicks = 0.25 * (dqFL + dqFR + dqBL + dqBR);

        // Return leg: drive backward by the same average motor tick count
        executeJog(new int[]{-1, -1, -1, -1}, true, JOG_DISTANCE_MM, fwdAvgMotorTicks,
                "Step 1A: Return backward jog (-400 mm)");
        waitUntilSettled("Step 1A: Settling after return jog");
        SensorSnapshot s2 = captureRestSnapshot();

        double dSXFwd = xRawSign * (s1.rawX - s0.rawX) / SWINGARM_TICKS_PER_MM;
        double dSXBack = xRawSign * (s2.rawX - s1.rawX) / SWINGARM_TICKS_PER_MM;
        double dqFwdPos = 0.25 * ((s1.qFL - s0.qFL) + (s1.qFR - s0.qFR) + (s1.qBL - s0.qBL) + (s1.qBR - s0.qBR));
        double dqFwdNeg = 0.25 * ((s2.qFL - s1.qFL) + (s2.qFR - s1.qFR) + (s2.qBL - s1.qBL) + (s2.qBR - s1.qBR));
        double dThetaFwd = s1.headingRad - s0.headingRad;
        double dThetaBack = s2.headingRad - s1.headingRad;

        // --- Step 1B: Strafe Left (+400 mm) and Strafe Right (-400 mm) ---
        SensorSnapshot s3 = s2;
        executeJog(new int[]{-1, +1, +1, -1}, false, JOG_DISTANCE_MM, -1.0,
                "Step 1B: Strafe-left jog (+400 mm)");
        waitUntilSettled("Step 1B: Settling after strafe-left jog");
        SensorSnapshot s4 = captureRestSnapshot();

        int rawDXStr = s4.rawX - s3.rawX;
        int rawDYStr = s4.rawY - s3.rawY;
        if (Math.abs(rawDXStr) > 2 * Math.abs(rawDYStr) && Math.abs(rawDXStr) > MIN_JOG_POD_TICKS) {
            throw new CalibrationAbortException(String.format(Locale.US,
                    "SWAPPED X/Y POD CABLES detected on strafe jog! rawDX=%d, rawDY=%d",
                    rawDXStr, rawDYStr));
        }
        if (Math.abs(rawDYStr) < MIN_JOG_POD_TICKS) {
            throw new CalibrationAbortException(String.format(Locale.US,
                    "Y pod barely moved on strafe-left jog (rawDY=%d ticks). Check Y pod cable/contact.",
                    rawDYStr));
        }
        int yRawSign = rawDYStr >= 0 ? +1 : -1;

        double strafeLeftAvgMotorTicks = 0.25 * (
                -(s4.qFL - s3.qFL) + (s4.qFR - s3.qFR) + (s4.qBL - s3.qBL) - (s4.qBR - s3.qBR));

        // Return leg: strafe right back to starting spot
        executeJog(new int[]{+1, -1, -1, +1}, false, JOG_DISTANCE_MM, Math.abs(strafeLeftAvgMotorTicks),
                "Step 1B: Return strafe-right jog (-400 mm)");
        waitUntilSettled("Step 1B: Settling after strafe-right jog");
        SensorSnapshot s5 = captureRestSnapshot();

        double dSYLeft = yRawSign * (s4.rawY - s3.rawY) / SWINGARM_TICKS_PER_MM;
        double dSYRight = yRawSign * (s5.rawY - s4.rawY) / SWINGARM_TICKS_PER_MM;
        double dqStrLeft = 0.25 * (-(s4.qFL - s3.qFL) + (s4.qFR - s3.qFR) + (s4.qBL - s3.qBL) - (s4.qBR - s3.qBR));
        double dqStrRight = 0.25 * (-(s5.qFL - s4.qFL) + (s5.qFR - s4.qFR) + (s5.qBL - s4.qBL) - (s5.qBR - s4.qBR));
        double dThetaStrLeft = s4.headingRad - s3.headingRad;
        double dThetaStrRight = s5.headingRad - s4.headingRad;

        double xPodCrossRatio = Math.abs((double) rawDYFwd / rawDXFwd);
        double yPodCrossRatio = Math.abs((double) rawDXStr / rawDYStr);

        return PreCalibData.fromJogs(
                xRawSign, yRawSign,
                dSXFwd, dSXBack, dqFwdPos, dqFwdNeg, dThetaFwd, dThetaBack,
                dSYLeft, dSYRight, dqStrLeft, dqStrRight, dThetaStrLeft, dThetaStrRight,
                xPodCrossRatio, yPodCrossRatio
        );
    }

    private void validateForwardMotorEncoders(int dqFL, int dqFR, int dqBL, int dqBR) {
        String[] names = {MOTOR_FL_NAME, MOTOR_FR_NAME, MOTOR_BL_NAME, MOTOR_BR_NAME};
        int[] deltas = {dqFL, dqFR, dqBL, dqBR};
        for (int i = 0; i < 4; i++) {
            if (deltas[i] < MIN_JOG_MOTOR_TICKS) {
                throw new CalibrationAbortException(String.format(Locale.US,
                        "Motor encoder check FAILED on %s (port %d): dTicks=%d (expected > %d). "
                                + "Check encoder wire or motor direction.",
                        names[i], motors[i].getPortNumber(), deltas[i], MIN_JOG_MOTOR_TICKS));
            }
        }
    }

    private void executeJog(int[] signs, boolean trackXPod, double targetMm,
                            double targetMotorAvgTicks, String label) {
        SensorSnapshot start = captureRestSnapshot();
        ElapsedTime timer = new ElapsedTime();
        ElapsedTime stallTimer = new ElapsedTime();
        double lastProgress = 0.0;

        while (opModeIsActive()) {
            clearHubCaches();
            updatePinpointStrict();

            int[] dq = {
                    motorFL.getCurrentPosition() - start.qFL,
                    motorFR.getCurrentPosition() - start.qFR,
                    motorBL.getCurrentPosition() - start.qBL,
                    motorBR.getCurrentPosition() - start.qBR
            };
            double avgSignedTicks = 0.25 * (
                    signs[0] * dq[0] + signs[1] * dq[1] + signs[2] * dq[2] + signs[3] * dq[3]);

            double podDistMm = trackXPod
                    ? Math.abs(pinpoint.getEncoderX() - start.rawX) / SWINGARM_TICKS_PER_MM
                    : Math.abs(pinpoint.getEncoderY() - start.rawY) / SWINGARM_TICKS_PER_MM;

            double remainingRatio;
            double progressMetric;
            if (targetMotorAvgTicks > 0.0) {
                progressMetric = avgSignedTicks;
                double remTicks = targetMotorAvgTicks - avgSignedTicks;
                if (remTicks <= 8.0) {
                    break;
                }
                remainingRatio = Range.clip(remTicks / Math.max(1.0, targetMotorAvgTicks * 0.30), 0.0, 1.0);
            } else {
                progressMetric = podDistMm;
                double remMm = targetMm - podDistMm;
                if (remMm <= 4.0) {
                    break;
                }
                remainingRatio = Range.clip(remMm / JOG_SLOWDOWN_MM, 0.0, 1.0);
            }

            if (Math.abs(progressMetric - lastProgress) > (targetMotorAvgTicks > 0 ? 5.0 : 3.0)) {
                lastProgress = progressMetric;
                stallTimer.reset();
            } else if (stallTimer.seconds() > STALL_TIMEOUT_SEC) {
                stopAllMotors();
                throw new CalibrationAbortException("Stalled during " + label + " (check obstacles/wiring)");
            }

            double rampUp = Range.clip(timer.seconds() / JOG_RAMP_SEC, 0.0, 1.0);
            double uBase = (JOG_MIN_POWER + (JOG_CRUISE_POWER - JOG_MIN_POWER) * Math.min(rampUp, remainingRatio))
                    * getVoltageScale();
            applySynchronizedPowers(signs, uBase, dq, avgSignedTicks);

            telemetry.addData("Phase", label);
            telemetry.addData("Pod Dist (mm)", "%.1f / %.1f", podDistMm, targetMm);
            telemetry.addData("Motor Avg Ticks", "%.1f", avgSignedTicks);
            telemetry.update();
        }
        stopAllMotors();
    }

    // =========================================================================
    // Step 2: Palindromic Multi-Speed Bidirectional Spin Sequence
    // =========================================================================
    private List<SpinSegmentData> runStep2SpinSequence(PreCalibData preCalib) {
        // Palindromic ABBA / BAAB order: centers every (speed, dir) pair in time to cancel
        // linear thermal gyro bias drift and keeps unnormalized heading within +/- N turns.
        double[] speedPlan = {
                +SPEED_LOW_RAD_S,  -SPEED_LOW_RAD_S,
                -SPEED_HIGH_RAD_S, +SPEED_HIGH_RAD_S,
                +SPEED_HIGH_RAD_S, -SPEED_HIGH_RAD_S,
                -SPEED_LOW_RAD_S,  +SPEED_LOW_RAD_S
        };
        int[] speedBucket = {0, 0, 1, 1, 1, 1, 0, 0};

        List<SpinSegmentData> segments = new ArrayList<>(speedPlan.length);

        waitUntilSettled("Step 2: Settling before initial stationary bias window");
        StationaryWindow prevWindow = measureStationaryBiasWindow("Step 2: Bias window 0/" + speedPlan.length);

        for (int i = 0; i < speedPlan.length && opModeIsActive(); i++) {
            double signedSpeed = speedPlan[i];
            int dir = signedSpeed >= 0 ? +1 : -1;
            double speedMag = Math.abs(signedSpeed);

            // Start snapshot taken at the end of the preceding stationary window
            SensorSnapshot spinStart = prevWindow.endSnapshot;
            double startTimeSec = spinStart.timeSec;

            String label = String.format(Locale.US, "Step 2 [%d/%d]: %s %d turns @ %.1f rad/s",
                    i + 1, speedPlan.length, dir > 0 ? "CCW" : "CW", turnsPerSegment, speedMag);
            executeSynchronizedSpin(dir, speedMag, turnsPerSegment, label);

            waitUntilSettled(label + " - settling");
            StationaryWindow postWindow = measureStationaryBiasWindow(
                    String.format(Locale.US, "Step 2: Bias window %d/%d", i + 1, speedPlan.length));

            // End snapshot taken at the start of the post-spin stationary window
            SensorSnapshot spinEnd = postWindow.startSnapshot;
            double durationSec = Math.max(1e-3, spinEnd.timeSec - startTimeSec);
            double avgBiasRadS = 0.5 * (prevWindow.biasRadS + postWindow.biasRadS);
            double empNoiseRad = Math.max(prevWindow.residualStdRad, postWindow.residualStdRad);

            segments.add(new SpinSegmentData(
                    i,
                    speedBucket[i],
                    dir,
                    speedMag,
                    durationSec,
                    spinStart.rawX, spinEnd.rawX,
                    spinStart.rawY, spinEnd.rawY,
                    spinStart.headingRad, spinEnd.headingRad,
                    avgBiasRadS,
                    empNoiseRad,
                    spinEnd.qFL - spinStart.qFL,
                    spinEnd.qFR - spinStart.qFR,
                    spinEnd.qBL - spinStart.qBL,
                    spinEnd.qBR - spinStart.qBR
            ));

            prevWindow = postWindow;
        }

        return segments;
    }

    private StationaryWindow measureStationaryBiasWindow(String label) {
        stopAllMotors();
        SensorSnapshot startSnap = captureRestSnapshot();
        List<Double> times = new ArrayList<>(120);
        List<Double> headings = new ArrayList<>(120);

        ElapsedTime timer = new ElapsedTime();
        times.add(0.0);
        headings.add(startSnap.headingRad);

        while (opModeIsActive() && timer.seconds() < STATIONARY_WINDOW_SEC) {
            sleep(18);
            double t = timer.seconds();
            updatePinpointStrict();
            double h = pinpoint.getHeading(UnnormalizedAngleUnit.RADIANS);
            times.add(t);
            headings.add(h);

            telemetry.addData("Phase", label);
            telemetry.addData("Progress", "%.2f / %.2f s", t, STATIONARY_WINDOW_SEC);
            telemetry.update();
        }

        SensorSnapshot endSnap = captureRestSnapshot();
        times.add(endSnap.timeSec - startSnap.timeSec);
        headings.add(endSnap.headingRad);

        double[] reg = CalibrationMath.linearRegressionSlopeAndStd(times, headings);
        return new StationaryWindow(startSnap, endSnap, reg[0], reg[1]);
    }

    private void executeSynchronizedSpin(int dir, double targetSpeedRadS, int turns, String label) {
        int[] signs = dir > 0 ? new int[]{-1, +1, -1, +1} : new int[]{+1, -1, +1, -1};
        SensorSnapshot start = captureRestSnapshot();
        double targetAngleRad = 2.0 * Math.PI * turns;
        double targetHeadingRad = start.headingRad + dir * targetAngleRad;

        ElapsedTime timer = new ElapsedTime();
        ElapsedTime stallTimer = new ElapsedTime();
        double prevLoopSec = 0.0;
        double integral = 0.0;
        double lastHeadingProgress = start.headingRad;

        while (opModeIsActive()) {
            clearHubCaches();
            updatePinpointStrict();

            double nowSec = timer.seconds();
            double dt = Math.max(1e-3, Math.min(0.1, nowSec - prevLoopSec));
            prevLoopSec = nowSec;

            double currentHeading = pinpoint.getHeading(UnnormalizedAngleUnit.RADIANS);
            double omegaMeasDir = dir * pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS);
            double remainingRad = dir * (targetHeadingRad - currentHeading);

            if (remainingRad <= OMEGA_STOP_TOL_RAD) {
                break;
            }

            if (Math.abs(currentHeading - lastHeadingProgress) > 0.04) {
                lastHeadingProgress = currentHeading;
                stallTimer.reset();
            } else if (stallTimer.seconds() > STALL_TIMEOUT_SEC) {
                stopAllMotors();
                throw new CalibrationAbortException("Spin stalled during " + label);
            }

            double omegaRampUp = Math.min(targetSpeedRadS, OMEGA_MIN_RAD_S + SPIN_ACCEL_RAD_S2 * nowSec);
            double omegaBrake = Math.sqrt(Math.max(0.0, 2.0 * SPIN_DECEL_RAD_S2 * remainingRad));
            double omegaRefMag = Math.min(omegaRampUp, Math.max(OMEGA_MIN_RAD_S, Math.min(targetSpeedRadS, omegaBrake)));

            double errMag = omegaRefMag - omegaMeasDir;
            integral = Range.clip(integral + errMag * dt, -SPIN_INTEGRAL_CLAMP, SPIN_INTEGRAL_CLAMP);

            double ff = SPIN_KS_INIT + learnedSpinKv * omegaRefMag;
            double rawCmd = ff + SPIN_KP * errMag + SPIN_KI * integral;
            double uBase = Range.clip(rawCmd, -0.10, SPIN_MAX_POWER) * getVoltageScale();

            // Gently adapt kV during steady cruise so speed tracking stays smooth on any gear ratio
            if (omegaRefMag > 0.85 * targetSpeedRadS && omegaMeasDir > 0.60 * targetSpeedRadS
                    && Math.abs(errMag) < 0.35) {
                double impliedKv = Range.clip((rawCmd - SPIN_KS_INIT) / omegaMeasDir, 0.03, 0.40);
                learnedSpinKv = 0.98 * learnedSpinKv + 0.02 * impliedKv;
            }

            int[] dq = {
                    motorFL.getCurrentPosition() - start.qFL,
                    motorFR.getCurrentPosition() - start.qFR,
                    motorBL.getCurrentPosition() - start.qBL,
                    motorBR.getCurrentPosition() - start.qBR
            };
            double avgSignedTicks = 0.25 * (
                    signs[0] * dq[0] + signs[1] * dq[1] + signs[2] * dq[2] + signs[3] * dq[3]);
            applySynchronizedPowers(signs, uBase, dq, avgSignedTicks);

            telemetry.addData("Phase", label);
            telemetry.addData("Progress", "%.2f / %d.00 turns",
                    (targetAngleRad - remainingRad) / (2.0 * Math.PI), turns);
            telemetry.addData("Omega (rad/s)", "meas=%.2f | ref=%.2f", omegaMeasDir, omegaRefMag);
            telemetry.update();
        }
        stopAllMotors();
    }

    // =========================================================================
    // Step 3A: Automated Live Pinpoint Pose Drift Verification
    // =========================================================================
    private SpinVerifyMetrics runStep3SpinVerification(CalibrationResult result) {
        telemetry.addData("Phase", "Step 3A: Applying calibrated directions & offsets to Pinpoint...");
        telemetry.update();

        pinpoint.setEncoderDirections(result.detectedXDirection, result.detectedYDirection);
        pinpoint.setOffsets(result.recommendedXOffsetMm, result.recommendedYOffsetMm, DistanceUnit.MM);
        sleep(50);

        SingleTurnVerify ccw = runSingleVerificationTurn(+1, "Step 3A [1/2]: Verify CCW 360 deg");
        SingleTurnVerify cw = runSingleVerificationTurn(-1, "Step 3A [2/2]: Verify CW 360 deg");

        return CalibrationMath.combineSpinVerification(ccw, cw);
    }

    private SingleTurnVerify runSingleVerificationTurn(int dir, String label) {
        waitUntilSettled(label + " - settling");
        pinpoint.setPosition(new Pose2D(DistanceUnit.MM, 0.0, 0.0, AngleUnit.RADIANS, 0.0));
        sleep(40);
        updatePinpointStrict();

        int[] signs = dir > 0 ? new int[]{-1, +1, -1, +1} : new int[]{+1, -1, +1, -1};
        SensorSnapshot start = captureRestSnapshot();
        double targetHeading = start.headingRad + dir * 2.0 * Math.PI;

        List<double[]> samples = new ArrayList<>(400);
        ElapsedTime timer = new ElapsedTime();
        ElapsedTime stallTimer = new ElapsedTime();
        double prevLoopSec = 0.0;
        double integral = 0.0;
        double lastHeading = start.headingRad;

        while (opModeIsActive()) {
            clearHubCaches();
            updatePinpointStrict();

            double nowSec = timer.seconds();
            double dt = Math.max(1e-3, Math.min(0.1, nowSec - prevLoopSec));
            prevLoopSec = nowSec;

            double xMm = pinpoint.getPosX(DistanceUnit.MM);
            double yMm = pinpoint.getPosY(DistanceUnit.MM);
            double hRad = pinpoint.getHeading(UnnormalizedAngleUnit.RADIANS);
            double relTheta = hRad - start.headingRad;
            samples.add(new double[]{xMm, yMm, relTheta});

            double remainingRad = dir * (targetHeading - hRad);
            if (remainingRad <= OMEGA_STOP_TOL_RAD) {
                break;
            }
            if (Math.abs(hRad - lastHeading) > 0.04) {
                lastHeading = hRad;
                stallTimer.reset();
            } else if (stallTimer.seconds() > STALL_TIMEOUT_SEC) {
                stopAllMotors();
                throw new CalibrationAbortException("Verification spin stalled during " + label);
            }

            double omegaMeasDir = dir * pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS);
            double omegaRampUp = Math.min(SPEED_LOW_RAD_S, OMEGA_MIN_RAD_S + SPIN_ACCEL_RAD_S2 * nowSec);
            double omegaBrake = Math.sqrt(Math.max(0.0, 2.0 * SPIN_DECEL_RAD_S2 * remainingRad));
            double omegaRefMag = Math.min(omegaRampUp, Math.max(OMEGA_MIN_RAD_S, Math.min(SPEED_LOW_RAD_S, omegaBrake)));
            double errMag = omegaRefMag - omegaMeasDir;
            integral = Range.clip(integral + errMag * dt, -SPIN_INTEGRAL_CLAMP, SPIN_INTEGRAL_CLAMP);
            double uBase = Range.clip(SPIN_KS_INIT + learnedSpinKv * omegaRefMag + SPIN_KP * errMag + SPIN_KI * integral,
                    -0.10, SPIN_MAX_POWER) * getVoltageScale();

            int[] dq = {
                    motorFL.getCurrentPosition() - start.qFL,
                    motorFR.getCurrentPosition() - start.qFR,
                    motorBL.getCurrentPosition() - start.qBL,
                    motorBR.getCurrentPosition() - start.qBR
            };
            double avgSignedTicks = 0.25 * (
                    signs[0] * dq[0] + signs[1] * dq[1] + signs[2] * dq[2] + signs[3] * dq[3]);
            applySynchronizedPowers(signs, uBase, dq, avgSignedTicks);

            telemetry.addData("Phase", label);
            telemetry.addData("Live Pose (mm)", "X=%.2f, Y=%.2f, H=%.1f deg",
                    xMm, yMm, Math.toDegrees(relTheta));
            telemetry.update();
        }
        stopAllMotors();
        waitUntilSettled(label + " - final settle");
        updatePinpointStrict();
        samples.add(new double[]{
                pinpoint.getPosX(DistanceUnit.MM),
                pinpoint.getPosY(DistanceUnit.MM),
                pinpoint.getHeading(UnnormalizedAngleUnit.RADIANS) - start.headingRad
        });

        return CalibrationMath.analyzeVerificationTurn(samples, dir);
    }

    // =========================================================================
    // Step 3B: Interactive 180-deg Field-Corner Flip Verification
    // =========================================================================
    private CornerFlipResult runStep3CornerFlip(CalibrationResult spinResult) {
        // Set offsets to (0, 0) while preserving detected pod directions so Pinpoint directly
        // integrates P_pods(t) in world coordinates.
        pinpoint.setEncoderDirections(spinResult.detectedXDirection, spinResult.detectedYDirection);
        pinpoint.setOffsets(0.0, 0.0, DistanceUnit.MM);
        sleep(50);

        // Wait for A release before entering Stage 1
        while (opModeIsActive() && gamepad1.a) {
            sleep(20);
        }

        // Stage 1: Tuck into 90-deg corner at 0 deg
        boolean locked0 = waitCornerAlignment("Step 3B [1/2]: Tuck flush into 90-deg corner (Back & Right).\n"
                + "Sticks active (slow). Press [A] to lock Pose 0, [B] to cancel.");
        if (!locked0 || !opModeIsActive()) {
            restoreCalibratedOffsets(spinResult);
            return null;
        }
        waitUntilSettled("Step 3B: Locking Pose 0...");
        pinpoint.setPosition(new Pose2D(DistanceUnit.MM, 0.0, 0.0, AngleUnit.RADIANS, 0.0));
        sleep(50);
        updatePinpointStrict();
        double x0 = pinpoint.getPosX(DistanceUnit.MM);
        double y0 = pinpoint.getPosY(DistanceUnit.MM);
        double h0 = pinpoint.getHeading(UnnormalizedAngleUnit.RADIANS);

        while (opModeIsActive() && gamepad1.a) {
            sleep(20);
        }

        // Stage 2: Drive (DO NOT LIFT ROBOT!) and tuck flush into SAME corner rotated 180 deg
        while (opModeIsActive()) {
            boolean locked1 = waitCornerAlignment("Step 3B [2/2]: Drive smoothly (DO NOT LIFT pods off tiles!)\n"
                    + "and tuck flush into SAME corner rotated 180 deg (Front & Left).\n"
                    + "Press [A] to lock Pose 1, [B] to cancel.");
            if (!locked1 || !opModeIsActive()) {
                restoreCalibratedOffsets(spinResult);
                return null;
            }
            waitUntilSettled("Step 3B: Locking Pose 1...");
            updatePinpointStrict();
            double x1 = pinpoint.getPosX(DistanceUnit.MM);
            double y1 = pinpoint.getPosY(DistanceUnit.MM);
            double h1 = pinpoint.getHeading(UnnormalizedAngleUnit.RADIANS);

            CornerFlipResult flip = CalibrationMath.solveCornerFlip(
                    x0, y0, h0, x1, y1, h1,
                    spinResult.recommendedXOffsetMm, spinResult.recommendedYOffsetMm);
            if (flip.valid) {
                restoreCalibratedOffsets(spinResult);
                return flip;
            }

            // Invalid angle (e.g., accidental double-tap near 0 deg): warn and let user retry
            while (opModeIsActive() && gamepad1.a) {
                sleep(20);
            }
            ElapsedTime warnTimer = new ElapsedTime();
            while (opModeIsActive() && warnTimer.seconds() < 2.5) {
                telemetry.addData("CORNER FLIP REJECTED",
                        "Delta heading was %.1f deg (need 170..190 deg). Keep driving to 180 deg!",
                        Math.toDegrees(flip.deltaHeadingRad));
                telemetry.update();
                sleep(30);
            }
        }
        restoreCalibratedOffsets(spinResult);
        return null;
    }

    private void restoreCalibratedOffsets(CalibrationResult spinResult) {
        pinpoint.setEncoderDirections(spinResult.detectedXDirection, spinResult.detectedYDirection);
        pinpoint.setOffsets(spinResult.recommendedXOffsetMm, spinResult.recommendedYOffsetMm, DistanceUnit.MM);
    }

    private boolean waitCornerAlignment(String instructions) {
        boolean prevA = gamepad1.a;
        boolean prevB = gamepad1.b;
        while (opModeIsActive()) {
            double fwd = applyDeadzone(-gamepad1.left_stick_y, 0.05) * CORNER_TELEOP_SCALE;
            double strafeR = applyDeadzone(gamepad1.left_stick_x, 0.05) * CORNER_TELEOP_SCALE;
            double rotCW = applyDeadzone(gamepad1.right_stick_x, 0.05) * CORNER_TELEOP_SCALE;
            setTeleOpMecanum(fwd, strafeR, rotCW);

            updatePinpointStrict();
            telemetry.addLine(instructions);
            telemetry.addData("Pods Pose (mm)", "X=%.2f, Y=%.2f, H=%.1f deg",
                    pinpoint.getPosX(DistanceUnit.MM),
                    pinpoint.getPosY(DistanceUnit.MM),
                    Math.toDegrees(pinpoint.getHeading(UnnormalizedAngleUnit.RADIANS)));
            telemetry.update();

            boolean aNow = gamepad1.a;
            boolean bNow = gamepad1.b;
            if (aNow && !prevA) {
                stopAllMotors();
                return true;
            }
            if (bNow && !prevB) {
                stopAllMotors();
                return false;
            }
            prevA = aNow;
            prevB = bNow;
            sleep(20);
        }
        stopAllMotors();
        return false;
    }

    private void setTeleOpMecanum(double forward, double strafeRight, double rotateCW) {
        double fl = forward + strafeRight + rotateCW;
        double fr = forward - strafeRight - rotateCW;
        double bl = forward - strafeRight + rotateCW;
        double br = forward + strafeRight - rotateCW;
        double max = Math.max(1.0, Math.max(Math.abs(fl), Math.max(Math.abs(fr), Math.max(Math.abs(bl), Math.abs(br)))));
        motorFL.setPower(fl / max);
        motorFR.setPower(fr / max);
        motorBL.setPower(bl / max);
        motorBR.setPower(br / max);
    }

    private static double applyDeadzone(double val, double deadzone) {
        return Math.abs(val) < deadzone ? 0.0 : val;
    }

    // =========================================================================
    // Low-Level Motion, Bulk-Read & Telemetry Helpers
    // =========================================================================
    private void applySynchronizedPowers(int[] signs, double uBase, int[] dq, double avgSignedTicks) {
        double[] cmds = new double[4];
        double maxAbs = 1.0;
        for (int i = 0; i < 4; i++) {
            double syncErr = signs[i] * avgSignedTicks - dq[i];
            double syncCorr = Range.clip(K_MOTOR_SYNC * syncErr, -MAX_MOTOR_SYNC_CORR, MAX_MOTOR_SYNC_CORR);
            cmds[i] = signs[i] * uBase + syncCorr;
            maxAbs = Math.max(maxAbs, Math.abs(cmds[i]));
        }
        for (int i = 0; i < 4; i++) {
            motors[i].setPower(cmds[i] / maxAbs);
        }
    }

    private void stopAllMotors() {
        if (motors == null) {
            return;
        }
        for (DcMotorEx m : motors) {
            if (m != null) {
                m.setPower(0.0);
            }
        }
    }

    private void clearHubCaches() {
        for (LynxModule module : lynxModules) {
            module.clearBulkCache();
        }
    }

    private double getVoltageScale() {
        double minV = Double.POSITIVE_INFINITY;
        for (VoltageSensor vs : voltageSensors) {
            double v = vs.getVoltage();
            if (v > 6.0 && v < minV) {
                minV = v;
            }
        }
        if (!Double.isFinite(minV)) {
            return 1.0;
        }
        return Range.clip(12.0 / minV, 0.80, 1.35);
    }

    private double getBatteryVoltage() {
        double minV = Double.POSITIVE_INFINITY;
        for (VoltageSensor vs : voltageSensors) {
            double v = vs.getVoltage();
            if (v > 0.0 && v < minV) {
                minV = v;
            }
        }
        return Double.isFinite(minV) ? minV : 0.0;
    }

    private void updatePinpointStrict() {
        for (int attempt = 0; attempt < 5; attempt++) {
            pinpoint.update();
            GoBildaPinpointDriver.DeviceStatus status = pinpoint.getDeviceStatus();
            if (status == GoBildaPinpointDriver.DeviceStatus.READY) {
                return;
            }
            if (status == GoBildaPinpointDriver.DeviceStatus.FAULT_BAD_READ) {
                sleep(5);
                continue;
            }
            throw new CalibrationAbortException("Pinpoint fault: " + status);
        }
        throw new CalibrationAbortException("Pinpoint reported FAULT_BAD_READ 5 consecutive times (check I2C wiring)");
    }

    private void waitUntilSettled(String label) {
        stopAllMotors();
        sleep(SETTLE_MIN_MS);

        ElapsedTime totalTimer = new ElapsedTime();
        ElapsedTime quietTimer = new ElapsedTime();
        SensorSnapshot prev = captureRestSnapshot();

        while (opModeIsActive() && totalTimer.milliseconds() < SETTLE_TIMEOUT_MS) {
            sleep(25);
            SensorSnapshot cur = captureRestSnapshot();
            double omega = Math.abs(pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS));
            boolean still = omega < SETTLE_OMEGA_TOL_RAD_S
                    && cur.rawX == prev.rawX
                    && cur.rawY == prev.rawY
                    && cur.qFL == prev.qFL
                    && cur.qFR == prev.qFR
                    && cur.qBL == prev.qBL
                    && cur.qBR == prev.qBR;
            if (!still) {
                quietTimer.reset();
                prev = cur;
            } else if (quietTimer.milliseconds() >= SETTLE_QUIET_MS) {
                return;
            }
            telemetry.addData("Phase", label);
            telemetry.addData("Settle omega", "%.4f rad/s", omega);
            telemetry.update();
        }
    }

    private SensorSnapshot captureRestSnapshot() {
        clearHubCaches();
        updatePinpointStrict();
        double timeSec = System.nanoTime() * 1e-9;
        return new SensorSnapshot(
                timeSec,
                pinpoint.getEncoderX(),
                pinpoint.getEncoderY(),
                pinpoint.getHeading(UnnormalizedAngleUnit.RADIANS),
                motorFL.getCurrentPosition(),
                motorFR.getCurrentPosition(),
                motorBL.getCurrentPosition(),
                motorBR.getCurrentPosition()
        );
    }

    private void displayFullSummary(PreCalibData preCalib, CalibrationResult res,
                                    SpinVerifyMetrics verify, CornerFlipResult corner) {
        telemetry.addLine("=== CALIBRATION RESULTS (COPY TO CONFIG) ===");
        telemetry.addData("xOffset (X pod, +Left)", "%.3f mm (%.5f in) +/- %.3f mm",
                res.recommendedXOffsetMm, res.recommendedXOffsetMm / MM_PER_INCH, res.recommendedXSeMm);
        telemetry.addData("yOffset (Y pod, +Fwd) ", "%.3f mm (%.5f in) +/- %.3f mm",
                res.recommendedYOffsetMm, res.recommendedYOffsetMm / MM_PER_INCH, res.recommendedYSeMm);
        telemetry.addData("EncoderDirections", "X=%s, Y=%s",
                res.detectedXDirection, res.detectedYDirection);
        telemetry.addData("Estimator Mode", res.usedZeroSpeedExtrapolation
                ? "ZERO-SPEED EXTRAPOLATION (dynamic slip detected!)"
                : "POOLED IR-EIV MLE");

        telemetry.addLine("--- Step 3A: Automated Spin Verification ---");
        telemetry.addData("Verify Verdict", "%s (inferred offset err = %.3f mm | %.4f in)",
                verify.passed ? "PASS" : "WARN",
                verify.meanInferredOffsetErrMm, verify.meanInferredOffsetErrMm / MM_PER_INCH);
        telemetry.addData("Peak 180-deg Radius", "CCW=%.2f mm, CW=%.2f mm",
                verify.ccw.peakRadiusMm, verify.cw.peakRadiusMm);
        telemetry.addData("360-deg Floor Drift", "CCW=%.2f mm, CW=%.2f mm",
                verify.ccw.return360DriftMm, verify.cw.return360DriftMm);

        if (corner != null && corner.valid) {
            telemetry.addLine("--- Step 3B: 180-deg Corner-Flip (Geometric Center) ---");
            telemetry.addData("Corner xOffset", "%.3f mm (%.5f in)",
                    corner.xOffsetMm, corner.xOffsetMm / MM_PER_INCH);
            telemetry.addData("Corner yOffset", "%.3f mm (%.5f in)",
                    corner.yOffsetMm, corner.yOffsetMm / MM_PER_INCH);
            telemetry.addData("Spin Center Shift", "dX(fwd)=%.2f mm, dY(left)=%.2f mm (|d|=%.2f mm)",
                    corner.spinCenterShiftXMm, corner.spinCenterShiftYMm,
                    Math.hypot(corner.spinCenterShiftXMm, corner.spinCenterShiftYMm));
            telemetry.addData("Corner dHeading", "%.2f deg", Math.toDegrees(corner.deltaHeadingRad));
        }

        telemetry.addLine("--- Diagnostics ---");
        telemetry.addData("Pooled MLE (mm)", "xOff=%.3f +/- %.3f | yOff=%.3f +/- %.3f",
                res.pooledXOffsetMm, res.pooledXSeMm, res.pooledYOffsetMm, res.pooledYSeMm);
        if (!Double.isNaN(res.zeroSpeedXOffsetMm)) {
            telemetry.addData("Zero-Speed (mm)", "xOff=%.3f +/- %.3f (z=%.2f) | yOff=%.3f +/- %.3f (z=%.2f)",
                    res.zeroSpeedXOffsetMm, res.zeroSpeedXSeMm, res.speedZScoreX,
                    res.zeroSpeedYOffsetMm, res.zeroSpeedYSeMm, res.speedZScoreY);
        }
        telemetry.addData("CCW-CW Asym (mm)", "dX=%.3f | dY=%.3f", res.ccwCwAsymXMm, res.ccwCwAsymYMm);
        telemetry.addData("Scrub Residual", "max=%.2f mm/turn | rejected=%d/%d | %s",
                res.maxScrubMmPerTurn, res.rejectedSegments, res.totalSegments,
                portsDiagonalSymmetric ? "PORTS_DIAG_OK" : "PORTS_NON_DIAG");
        telemetry.addData("Wheel Scales", "r_w=%.4f mm/tk | ky*r_w=%.4f | R_eff=%.1f mm",
                res.motorForwardMmPerTick, res.refinedStrafeMmPerTick, res.effectiveWheelbaseMm);
        if (!preCalib.skipped) {
            telemetry.addData("Step 1 LR Diag", "eps_LR=%.4f (implied xOff bias %.2f mm) | cross X=%.3f Y=%.3f",
                    res.estimatedEpsLR, res.impliedLRBiasMm, preCalib.xPodCrossRatio, preCalib.yPodCrossRatio);
        }
        telemetry.addData("Pinpoint Health", "FW v%d | CRC=%s | %.0f Hz | tilt=%.2f deg | meanBias=%.4f deg/s",
                pinpointFwVersion, pinpointCrcEnabled ? "ON" : "LOCAL",
                pinpoint.getFrequency(), boardTiltDeg, Math.toDegrees(res.meanGyroBiasRadS));
    }

    // =========================================================================
    // Pure-Java Data Structures & Mathematical Engine (Directly Unit-Testable)
    // =========================================================================
    private static final class CalibrationAbortException extends RuntimeException {
        CalibrationAbortException(String message) {
            super(message);
        }
    }

    static final class SensorSnapshot {
        final double timeSec;
        final int rawX;
        final int rawY;
        final double headingRad;
        final int qFL, qFR, qBL, qBR;

        SensorSnapshot(double timeSec, int rawX, int rawY, double headingRad,
                       int qFL, int qFR, int qBL, int qBR) {
            this.timeSec = timeSec;
            this.rawX = rawX;
            this.rawY = rawY;
            this.headingRad = headingRad;
            this.qFL = qFL;
            this.qFR = qFR;
            this.qBL = qBL;
            this.qBR = qBR;
        }
    }

    private static final class StationaryWindow {
        final SensorSnapshot startSnapshot;
        final SensorSnapshot endSnapshot;
        final double biasRadS;
        final double residualStdRad;

        StationaryWindow(SensorSnapshot startSnapshot, SensorSnapshot endSnapshot,
                         double biasRadS, double residualStdRad) {
            this.startSnapshot = startSnapshot;
            this.endSnapshot = endSnapshot;
            this.biasRadS = biasRadS;
            this.residualStdRad = residualStdRad;
        }
    }

    static final class PreCalibData {
        final boolean skipped;
        final int xRawSign;
        final int yRawSign;
        final double motorForwardMmPerTick;
        final double initialStrafeMmPerTick;
        final double straightYawPerMm; // (dTheta / dSx) averaged over out & back
        final double dSYLeft, dSYRight;
        final double dqStrLeft, dqStrRight;
        final double dThetaStrLeft, dThetaStrRight;
        final double xPodCrossRatio;
        final double yPodCrossRatio;

        private PreCalibData(boolean skipped, int xRawSign, int yRawSign,
                             double motorForwardMmPerTick, double initialStrafeMmPerTick,
                             double straightYawPerMm,
                             double dSYLeft, double dSYRight,
                             double dqStrLeft, double dqStrRight,
                             double dThetaStrLeft, double dThetaStrRight,
                             double xPodCrossRatio, double yPodCrossRatio) {
            this.skipped = skipped;
            this.xRawSign = xRawSign;
            this.yRawSign = yRawSign;
            this.motorForwardMmPerTick = motorForwardMmPerTick;
            this.initialStrafeMmPerTick = initialStrafeMmPerTick;
            this.straightYawPerMm = straightYawPerMm;
            this.dSYLeft = dSYLeft;
            this.dSYRight = dSYRight;
            this.dqStrLeft = dqStrLeft;
            this.dqStrRight = dqStrRight;
            this.dThetaStrLeft = dThetaStrLeft;
            this.dThetaStrRight = dThetaStrRight;
            this.xPodCrossRatio = xPodCrossRatio;
            this.yPodCrossRatio = yPodCrossRatio;
        }

        static PreCalibData skippedFallback(double motorForwardMmPerTick, double strafeMmPerTick) {
            return new PreCalibData(true, +1, +1, motorForwardMmPerTick, strafeMmPerTick,
                    0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        }

        static PreCalibData fromJogs(int xRawSign, int yRawSign,
                                     double dSXFwd, double dSXBack,
                                     double dqFwdPos, double dqFwdNeg,
                                     double dThetaFwd, double dThetaBack,
                                     double dSYLeft, double dSYRight,
                                     double dqStrLeft, double dqStrRight,
                                     double dThetaStrLeft, double dThetaStrRight,
                                     double xPodCrossRatio, double yPodCrossRatio) {
            double denomFwd = Math.max(1e-6, Math.abs(dqFwdPos) + Math.abs(dqFwdNeg));
            double motorFwdMmPerTick = (Math.abs(dSXFwd) + Math.abs(dSXBack)) / denomFwd;

            double denomStr = Math.max(1e-6, Math.abs(dqStrLeft) + Math.abs(dqStrRight));
            double initStrafeMmPerTick = (Math.abs(dSYLeft) + Math.abs(dSYRight)) / denomStr;

            double yawRateFwd = Math.abs(dSXFwd) > 10.0 ? (dThetaFwd / dSXFwd) : 0.0;
            double yawRateBack = Math.abs(dSXBack) > 10.0 ? (dThetaBack / dSXBack) : 0.0;
            double straightYawPerMm = 0.5 * (yawRateFwd + yawRateBack);

            return new PreCalibData(false, xRawSign, yRawSign,
                    motorFwdMmPerTick, initStrafeMmPerTick, straightYawPerMm,
                    dSYLeft, dSYRight, dqStrLeft, dqStrRight, dThetaStrLeft, dThetaStrRight,
                    xPodCrossRatio, yPodCrossRatio);
        }

        double refinedStrafeMmPerTick(double estimatedYOffsetMm) {
            if (skipped) {
                return initialStrafeMmPerTick;
            }
            double denom = Math.abs(dqStrLeft) + Math.abs(dqStrRight);
            if (denom < 10.0) {
                return initialStrafeMmPerTick;
            }
            // dSy = dY_true + yOffset * dTheta => dY_true = dSy - yOffset * dTheta
            double trueYLeft = dSYLeft - estimatedYOffsetMm * dThetaStrLeft;
            double trueYRight = dSYRight - estimatedYOffsetMm * dThetaStrRight;
            double refined = (Math.abs(trueYLeft) + Math.abs(trueYRight)) / denom;
            if (refined <= 0.1 * initialStrafeMmPerTick || refined >= 3.0 * initialStrafeMmPerTick) {
                return initialStrafeMmPerTick;
            }
            return refined;
        }
    }

    static final class SpinSegmentData {
        final int index;
        final int speedBucket; // 0 = low speed, 1 = high speed
        final int dir;         // +1 = CCW, -1 = CW
        final double targetSpeedRadS;
        final double durationSec;
        final int rawXStart, rawXEnd;
        final int rawYStart, rawYEnd;
        final double headingStartRad, headingEndRad;
        final double gyroBiasRadS;
        final double stationaryHeadingNoiseRad;
        final int dqFL, dqFR, dqBL, dqBR;

        SpinSegmentData(int index, int speedBucket, int dir, double targetSpeedRadS, double durationSec,
                        int rawXStart, int rawXEnd, int rawYStart, int rawYEnd,
                        double headingStartRad, double headingEndRad,
                        double gyroBiasRadS, double stationaryHeadingNoiseRad,
                        int dqFL, int dqFR, int dqBL, int dqBR) {
            this.index = index;
            this.speedBucket = speedBucket;
            this.dir = dir;
            this.targetSpeedRadS = targetSpeedRadS;
            this.durationSec = durationSec;
            this.rawXStart = rawXStart;
            this.rawXEnd = rawXEnd;
            this.rawYStart = rawYStart;
            this.rawYEnd = rawYEnd;
            this.headingStartRad = headingStartRad;
            this.headingEndRad = headingEndRad;
            this.gyroBiasRadS = gyroBiasRadS;
            this.stationaryHeadingNoiseRad = stationaryHeadingNoiseRad;
            this.dqFL = dqFL;
            this.dqFR = dqFR;
            this.dqBL = dqBL;
            this.dqBR = dqBR;
        }
    }

    static final class CalibrationConfig {
        final double podTicksPerMm;
        final double gyroArwRadPerSqrtSec;
        final double gyroRrwRadPerSec32;
        final double slipVarMm2PerRad;
        final double scrubRejectMmPerTurn;
        final double dynamicSlipZThreshold;
        final double verifyPassToleranceMm;

        CalibrationConfig(double podTicksPerMm, double gyroArwRadPerSqrtSec,
                          double gyroRrwRadPerSec32, double slipVarMm2PerRad,
                          double scrubRejectMmPerTurn, double dynamicSlipZThreshold,
                          double verifyPassToleranceMm) {
            this.podTicksPerMm = podTicksPerMm;
            this.gyroArwRadPerSqrtSec = gyroArwRadPerSqrtSec;
            this.gyroRrwRadPerSec32 = gyroRrwRadPerSec32;
            this.slipVarMm2PerRad = slipVarMm2PerRad;
            this.scrubRejectMmPerTurn = scrubRejectMmPerTurn;
            this.dynamicSlipZThreshold = dynamicSlipZThreshold;
            this.verifyPassToleranceMm = verifyPassToleranceMm;
        }

        static CalibrationConfig defaults() {
            return new CalibrationConfig(
                    SWINGARM_TICKS_PER_MM,
                    1.0e-3,   // ~0.057 deg/sqrt(s) conservative MEMS ARW
                    5.0e-5,   // conservative in-run bias random walk
                    0.25,     // (0.5 mm)^2/rad random foam-tile slip walk
                    20.0,     // reject segment if scrub exceeds 20 mm per full turn
                    2.0,      // 2-sigma threshold to flag dynamic speed-dependent slip
                    1.5       // Step 3A verification PASS threshold (mm)
            );
        }
    }

    static final class CalibrationResult {
        final GoBildaPinpointDriver.EncoderDirection detectedXDirection;
        final GoBildaPinpointDriver.EncoderDirection detectedYDirection;

        final double recommendedXOffsetMm;
        final double recommendedYOffsetMm;
        final double recommendedXSeMm;
        final double recommendedYSeMm;
        final boolean usedZeroSpeedExtrapolation;

        final double pooledXOffsetMm, pooledXSeMm;
        final double pooledYOffsetMm, pooledYSeMm;
        final double zeroSpeedXOffsetMm, zeroSpeedXSeMm;
        final double zeroSpeedYOffsetMm, zeroSpeedYSeMm;
        final double speedZScoreX, speedZScoreY;
        final double ccwCwAsymXMm, ccwCwAsymYMm;

        final double motorForwardMmPerTick;
        final double refinedStrafeMmPerTick;
        final double effectiveWheelbaseMm;
        final double estimatedEpsLR;
        final double impliedLRBiasMm;
        final double maxScrubMmPerTurn;
        final double meanGyroBiasRadS;
        final int totalSegments;
        final int rejectedSegments;

        CalibrationResult(GoBildaPinpointDriver.EncoderDirection detectedXDirection,
                          GoBildaPinpointDriver.EncoderDirection detectedYDirection,
                          double recommendedXOffsetMm, double recommendedYOffsetMm,
                          double recommendedXSeMm, double recommendedYSeMm,
                          boolean usedZeroSpeedExtrapolation,
                          double pooledXOffsetMm, double pooledXSeMm,
                          double pooledYOffsetMm, double pooledYSeMm,
                          double zeroSpeedXOffsetMm, double zeroSpeedXSeMm,
                          double zeroSpeedYOffsetMm, double zeroSpeedYSeMm,
                          double speedZScoreX, double speedZScoreY,
                          double ccwCwAsymXMm, double ccwCwAsymYMm,
                          double motorForwardMmPerTick, double refinedStrafeMmPerTick,
                          double effectiveWheelbaseMm, double estimatedEpsLR, double impliedLRBiasMm,
                          double maxScrubMmPerTurn, double meanGyroBiasRadS,
                          int totalSegments, int rejectedSegments) {
            this.detectedXDirection = detectedXDirection;
            this.detectedYDirection = detectedYDirection;
            this.recommendedXOffsetMm = recommendedXOffsetMm;
            this.recommendedYOffsetMm = recommendedYOffsetMm;
            this.recommendedXSeMm = recommendedXSeMm;
            this.recommendedYSeMm = recommendedYSeMm;
            this.usedZeroSpeedExtrapolation = usedZeroSpeedExtrapolation;
            this.pooledXOffsetMm = pooledXOffsetMm;
            this.pooledXSeMm = pooledXSeMm;
            this.pooledYOffsetMm = pooledYOffsetMm;
            this.pooledYSeMm = pooledYSeMm;
            this.zeroSpeedXOffsetMm = zeroSpeedXOffsetMm;
            this.zeroSpeedXSeMm = zeroSpeedXSeMm;
            this.zeroSpeedYOffsetMm = zeroSpeedYOffsetMm;
            this.zeroSpeedYSeMm = zeroSpeedYSeMm;
            this.speedZScoreX = speedZScoreX;
            this.speedZScoreY = speedZScoreY;
            this.ccwCwAsymXMm = ccwCwAsymXMm;
            this.ccwCwAsymYMm = ccwCwAsymYMm;
            this.motorForwardMmPerTick = motorForwardMmPerTick;
            this.refinedStrafeMmPerTick = refinedStrafeMmPerTick;
            this.effectiveWheelbaseMm = effectiveWheelbaseMm;
            this.estimatedEpsLR = estimatedEpsLR;
            this.impliedLRBiasMm = impliedLRBiasMm;
            this.maxScrubMmPerTurn = maxScrubMmPerTurn;
            this.meanGyroBiasRadS = meanGyroBiasRadS;
            this.totalSegments = totalSegments;
            this.rejectedSegments = rejectedSegments;
        }
    }

    static final class SingleTurnVerify {
        final int dir;
        final double peakRadiusMm;
        final double return360DriftMm;
        final double inferredOffsetErrXMm;
        final double inferredOffsetErrYMm;
        final double inferredOffsetErrMagMm;

        SingleTurnVerify(int dir, double peakRadiusMm, double return360DriftMm,
                         double inferredOffsetErrXMm, double inferredOffsetErrYMm) {
            this.dir = dir;
            this.peakRadiusMm = peakRadiusMm;
            this.return360DriftMm = return360DriftMm;
            this.inferredOffsetErrXMm = inferredOffsetErrXMm;
            this.inferredOffsetErrYMm = inferredOffsetErrYMm;
            this.inferredOffsetErrMagMm = Math.hypot(inferredOffsetErrXMm, inferredOffsetErrYMm);
        }
    }

    static final class SpinVerifyMetrics {
        final SingleTurnVerify ccw;
        final SingleTurnVerify cw;
        final double meanInferredOffsetErrMm;
        final boolean passed;

        SpinVerifyMetrics(SingleTurnVerify ccw, SingleTurnVerify cw, double passToleranceMm) {
            this.ccw = ccw;
            this.cw = cw;
            this.meanInferredOffsetErrMm = 0.5 * (ccw.inferredOffsetErrMagMm + cw.inferredOffsetErrMagMm);
            this.passed = this.meanInferredOffsetErrMm < passToleranceMm;
        }
    }

    static final class CornerFlipResult {
        final boolean valid;
        final double xOffsetMm;
        final double yOffsetMm;
        final double deltaHeadingRad;
        final double spinCenterShiftXMm; // Spin center forward shift relative to geometric center
        final double spinCenterShiftYMm; // Spin center left shift relative to geometric center

        CornerFlipResult(boolean valid, double xOffsetMm, double yOffsetMm,
                         double deltaHeadingRad, double spinCenterShiftXMm, double spinCenterShiftYMm) {
            this.valid = valid;
            this.xOffsetMm = xOffsetMm;
            this.yOffsetMm = yOffsetMm;
            this.deltaHeadingRad = deltaHeadingRad;
            this.spinCenterShiftXMm = spinCenterShiftXMm;
            this.spinCenterShiftYMm = spinCenterShiftYMm;
        }
    }

    /**
     * Pure-Java mathematical engine containing all kinematic, regression, IR-EIV MLE,
     * dynamic-slip extrapolation, and verification algorithms.
     */
    static final class CalibrationMath {

        private CalibrationMath() {
        }

        private static final class AxisEstimate {
            final double offsetMm;
            final double seMm;

            AxisEstimate(double offsetMm, double seMm) {
                this.offsetMm = offsetMm;
                this.seMm = seMm;
            }
        }

        private static final class ProcessedSegment {
            final SpinSegmentData raw;
            final double dThetaRad;
            final double absOmegaRadS;
            final double zXMm;
            final double zYMm;
            final double varThetaRad2;
            final double varZBaseMm2;
            final double scrubMmPerTurn;
            final double dqRotCCW;

            ProcessedSegment(SpinSegmentData raw, double dThetaRad, double absOmegaRadS,
                             double zXMm, double zYMm, double varThetaRad2, double varZBaseMm2,
                             double scrubMmPerTurn, double dqRotCCW) {
                this.raw = raw;
                this.dThetaRad = dThetaRad;
                this.absOmegaRadS = absOmegaRadS;
                this.zXMm = zXMm;
                this.zYMm = zYMm;
                this.varThetaRad2 = varThetaRad2;
                this.varZBaseMm2 = varZBaseMm2;
                this.scrubMmPerTurn = scrubMmPerTurn;
                this.dqRotCCW = dqRotCCW;
            }
        }

        /**
         * Ordinary linear regression of headings vs. times during a stationary bias window.
         *
         * @return {@code [slopeRadPerSec, residualStdRad]}
         */
        static double[] linearRegressionSlopeAndStd(List<Double> times, List<Double> values) {
            int n = Math.min(times.size(), values.size());
            if (n < 2) {
                return new double[]{0.0, 0.0};
            }
            double sumT = 0.0;
            double sumY = 0.0;
            for (int i = 0; i < n; i++) {
                sumT += times.get(i);
                sumY += values.get(i);
            }
            double meanT = sumT / n;
            double meanY = sumY / n;

            double sTT = 0.0;
            double sTY = 0.0;
            for (int i = 0; i < n; i++) {
                double dt = times.get(i) - meanT;
                double dy = values.get(i) - meanY;
                sTT += dt * dt;
                sTY += dt * dy;
            }
            if (sTT <= 1e-12) {
                return new double[]{0.0, 0.0};
            }
            double slope = sTY / sTT;
            double intercept = meanY - slope * meanT;

            double sse = 0.0;
            for (int i = 0; i < n; i++) {
                double r = values.get(i) - (intercept + slope * times.get(i));
                sse += r * r;
            }
            double std = n > 2 ? Math.sqrt(sse / (n - 2)) : 0.0;
            return new double[]{slope, std};
        }

        /**
         * Full calibration solver: Hadamard motor kinematics, scrub filtering, 1-pass strafe-scale
         * bootstrap, bias-corrected IR-EIV MLE, CCW/CW asymmetry, and 2-speed dynamic-slip test.
         */
        static CalibrationResult solve(PreCalibData preCalib, List<SpinSegmentData> rawSegments,
                                       CalibrationConfig cfg) {
            if (rawSegments == null || rawSegments.isEmpty()) {
                throw new IllegalArgumentException("At least one spin segment is required.");
            }

            // Pass 1: process using initial strafe scale to obtain preliminary yOffset
            List<ProcessedSegment> pass1All = processSegments(
                    preCalib, rawSegments, preCalib.initialStrafeMmPerTick, cfg);
            List<ProcessedSegment> pass1Valid = filterByScrub(pass1All, cfg.scrubRejectMmPerTurn);
            AxisEstimate prelimY = estimateAxisIrEivMle(pass1Valid, false);

            // Pass 2: refine strafe scale using preliminary yOffset (removes strafe-yaw coupling)
            double refinedStrafeScale = preCalib.refinedStrafeMmPerTick(prelimY.offsetMm);
            List<ProcessedSegment> all = processSegments(preCalib, rawSegments, refinedStrafeScale, cfg);
            List<ProcessedSegment> valid = filterByScrub(all, cfg.scrubRejectMmPerTurn);

            double maxScrubPerTurn = 0.0;
            double sumBias = 0.0;
            for (ProcessedSegment s : all) {
                maxScrubPerTurn = Math.max(maxScrubPerTurn, s.scrubMmPerTurn);
                sumBias += s.raw.gyroBiasRadS;
            }
            double meanGyroBias = sumBias / all.size();
            int rejectedCount = all.size() - valid.size();

            // Effective wheelbase R_eff = r_w * |dqRotCCW| / |dTheta|
            double sumRotLinear = 0.0;
            double sumAbsTheta = 0.0;
            for (ProcessedSegment s : valid) {
                sumRotLinear += Math.abs(preCalib.motorForwardMmPerTick * s.dqRotCCW);
                sumAbsTheta += Math.abs(s.dThetaRad);
            }
            double rEffMm = sumAbsTheta > 1e-6 ? (sumRotLinear / sumAbsTheta) : 0.0;
            double epsLR = rEffMm * preCalib.straightYawPerMm;
            double impliedLRBiasMm = -rEffMm * epsLR;

            // Pooled IR-EIV MLE over all valid segments
            AxisEstimate pooledX = estimateAxisIrEivMle(valid, true);
            AxisEstimate pooledY = estimateAxisIrEivMle(valid, false);

            // CCW vs CW asymmetry diagnostics
            List<ProcessedSegment> ccwSegs = filterByDir(valid, +1);
            List<ProcessedSegment> cwSegs = filterByDir(valid, -1);
            double asymX = 0.0;
            double asymY = 0.0;
            if (!ccwSegs.isEmpty() && !cwSegs.isEmpty()) {
                asymX = 0.5 * (estimateAxisIrEivMle(ccwSegs, true).offsetMm
                        - estimateAxisIrEivMle(cwSegs, true).offsetMm);
                asymY = 0.5 * (estimateAxisIrEivMle(ccwSegs, false).offsetMm
                        - estimateAxisIrEivMle(cwSegs, false).offsetMm);
            }

            // Per-speed IR-EIV MLE & dynamic-slip z-test / zero-speed extrapolation
            List<ProcessedSegment> lowSegs = filterBySpeedBucket(valid, 0);
            List<ProcessedSegment> highSegs = filterBySpeedBucket(valid, 1);

            double zeroX = Double.NaN, zeroXSe = Double.NaN, zX = 0.0;
            double zeroY = Double.NaN, zeroYSe = Double.NaN, zY = 0.0;
            boolean useZeroSpeedX = false;
            boolean useZeroSpeedY = false;

            if (hasBothDirections(lowSegs) && hasBothDirections(highSegs)) {
                double w1 = meanAbsOmega(lowSegs);
                double w2 = meanAbsOmega(highSegs);
                if (w2 - w1 > 0.25) {
                    AxisEstimate lowX = estimateAxisIrEivMle(lowSegs, true);
                    AxisEstimate highX = estimateAxisIrEivMle(highSegs, true);
                    AxisEstimate lowY = estimateAxisIrEivMle(lowSegs, false);
                    AxisEstimate highY = estimateAxisIrEivMle(highSegs, false);

                    double denom = w2 - w1;
                    zeroX = (w2 * lowX.offsetMm - w1 * highX.offsetMm) / denom;
                    zeroXSe = Math.hypot(w2 * lowX.seMm, w1 * highX.seMm) / denom;
                    zX = Math.abs(highX.offsetMm - lowX.offsetMm) / Math.max(1e-9, Math.hypot(lowX.seMm, highX.seMm));

                    zeroY = (w2 * lowY.offsetMm - w1 * highY.offsetMm) / denom;
                    zeroYSe = Math.hypot(w2 * lowY.seMm, w1 * highY.seMm) / denom;
                    zY = Math.abs(highY.offsetMm - lowY.offsetMm) / Math.max(1e-9, Math.hypot(lowY.seMm, highY.seMm));

                    useZeroSpeedX = zX > cfg.dynamicSlipZThreshold;
                    useZeroSpeedY = zY > cfg.dynamicSlipZThreshold;
                }
            }

            boolean useZeroSpeed = useZeroSpeedX || useZeroSpeedY;
            double recX = useZeroSpeedX && !Double.isNaN(zeroX) ? zeroX : pooledX.offsetMm;
            double recXSe = useZeroSpeedX && !Double.isNaN(zeroXSe) ? zeroXSe : pooledX.seMm;
            double recY = useZeroSpeedY && !Double.isNaN(zeroY) ? zeroY : pooledY.offsetMm;
            double recYSe = useZeroSpeedY && !Double.isNaN(zeroYSe) ? zeroYSe : pooledY.seMm;

            GoBildaPinpointDriver.EncoderDirection xDir = preCalib.xRawSign >= 0
                    ? GoBildaPinpointDriver.EncoderDirection.FORWARD
                    : GoBildaPinpointDriver.EncoderDirection.REVERSED;
            GoBildaPinpointDriver.EncoderDirection yDir = preCalib.yRawSign >= 0
                    ? GoBildaPinpointDriver.EncoderDirection.FORWARD
                    : GoBildaPinpointDriver.EncoderDirection.REVERSED;

            return new CalibrationResult(
                    xDir, yDir,
                    recX, recY, recXSe, recYSe, useZeroSpeed,
                    pooledX.offsetMm, pooledX.seMm,
                    pooledY.offsetMm, pooledY.seMm,
                    zeroX, zeroXSe, zeroY, zeroYSe, zX, zY,
                    asymX, asymY,
                    preCalib.motorForwardMmPerTick, refinedStrafeScale,
                    rEffMm, epsLR, impliedLRBiasMm,
                    maxScrubPerTurn, meanGyroBias,
                    all.size(), rejectedCount
            );
        }

        private static List<ProcessedSegment> processSegments(
                PreCalibData preCalib, List<SpinSegmentData> rawSegments,
                double strafeMmPerTick, CalibrationConfig cfg) {
            double podMmPerTick = 1.0 / cfg.podTicksPerMm;
            double motMmPerTick = preCalib.motorForwardMmPerTick;
            double varQuantMm2 = (podMmPerTick * podMmPerTick) / 6.0
                    + (motMmPerTick * motMmPerTick) / 24.0;

            List<ProcessedSegment> out = new ArrayList<>(rawSegments.size());
            for (SpinSegmentData s : rawSegments) {
                double dTheta = (s.headingEndRad - s.headingStartRad) - s.gyroBiasRadS * s.durationSec;
                double absTheta = Math.max(1e-6, Math.abs(dTheta));
                double absOmega = absTheta / Math.max(1e-3, s.durationSec);

                double dSX = preCalib.xRawSign * (s.rawXEnd - s.rawXStart) / cfg.podTicksPerMm;
                double dSY = preCalib.yRawSign * (s.rawYEnd - s.rawYStart) / cfg.podTicksPerMm;

                // Hadamard Mecanum forward kinematics
                double dqFwd = 0.25 * (s.dqFL + s.dqFR + s.dqBL + s.dqBR);
                double dqStrLeft = 0.25 * (-s.dqFL + s.dqFR + s.dqBL - s.dqBR);
                double dqRotCCW = 0.25 * (-s.dqFL + s.dqFR - s.dqBL + s.dqBR);
                double dqScrub = 0.25 * (s.dqFL + s.dqFR - s.dqBL - s.dqBR);

                double dXMec = motMmPerTick * dqFwd;
                double dYMec = strafeMmPerTick * dqStrLeft;
                double zX = dSX - dXMec;
                double zY = dSY - dYMec;

                double turns = absTheta / (2.0 * Math.PI);
                double scrubPerTurn = Math.abs(motMmPerTick * dqScrub) / Math.max(0.25, turns);

                double t = Math.max(1e-3, s.durationSec);
                double endpointNoise = Math.max(1e-5, s.stationaryHeadingNoiseRad);
                double varTheta = cfg.gyroArwRadPerSqrtSec * cfg.gyroArwRadPerSqrtSec * t
                        + (1.0 / 3.0) * cfg.gyroRrwRadPerSec32 * cfg.gyroRrwRadPerSec32 * t * t * t
                        + 2.0 * endpointNoise * endpointNoise;
                double varZBase = varQuantMm2 + cfg.slipVarMm2PerRad * absTheta;

                out.add(new ProcessedSegment(s, dTheta, absOmega, zX, zY, varTheta, varZBase,
                        scrubPerTurn, dqRotCCW));
            }
            return out;
        }

        private static List<ProcessedSegment> filterByScrub(List<ProcessedSegment> all, double maxScrubPerTurn) {
            List<ProcessedSegment> kept = new ArrayList<>(all.size());
            for (ProcessedSegment s : all) {
                if (s.scrubMmPerTurn <= maxScrubPerTurn && Math.abs(s.dThetaRad) > 0.5) {
                    kept.add(s);
                }
            }
            // Never discard everything; fall back to all nonzero segments if all tripped threshold
            if (kept.size() < 2) {
                return all;
            }
            return kept;
        }

        /**
         * Bias-corrected Iteratively Reweighted Errors-in-Variables MLE:
         *   For X pod: z_X = -o_x * dTheta  => o_x = -sum(w * dTheta * z_X) / sum(w * (dTheta^2 - varTheta))
         *   For Y pod: z_Y = +o_y * dTheta  => o_y = +sum(w * dTheta * z_Y) / sum(w * (dTheta^2 - varTheta))
         */
        private static AxisEstimate estimateAxisIrEivMle(List<ProcessedSegment> segments, boolean isXAxis) {
            double sign = isXAxis ? -1.0 : +1.0;
            double oHat = 0.0;
            double fisherInfo = 1.0;

            for (int iter = 0; iter < 4; iter++) {
                double num = 0.0;
                double den = 0.0;
                fisherInfo = 0.0;

                for (ProcessedSegment s : segments) {
                    double z = isXAxis ? s.zXMm : s.zYMm;
                    double v = s.varZBaseMm2 + oHat * oHat * s.varThetaRad2;
                    double w = 1.0 / Math.max(1e-9, v);

                    double dTheta2Corr = Math.max(1e-6, s.dThetaRad * s.dThetaRad - s.varThetaRad2);
                    num += w * s.dThetaRad * z;
                    den += w * dTheta2Corr;
                    fisherInfo += w * dTheta2Corr;
                }
                oHat = sign * (num / Math.max(1e-9, den));
            }

            double analyticalVar = 1.0 / Math.max(1e-12, fisherInfo);

            // Conservative empirical variance inflation via reduced chi-squared when df >= 1
            if (segments.size() >= 2) {
                double chi2 = 0.0;
                for (ProcessedSegment s : segments) {
                    double z = isXAxis ? s.zXMm : s.zYMm;
                    double pred = isXAxis ? (-oHat * s.dThetaRad) : (+oHat * s.dThetaRad);
                    double r = z - pred;
                    double v = s.varZBaseMm2 + oHat * oHat * s.varThetaRad2;
                    chi2 += (r * r) / Math.max(1e-9, v);
                }
                double reducedChi2 = chi2 / (segments.size() - 1);
                if (reducedChi2 > 1.0) {
                    analyticalVar *= reducedChi2;
                }
            }

            return new AxisEstimate(oHat, Math.sqrt(analyticalVar));
        }

        private static List<ProcessedSegment> filterByDir(List<ProcessedSegment> segs, int dir) {
            List<ProcessedSegment> out = new ArrayList<>();
            for (ProcessedSegment s : segs) {
                if (s.raw.dir == dir) {
                    out.add(s);
                }
            }
            return out;
        }

        private static List<ProcessedSegment> filterBySpeedBucket(List<ProcessedSegment> segs, int bucket) {
            List<ProcessedSegment> out = new ArrayList<>();
            for (ProcessedSegment s : segs) {
                if (s.raw.speedBucket == bucket) {
                    out.add(s);
                }
            }
            return out;
        }

        private static boolean hasBothDirections(List<ProcessedSegment> segs) {
            boolean hasCcw = false;
            boolean hasCw = false;
            for (ProcessedSegment s : segs) {
                if (s.raw.dir > 0) hasCcw = true;
                if (s.raw.dir < 0) hasCw = true;
            }
            return hasCcw && hasCw;
        }

        private static double meanAbsOmega(List<ProcessedSegment> segs) {
            double sum = 0.0;
            for (ProcessedSegment s : segs) {
                sum += s.absOmegaRadS;
            }
            return sum / Math.max(1, segs.size());
        }

        /**
         * Analyzes a single 360-deg verification turn sample list of {@code [xMm, yMm, relThetaRad]}.
         * Uses P(180 deg) - 0.5 * P(360 deg) = 2 * [e_y, e_x]^T to isolate residual offset error
         * from linear world-frame robot drift.
         */
        static SingleTurnVerify analyzeVerificationTurn(List<double[]> samples, int dir) {
            if (samples == null || samples.isEmpty()) {
                return new SingleTurnVerify(dir, 0.0, 0.0, 0.0, 0.0);
            }
            double peakRadius = 0.0;
            double best180Err = Double.POSITIVE_INFINITY;
            double x180 = 0.0, y180 = 0.0;
            double target180 = dir * Math.PI;

            for (double[] p : samples) {
                double r = Math.hypot(p[0], p[1]);
                if (r > peakRadius) {
                    peakRadius = r;
                }
                double angleDiff = Math.abs(p[2] - target180);
                if (angleDiff < best180Err) {
                    best180Err = angleDiff;
                    x180 = p[0];
                    y180 = p[1];
                }
            }
            double[] last = samples.get(samples.size() - 1);
            double x360 = last[0];
            double y360 = last[1];
            double drift360 = Math.hypot(x360, y360);

            // At 180 deg: P_hat(pi) = 0.5 * P_drift(2*pi) + 2 * [e_y, e_x]^T
            double errY = 0.5 * (x180 - 0.5 * x360);
            double errX = 0.5 * (y180 - 0.5 * y360);
            return new SingleTurnVerify(dir, peakRadius, drift360, errX, errY);
        }

        static SpinVerifyMetrics combineSpinVerification(SingleTurnVerify ccw, SingleTurnVerify cw) {
            return new SpinVerifyMetrics(ccw, cw, CalibrationConfig.defaults().verifyPassToleranceMm);
        }

        /**
         * Exact 180-deg corner-flip solver from Eq. (1) with Pinpoint offsets set to (0, 0):
         *   P_pods(1) - P_pods(0) = (R(theta1) - R(theta0)) * [yOffset, xOffset]^T
         */
        static CornerFlipResult solveCornerFlip(double x0, double y0, double theta0,
                                                double x1, double y1, double theta1,
                                                double spinXOffsetMm, double spinYOffsetMm) {
            double dTheta = theta1 - theta0;
            double normAbs = Math.abs(normalizeRadians(dTheta));
            if (normAbs < Math.toRadians(170.0)) {
                return new CornerFlipResult(false, Double.NaN, Double.NaN, dTheta, Double.NaN, Double.NaN);
            }

            double c0 = Math.cos(theta0), s0 = Math.sin(theta0);
            double c1 = Math.cos(theta1), s1 = Math.sin(theta1);

            // A = R(theta1) - R(theta0)
            double a00 = c1 - c0;
            double a01 = -(s1 - s0);
            double a10 = s1 - s0;
            double a11 = c1 - c0;

            double det = a00 * a11 - a01 * a10;
            if (Math.abs(det) < 1e-6) {
                return new CornerFlipResult(false, Double.NaN, Double.NaN, dTheta, Double.NaN, Double.NaN);
            }

            double dx = x1 - x0;
            double dy = y1 - y0;

            double yOffsetMm = (a11 * dx - a01 * dy) / det;
            double xOffsetMm = (-a10 * dx + a00 * dy) / det;

            // Spin center location relative to geometric bumper center O_geom:
            //   x_ICR = o_y(geom) - o_y(spin),  y_ICR = o_x(geom) - o_x(spin)
            double shiftXMm = yOffsetMm - spinYOffsetMm;
            double shiftYMm = xOffsetMm - spinXOffsetMm;

            return new CornerFlipResult(true, xOffsetMm, yOffsetMm, dTheta, shiftXMm, shiftYMm);
        }

        static double normalizeRadians(double angleRad) {
            double wrapped = angleRad % (2.0 * Math.PI);
            if (wrapped > Math.PI) wrapped -= 2.0 * Math.PI;
            if (wrapped <= -Math.PI) wrapped += 2.0 * Math.PI;
            return wrapped;
        }
    }
}
