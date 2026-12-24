package org.technodot.ftc.twentysix.tests;

import com.qualcomm.hardware.digitalchickenlabs.OctoQuad;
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
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;

/**
 * Self-contained autonomous IMU heading-scalar calibration & closed-loop verification OpMode for:
 * <ul>
 *   <li>DigitalChickenLabs OctoQuad FTC Edition MK2 ({@code "octoquad"}, FW v3.x, LSM6DSV16X @ 1.92 kHz)</li>
 *   <li>goBILDA Pinpoint V2 Odometry Computer ({@code "pinpoint"}, FW v3+, factory-calibrated to +/-20 ppm)</li>
 *   <li>4-motor Mecanum drivetrain on REV Control Hub ports 0-3 (autonomous in-place spins)</li>
 * </ul>
 *
 * <p>Hardware safety invariants:
 * <ul>
 *   <li><b>Never writes to OctoQuad flash</b> ({@code saveParametersToFlash()} is never called), and
 *       never alters channel bank configs, encoder directions, velocity intervals, or PWM parameters
 *       owned by {@code DeviceOctoQuad}/{@code DeviceEncoder}. Outputs copy-paste values to Driver
 *       Station telemetry and {@code RobotLog}.</li>
 *   <li>Handles Pinpoint V2 with odometry pods unplugged ({@code FAULT_NO_PODS_DETECTED} /
 *       {@code FAULT_X/Y_POD_NOT_DETECTED}) while strictly rejecting {@code CALIBRATING},
 *       {@code NOT_READY}, {@code FAULT_IMU_RUNAWAY}, {@code FAULT_BAD_READ}, NaN, or invalid loop time.</li>
 *   <li>Uses Pinpoint V2 FW v3+ hardware CRC8 bulk reads plus {@code PITCH}/{@code ROLL} tilt
 *       telemetry, and OctoQuad PROFIBUS CRC16 with wrap-gap integrity guarding.</li>
 * </ul>
 *
 * <p>Metrology &amp; statistical optimality:
 * <ol>
 *   <li><b>Stage 1 (Init &amp; Continuous-Bias Settle):</b> Sets OctoQuad RAM scalar to {@code 1.0f},
 *       recalibrates both IMUs, waits for OctoQuad's 10 s continuous bias calibration to settle while
 *       stationary, and characterizes Pinpoint V2 static board tilt {@code phi_PP}.</li>
 *   <li><b>Stage 2 (8-Segment 3:1 Palindromic Multi-Speed Spin Sequence):</b> Executes
 *       {@code (+L, -L, -H, +H, +H, -H, -L, +L)} with {@code omega_H = 3 * omega_L} and
 *       {@code N_H = 3 * N_L} so every segment has matched Allan-optimal duration {@code T}.
 *       Stationary-to-stationary endpoint sampling eliminates I2C timestamp skew and filter group-delay
 *       mismatch identically ({@code omega * dt_skew == 0}). The 3:1 palindromic geometry renders the
 *       Fisher Information Matrix block-diagonal against constant bias ({@code b0}), linear thermal
 *       drift ({@code b1*t}), and quadratic thermal drift ({@code b2*t^2}) while canceling CW/CCW
 *       scale asymmetry and centripetal g-sensitivity. Solved via exact Profile Errors-in-Variables
 *       MLE (York/Deming) attaining the Cramér-Rao Lower Bound (~3-6 ppm stochastic SE, well below
 *       Pinpoint's 20 ppm factory reference floor).</li>
 *   <li><b>Stage 3 (Hands-Free Closed-Loop Verification):</b> Writes {@code (float) recommendedScalar}
 *       to OctoQuad RAM, resets/settles the localizer, runs a bidirectional CCW+CW verification pair,
 *       and verifies residual scale error and sign convention empirically on hardware.</li>
 * </ol>
 */
@TeleOp(name = "CalibrateOctoQuadHeading", group = "TechnoCode")
public class CalibrateOctoQuadHeading extends LinearOpMode {

    private static final String TAG = "CalibrateOQHeading";

    // =========================================================================
    // Hardware Configuration (matches DeviceDrive & CalibrateOdometryOffsets)
    // =========================================================================
    private static final String OCTOQUAD_NAME = "octoquad";
    private static final String PINPOINT_NAME = "pinpoint";
    private static final String MOTOR_FL_NAME = "motorFrontLeft";   // FORWARD, Port 0
    private static final String MOTOR_FR_NAME = "motorFrontRight";  // FORWARD, Port 1
    private static final String MOTOR_BL_NAME = "motorBackLeft";    // FORWARD, Port 2
    private static final String MOTOR_BR_NAME = "motorBackRight";   // REVERSE, Port 3

    private static final DcMotorSimple.Direction DIR_FL = DcMotorSimple.Direction.FORWARD;
    private static final DcMotorSimple.Direction DIR_FR = DcMotorSimple.Direction.FORWARD;
    private static final DcMotorSimple.Direction DIR_BL = DcMotorSimple.Direction.FORWARD;
    private static final DcMotorSimple.Direction DIR_BR = DcMotorSimple.Direction.REVERSE;

    // Exact OctoQuad MK2 register quantization (Datasheet Rev 3.0C §6.5.9: int16 = rad * 5000)
    static final double OCTOQUAD_HEADING_LSB_RAD = 1.0 / 5000.0; // 0.0002 rad = 0.011459 deg
    // Max safe inter-sample heading step for unambiguous [-pi, +pi] unwrapping (60 deg << 180 deg)
    static final double MAX_SAFE_UNWRAP_STEP_RAD = Math.PI / 3.0;

    // =========================================================================
    // Motion & Timing Parameters
    // =========================================================================
    private enum PrecisionPreset {
        FAST("FAST (16 turns)", 1, 3),
        STANDARD("STANDARD (32 turns)", 2, 6),
        ULTRA("ULTRA (48 turns)", 3, 9);

        final String label;
        final int lowTurns;
        final int highTurns;

        PrecisionPreset(String label, int lowTurns, int highTurns) {
            this.label = label;
            this.lowTurns = lowTurns;
            this.highTurns = highTurns;
        }

        int totalTurns() {
            return 4 * (lowTurns + highTurns);
        }
    }

    private static final double[] HIGH_SPEED_OPTIONS_RAD_S = {2.4, 2.7, 3.0, 3.3, 3.6};

    private static final double SPIN_ACCEL_RAD_S2 = 2.0;
    private static final double SPIN_DECEL_RAD_S2 = 2.0;
    private static final double OMEGA_MIN_RAD_S = 0.25;
    private static final double OMEGA_STOP_TOL_RAD = 0.025;
    private static final double SPIN_MAX_POWER = 0.65;

    // Cross-coupled 4-motor encoder sync keeps the robot spinning cleanly in place
    private static final double K_MOTOR_SYNC = 0.0025;
    private static final double MAX_MOTOR_SYNC_CORR = 0.08;

    // Angular velocity PI + adaptive kV feedforward
    private static final double SPIN_KS_INIT = 0.06;
    private static final double SPIN_KV_INIT = 0.11;
    private static final double SPIN_KP = 0.14;
    private static final double SPIN_KI = 0.35;
    private static final double SPIN_INTEGRAL_CLAMP = 0.20;

    // Continuous bias calibration settle (matches DigitalChickenLabs HeadingScalarCalibrator.java)
    private static final double OCTOQUAD_CONT_CAL_SETTLE_SEC = 10.0;
    private static final double INIT_BUMP_OMEGA_TOL_RAD_S = 0.03;

    // Stationary window & zero-velocity settling gates
    private static final double STATIONARY_WINDOW_SEC = 1.5;
    private static final long SETTLE_MIN_MS = 300L;
    private static final long SETTLE_QUIET_MS = 160L;
    private static final long SETTLE_TIMEOUT_MS = 2500L;
    private static final double SETTLE_OMEGA_TOL_RAD_S = 0.012;
    private static final double STALL_TIMEOUT_SEC = 2.5;

    // Stage 3 live closed-loop verification parameters
    private static final int VERIFY_TURNS_PER_DIR = 3;
    private static final double VERIFY_SPEED_RAD_S = 2.0;

    // Throttled telemetry & voltage caching so I2C spin polling runs at max rate
    private static final long TELEMETRY_PERIOD_NS = 50_000_000L;  // 20 Hz
    private static final long VOLTAGE_CACHE_NS = 25_000_000L;     // 40 Hz
    private static final int MIN_PINPOINT_LOOP_US = 50;
    private static final int MAX_PINPOINT_LOOP_US = 20000;

    // Pre-start configurable options (adjusted on gamepad1 during INIT)
    private PrecisionPreset preset = PrecisionPreset.STANDARD;
    private int highSpeedIdx = 2; // 3.0 rad/s (low speed = 1.0 rad/s, exact 3:1 ratio)
    private boolean runStage3Verification = true;

    // =========================================================================
    // Hardware & Session Diagnostics
    // =========================================================================
    private List<LynxModule> lynxModules;
    private List<VoltageSensor> voltageSensors;
    private DcMotorEx motorFL, motorFR, motorBL, motorBR;
    private DcMotorEx[] motors;

    private OctoQuad octoquad;
    private final OctoQuad.LocalizerDataBlock oqData = new OctoQuad.LocalizerDataBlock();
    private OctoQuad.FirmwareVersion oqFirmware;
    private OctoQuad.LocalizerYawAxis oqYawAxis = OctoQuad.LocalizerYawAxis.UNDECIDED;
    private int oqImuDiagParam = 0;
    private boolean oqSupportsDiag = false;
    private int oqTotalCrcErrors = 0;

    private GoBildaPinpointDriver pinpoint;
    private int pinpointDeviceId = 0;
    private int pinpointFwVersion = 0;
    private boolean pinpointCrcEnabled = false;
    private boolean pinpointSupportsTilt = false;
    private float pinpointYawScalar = Float.NaN;
    private GoBildaPinpointDriver.DeviceStatus lastPinpointStatus = GoBildaPinpointDriver.DeviceStatus.NOT_READY;
    private int pinpointTotalCrcErrors = 0;

    private double cachedBusVoltage = 12.0;
    private long lastVoltageReadNs = 0L;
    private double learnedSpinKv = SPIN_KV_INIT;

    // Continuous calibration settle timer tracked live during INIT
    private long oqSettleStartNs = 0L;
    private final TiltAccumulator initTiltAccum = new TiltAccumulator();

    // =========================================================================
    // Main OpMode Lifecycle
    // =========================================================================
    @Override
    public void runOpMode() {
        try {
            initializeHardware();
            waitForStartWithMenu();
            if (!opModeIsActive()) {
                return;
            }

            // Ensure OctoQuad's 10 s continuous bias calibration has completely settled
            finishRemainingContCalSettle("Stage 1: Finishing OctoQuad continuous bias settle...");
            if (!opModeIsActive()) {
                return;
            }

            // Capture baseline static tilt summary across INIT + settle
            StaticTiltSummary initStaticTilt = initTiltAccum.hasSamples()
                    ? initTiltAccum.toStaticSummary()
                    : captureStaticTiltBurst("Stage 1: Measuring Pinpoint V2 static tilt", 0.5);

            // Stage 2: 8-segment 3:1 palindromic multi-speed bidirectional spin sequence
            Stage2Capture capture = runStage2PalindromicSequence();
            if (!opModeIsActive()) {
                return;
            }

            // Combine stationary-window tilt samples with init tilt for highest-precision static tilt
            StaticTiltSummary combinedStaticTilt = capture.combinedStaticTilt.hasSamples()
                    ? capture.combinedStaticTilt
                    : initStaticTilt;

            CalibrationConfig cfg = CalibrationConfig.defaults();
            CalibrationResult result = CalibrationMath.solve(
                    capture.segments, capture.windows, combinedStaticTilt, cfg);

            // Stage 3: Live closed-loop verification after writing calibrated scalar to OctoQuad RAM
            VerificationResult verifyResult = null;
            if (runStage3Verification) {
                verifyResult = runStage3Verification(result, cfg);
                if (!opModeIsActive()) {
                    return;
                }
            }

            // Emit full report & copy-paste snippets to RobotLog (never touches OctoQuad flash)
            String logReport = CalibrationMath.formatLogReport(
                    result, verifyResult, oqFirmware, oqYawAxis, oqImuDiagParam,
                    pinpointFwVersion, pinpointYawScalar, oqTotalCrcErrors, pinpointTotalCrcErrors);
            RobotLog.ii(TAG, "\n" + logReport);

            // Interactive summary display on Driver Station until STOP or [B]
            displayResultsLoop(result, verifyResult);

        } catch (CalibrationAbortException abort) {
            stopAllMotors();
            RobotLog.ee(TAG, "CALIBRATION ABORTED: %s", abort.getMessage());
            while (!isStopRequested()) {
                telemetry.addData("CALIBRATION ABORTED", abort.getMessage());
                telemetry.addLine("OctoQuad flash was NOT modified.");
                telemetry.addLine("Press STOP to exit.");
                telemetry.update();
                sleep(50);
            }
        } finally {
            stopAllMotors();
        }
    }

    // =========================================================================
    // Stage 1: Hardware Initialization & Pre-Start Menu
    // =========================================================================
    private void initializeHardware() {
        telemetry.setMsTransmissionInterval(50);
        telemetry.addData("Phase", "INIT - Mapping drivetrain, Pinpoint V2 & OctoQuad MK2...");
        telemetry.update();

        lynxModules = hardwareMap.getAll(LynxModule.class);
        for (LynxModule module : lynxModules) {
            module.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        voltageSensors = new ArrayList<>();
        for (VoltageSensor vs : hardwareMap.voltageSensor) {
            voltageSensors.add(vs);
        }
        refreshBatteryVoltage(true);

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

        // --- Pinpoint V2 Initialization ---
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, PINPOINT_NAME);
        pinpointDeviceId = pinpoint.getDeviceID();
        if (!PinpointStatusPolicy.isValidDeviceId(pinpointDeviceId)) {
            throw new CalibrationAbortException(String.format(Locale.US,
                    "Pinpoint did not respond with valid deviceID (expected 2 or 1, got %d). Check I2C wiring/name '%s'.",
                    pinpointDeviceId, PINPOINT_NAME));
        }

        pinpointFwVersion = pinpoint.getDeviceVersion();
        if (pinpointFwVersion >= 3) {
            // Use Pinpoint's default bulk-read scope + hardware CRC8 (matches CalibrateOdometryOffsets;
            // avoids any firmware SET_BULK_READ reset mismatch across resetPosAndIMU()).
            pinpoint.setErrorDetectionType(GoBildaPinpointDriver.ErrorDetectionType.CRC);
            pinpointCrcEnabled = true;
            pinpointSupportsTilt = true;
        } else {
            pinpoint.setErrorDetectionType(GoBildaPinpointDriver.ErrorDetectionType.LOCAL_TEST);
            pinpointCrcEnabled = false;
            pinpointSupportsTilt = false;
        }
        pinpointYawScalar = readPinpointYawScalarStrict();
        if (!Float.isFinite(pinpointYawScalar) || pinpointYawScalar < 0.85f || pinpointYawScalar > 1.15f) {
            throw new CalibrationAbortException(String.format(Locale.US,
                    "Pinpoint factory yawScalar out of range (%.6f). Check Pinpoint health.", pinpointYawScalar));
        }

        // --- OctoQuad MK2 Initialization (RAM-only localizer scalar; NEVER writes flash) ---
        octoquad = hardwareMap.get(OctoQuad.class, OCTOQUAD_NAME);
        byte chipId = octoquad.getChipId();
        if (chipId != OctoQuad.OCTOQUAD_CHIP_ID) {
            throw new CalibrationAbortException(String.format(Locale.US,
                    "OctoQuad CHIP_ID mismatch: got 0x%02X, expected 0x%02X. Check I2C wiring/name '%s'.",
                    chipId & 0xFF, OctoQuad.OCTOQUAD_CHIP_ID & 0xFF, OCTOQUAD_NAME));
        }
        oqFirmware = octoquad.getFirmwareVersion();
        if (oqFirmware == null || oqFirmware.maj != OctoQuad.SUPPORTED_FW_VERSION_MAJ) {
            throw new CalibrationAbortException(String.format(Locale.US,
                    "OctoQuad FW v%s unsupported (requires MK2 FW v3.x).",
                    oqFirmware != null ? oqFirmware.toString() : "null"));
        }
        oqSupportsDiag = (oqFirmware.min >= 1);
        if (oqSupportsDiag) {
            oqImuDiagParam = octoquad.getIMUDiagParam();
        }

        recalibrateBothImusForScalar(1.0f, true, "INIT - Calibrating Pinpoint & OctoQuad IMUs (KEEP STILL!)");
    }

    /**
     * Triggers OctoQuad RAM scalar load + IMU calibration (and optionally Pinpoint IMU calibration),
     * waiting for both devices to report ready and resetting the continuous-cal settle timer.
     * Never writes to OctoQuad flash.
     */
    private void recalibrateBothImusForScalar(float octoQuadScalar, boolean recalibratePinpoint, String statusMsg) {
        stopAllMotors();
        telemetry.addData("Phase", statusMsg);
        telemetry.addData("OctoQuad RAM Scalar", "%.7f (flash untouched)", octoQuadScalar);
        telemetry.update();

        sleep(250);

        if (recalibratePinpoint) {
            pinpoint.resetPosAndIMU();
        } else {
            pinpoint.setHeading(0.0, AngleUnit.RADIANS);
        }

        octoquad.setLocalizerImuHeadingScalar(octoQuadScalar);
        octoquad.resetLocalizerAndCalibrateIMU();

        // Wait 150 ms before polling so neither coprocessor can report a stale pre-reset status
        sleep(150);

        ElapsedTime timer = new ElapsedTime();
        boolean ppReady = !recalibratePinpoint;
        boolean oqReady = false;

        while (!isStopRequested() && (!ppReady || !oqReady)) {
            if (!ppReady) {
                pinpoint.update();
                GoBildaPinpointDriver.DeviceStatus ppStatus = pinpoint.getDeviceStatus();
                lastPinpointStatus = ppStatus;
                if (ppStatus == GoBildaPinpointDriver.DeviceStatus.FAULT_IMU_RUNAWAY) {
                    throw new CalibrationAbortException("Pinpoint reported FAULT_IMU_RUNAWAY during IMU calibration.");
                }
                if (PinpointStatusPolicy.isImuUsable(ppStatus) && isPinpointTelemetrySane()) {
                    ppReady = true;
                }
            }

            if (!oqReady) {
                OctoQuad.LocalizerStatus oqStatus = octoquad.getLocalizerStatus();
                if (oqStatus == OctoQuad.LocalizerStatus.FAULT_NO_IMU) {
                    throw new CalibrationAbortException(
                            "OctoQuad reported FAULT_NO_IMU (requires MK2 board with onboard LSM6DSV16X).");
                }
                if (oqStatus == OctoQuad.LocalizerStatus.RUNNING) {
                    oqReady = true;
                }
            }

            if (timer.seconds() > 8.0) {
                throw new CalibrationAbortException(String.format(Locale.US,
                        "IMU calibration timed out after 8s (Pinpoint=%s, OctoQuad=%s).",
                        lastPinpointStatus, octoquad.getLocalizerStatus()));
            }

            telemetry.addData("Phase", statusMsg);
            telemetry.addData("Pinpoint", "%s (%.0f Hz)", lastPinpointStatus, pinpoint.getFrequency());
            telemetry.addData("OctoQuad", "%s | axis=%s",
                    octoquad.getLocalizerStatus(), octoquad.getLocalizerHeadingAxisChoice());
            telemetry.update();
            sleep(30);
        }

        if (isStopRequested()) {
            return;
        }

        oqYawAxis = octoquad.getLocalizerHeadingAxisChoice();
        if (oqYawAxis == OctoQuad.LocalizerYawAxis.UNDECIDED) {
            throw new CalibrationAbortException(
                    "OctoQuad failed to detect gravity yaw axis (UNDECIDED). Mount orthogonally on level robot.");
        }
        if (oqSupportsDiag) {
            oqImuDiagParam = octoquad.getIMUDiagParam();
        }

        // Verify factory yawScalar remained intact after Pinpoint reset
        if (recalibratePinpoint) {
            pinpointYawScalar = readPinpointYawScalarStrict();
        }

        oqSettleStartNs = System.nanoTime();
        initTiltAccum.reset();
    }

    private void waitForStartWithMenu() {
        boolean prevUp = false;
        boolean prevDown = false;
        boolean prevLeft = false;
        boolean prevRight = false;
        boolean prevX = false;
        boolean prevY = false;

        while (!isStarted() && !isStopRequested()) {
            boolean up = gamepad1.dpad_up;
            boolean down = gamepad1.dpad_down;
            boolean left = gamepad1.dpad_left;
            boolean right = gamepad1.dpad_right;
            boolean x = gamepad1.x;
            boolean y = gamepad1.y;

            if (up && !prevUp) {
                PrecisionPreset[] vals = PrecisionPreset.values();
                preset = vals[Math.min(vals.length - 1, preset.ordinal() + 1)];
            }
            if (down && !prevDown) {
                PrecisionPreset[] vals = PrecisionPreset.values();
                preset = vals[Math.max(0, preset.ordinal() - 1)];
            }
            if (right && !prevRight) {
                highSpeedIdx = Math.min(HIGH_SPEED_OPTIONS_RAD_S.length - 1, highSpeedIdx + 1);
            }
            if (left && !prevLeft) {
                highSpeedIdx = Math.max(0, highSpeedIdx - 1);
            }
            if (x && !prevX) {
                runStage3Verification = !runStage3Verification;
            }
            if (y && !prevY) {
                recalibrateBothImusForScalar(1.0f, true, "INIT - Recalibrating both IMUs (KEEP STILL!)");
            }

            prevUp = up;
            prevDown = down;
            prevLeft = left;
            prevRight = right;
            prevX = x;
            prevY = y;

            updatePinpointStrict();
            readOctoQuadStrict();
            refreshBatteryVoltage(false);

            double omegaPp = Math.abs(pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS));
            double omegaOq = Math.abs(oqData.velHeading_radS);
            if (omegaPp > INIT_BUMP_OMEGA_TOL_RAD_S || omegaOq > INIT_BUMP_OMEGA_TOL_RAD_S) {
                // Robot was bumped during settle; restart continuous calibration settle clock
                oqSettleStartNs = System.nanoTime();
                initTiltAccum.reset();
            } else if (pinpointSupportsTilt) {
                initTiltAccum.add(pinpoint.getPitch(AngleUnit.RADIANS), pinpoint.getRoll(AngleUnit.RADIANS));
            }

            double settleElapsed = (System.nanoTime() - oqSettleStartNs) * 1e-9;
            double settleRem = Math.max(0.0, OCTOQUAD_CONT_CAL_SETTLE_SEC - settleElapsed);
            double wH = getHighSpeedRadS();
            double wL = getLowSpeedRadS();
            double estDurationSec = estimateTotalRuntimeSec(settleRem);

            telemetry.addData("Status", settleRem <= 0.0
                    ? "READY (SETTLED) - Center robot on flat tile (>= 2 ft clear)"
                    : String.format(Locale.US, "SETTLING CONT-CAL (%.1fs left) - DO NOT MOVE ROBOT", settleRem));
            telemetry.addData("OctoQuad", "FW v%s | axis=%s | diag=%d | FLASH=READ_ONLY",
                    oqFirmware, oqYawAxis, oqImuDiagParam);
            telemetry.addData("Pinpoint", "FW v%d | CRC=%s | %.0f Hz | yawScalar=%.6f | %s",
                    pinpointFwVersion, pinpointCrcEnabled ? "ON" : "LOCAL",
                    pinpoint.getFrequency(), pinpointYawScalar,
                    lastPinpointStatus == GoBildaPinpointDriver.DeviceStatus.READY ? "READY" : lastPinpointStatus + " (IMU_OK)");

            if (pinpointSupportsTilt && initTiltAccum.hasSamples()) {
                StaticTiltSummary tilt = initTiltAccum.toStaticSummary();
                telemetry.addData("Pinpoint Tilt", "%.3f deg (P=%.2f, R=%.2f) -> bound %.1f ppm%s",
                        Math.toDegrees(tilt.tiltRad),
                        Math.toDegrees(tilt.meanPitchRad),
                        Math.toDegrees(tilt.meanRollRad),
                        tilt.cosineAttenuationPpm,
                        Math.toDegrees(tilt.tiltRad) > 1.0 ? " [WARN > 1 deg!]" : " [OK]");
            }
            telemetry.addData("Battery", "%.2f V", cachedBusVoltage);
            telemetry.addLine("----------------------------------------");
            telemetry.addData("Preset [dpad U/D]", "%s (N_L=%d, N_H=%d, ~%.1f min)",
                    preset.label, preset.lowTurns, preset.highTurns, estDurationSec / 60.0);
            telemetry.addData("Speeds [dpad L/R]", "wL=%.2f, wH=%.2f rad/s (exact 3:1)", wL, wH);
            telemetry.addData("Stage 3 Verify [X]", runStage3Verification ? "ENABLED (recommended)" : "SKIPPED");
            telemetry.addLine("[Y] Recalibrate IMUs | Press START when ready.");
            telemetry.update();
            sleep(30);
        }
    }

    private void finishRemainingContCalSettle(String label) {
        stopAllMotors();
        while (opModeIsActive()) {
            updatePinpointStrict();
            readOctoQuadStrict();

            double omegaPp = Math.abs(pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS));
            double omegaOq = Math.abs(oqData.velHeading_radS);
            if (omegaPp > INIT_BUMP_OMEGA_TOL_RAD_S || omegaOq > INIT_BUMP_OMEGA_TOL_RAD_S) {
                oqSettleStartNs = System.nanoTime();
                initTiltAccum.reset();
            } else if (pinpointSupportsTilt) {
                initTiltAccum.add(pinpoint.getPitch(AngleUnit.RADIANS), pinpoint.getRoll(AngleUnit.RADIANS));
            }

            double elapsed = (System.nanoTime() - oqSettleStartNs) * 1e-9;
            double rem = OCTOQUAD_CONT_CAL_SETTLE_SEC - elapsed;
            if (rem <= 0.0) {
                break;
            }
            telemetry.addData("Phase", label);
            telemetry.addData("DO NOT MOVE", "%.1f s remaining (OctoQuad continuous bias cal)", rem);
            telemetry.update();
            sleep(30);
        }
    }

    private StaticTiltSummary captureStaticTiltBurst(String label, double durationSec) {
        TiltAccumulator acc = new TiltAccumulator();
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < durationSec) {
            updatePinpointStrict();
            if (pinpointSupportsTilt) {
                acc.add(pinpoint.getPitch(AngleUnit.RADIANS), pinpoint.getRoll(AngleUnit.RADIANS));
            }
            telemetry.addData("Phase", label);
            telemetry.update();
            sleep(20);
        }
        return acc.toStaticSummary();
    }

    private double getHighSpeedRadS() {
        return HIGH_SPEED_OPTIONS_RAD_S[highSpeedIdx];
    }

    private double getLowSpeedRadS() {
        return getHighSpeedRadS() / 3.0;
    }

    private double estimateTotalRuntimeSec(double remainingSettleSec) {
        double wH = getHighSpeedRadS();
        double wL = getLowSpeedRadS();
        double segLowSec = (2.0 * Math.PI * preset.lowTurns) / wL + 2.0;
        double segHighSec = (2.0 * Math.PI * preset.highTurns) / wH + 2.5;
        double stage2Sec = 4.0 * segLowSec + 4.0 * segHighSec + 9.0 * (STATIONARY_WINDOW_SEC + 0.6);
        double stage3Sec = runStage3Verification
                ? (OCTOQUAD_CONT_CAL_SETTLE_SEC + 2.0 * ((2.0 * Math.PI * VERIFY_TURNS_PER_DIR) / VERIFY_SPEED_RAD_S + 2.5) + 3.0 * STATIONARY_WINDOW_SEC)
                : 0.0;
        return remainingSettleSec + stage2Sec + stage3Sec;
    }

    // =========================================================================
    // Stage 2: 8-Segment 3:1 Palindromic Multi-Speed Spin Sequence
    // =========================================================================
    private Stage2Capture runStage2PalindromicSequence() {
        double wL = getLowSpeedRadS();
        double wH = getHighSpeedRadS();
        int nL = preset.lowTurns;
        int nH = preset.highTurns;

        // Exact 3:1 palindromic order (+L, -L, -H, +H, +H, -H, -L, +L):
        //  - Every segment has matched duration T_L ~= T_H (Allan optimum)
        //  - Orthogonal to constant bias (b0), linear thermal drift (b1*t), AND quadratic drift (b2*t^2)
        //  - Both L and H subsets are individually palindromic for drift-free nonlinearity testing
        //  - Cumulative heading returns to 0 after every pair (maximizes Pinpoint float32 precision)
        int[] dirs = {+1, -1, -1, +1, +1, -1, -1, +1};
        int[] buckets = {0, 0, 1, 1, 1, 1, 0, 0};
        double[] speeds = {wL, wL, wH, wH, wH, wH, wL, wL};
        int[] turns = {nL, nL, nH, nH, nH, nH, nL, nL};

        // Zero both headings cleanly at start of Stage 2 while stationary
        stopAllMotors();
        waitUntilSettled("Stage 2: Initial zero-velocity settle");
        pinpoint.setHeading(0.0, AngleUnit.RADIANS);
        octoquad.setLocalizerHeading(0.0f);
        sleep(40);

        HeadingUnwrapper unwrapper = new HeadingUnwrapper();
        readOctoQuadStrict();
        unwrapper.update(oqData.heading_rad, true);

        List<SpinSegmentData> segments = new ArrayList<>(dirs.length);
        List<StationaryWindowData> windows = new ArrayList<>(dirs.length + 1);
        TiltAccumulator allStaticTilt = new TiltAccumulator();

        StationaryWindowCapture prevWindow = captureStationaryWindow(
                0, unwrapper, allStaticTilt, "Stage 2: Stationary window 0/" + dirs.length);
        windows.add(prevWindow.data);

        for (int i = 0; i < dirs.length && opModeIsActive(); i++) {
            int dir = dirs[i];
            int bucket = buckets[i];
            double speedMag = speeds[i];
            int segTurns = turns[i];

            RestSnapshot spinStart = prevWindow.endSnapshot;
            unwrapper.resetSegmentDiagnostics();

            String label = String.format(Locale.US, "Stage 2 [%d/%d]: %s %d turns @ %.2f rad/s",
                    i + 1, dirs.length, dir > 0 ? "CCW" : "CW", segTurns, speedMag);
            SpinTelemetryStats spinStats = executeSynchronizedSpin(
                    dir, speedMag, segTurns, unwrapper, label);

            waitUntilSettled(label + " - settling", unwrapper);
            StationaryWindowCapture postWindow = captureStationaryWindow(
                    i + 1, unwrapper, allStaticTilt,
                    String.format(Locale.US, "Stage 2: Stationary window %d/%d", i + 1, dirs.length));
            windows.add(postWindow.data);

            RestSnapshot spinEnd = postWindow.startSnapshot;
            double durationSec = Math.max(1e-3, spinEnd.timeSec - spinStart.timeSec);
            double midTimeSec = 0.5 * (spinStart.timeSec + spinEnd.timeSec);

            segments.add(new SpinSegmentData(
                    i,
                    bucket,
                    dir,
                    speedMag,
                    spinStart.timeSec,
                    spinEnd.timeSec,
                    durationSec,
                    midTimeSec,
                    spinEnd.ppHeadingRad - spinStart.ppHeadingRad,
                    spinEnd.oqHeadingRad - spinStart.oqHeadingRad,
                    unwrapper.getMaxAbsStepRad(),
                    unwrapper.isWrapCompromised(),
                    unwrapper.getSegmentCrcErrors(),
                    spinStats.pinpointCrcErrors,
                    spinStats.dynamicTiltRmsRad,
                    spinStats.maxTiltExcursionRad,
                    spinStats.peakAbsOmegaPpRadS,
                    spinStats.peakAbsOmegaOqRadS
            ));

            prevWindow = postWindow;
        }

        return new Stage2Capture(segments, windows, allStaticTilt.toStaticSummary());
    }

    // =========================================================================
    // Stage 3: Live Closed-Loop Verification (RAM-Only Scalar Test)
    // =========================================================================
    private VerificationResult runStage3Verification(CalibrationResult calib, CalibrationConfig cfg) {
        float appliedScalar = (float) calib.recommendedScalar;
        recalibrateBothImusForScalar(
                appliedScalar, false,
                String.format(Locale.US, "Stage 3: Applying scalar %.7f to OctoQuad RAM & calibrating...", appliedScalar));
        if (!opModeIsActive()) {
            return null;
        }

        finishRemainingContCalSettle("Stage 3: Settling OctoQuad continuous bias cal before verify...");
        if (!opModeIsActive()) {
            return null;
        }

        waitUntilSettled("Stage 3: Zero-velocity settle before verify");
        pinpoint.setHeading(0.0, AngleUnit.RADIANS);
        octoquad.setLocalizerHeading(0.0f);
        sleep(40);

        HeadingUnwrapper unwrapper = new HeadingUnwrapper();
        readOctoQuadStrict();
        unwrapper.update(oqData.heading_rad, true);

        TiltAccumulator unusedTilt = new TiltAccumulator();
        StationaryWindowCapture w0 = captureStationaryWindow(0, unwrapper, unusedTilt, "Stage 3: Verify window 0/2");

        int[] dirs = {+1, -1};
        List<SpinSegmentData> verifySegs = new ArrayList<>(2);
        StationaryWindowCapture prevWin = w0;

        for (int i = 0; i < dirs.length && opModeIsActive(); i++) {
            int dir = dirs[i];
            RestSnapshot start = prevWin.endSnapshot;
            unwrapper.resetSegmentDiagnostics();

            String label = String.format(Locale.US, "Stage 3 Verify [%d/2]: %s %d turns @ %.1f rad/s",
                    i + 1, dir > 0 ? "CCW" : "CW", VERIFY_TURNS_PER_DIR, VERIFY_SPEED_RAD_S);
            SpinTelemetryStats stats = executeSynchronizedSpin(
                    dir, VERIFY_SPEED_RAD_S, VERIFY_TURNS_PER_DIR, unwrapper, label);

            waitUntilSettled(label + " - settling", unwrapper);
            StationaryWindowCapture postWin = captureStationaryWindow(
                    i + 1, unwrapper, unusedTilt,
                    String.format(Locale.US, "Stage 3: Verify window %d/2", i + 1));

            RestSnapshot end = postWin.startSnapshot;
            double dur = Math.max(1e-3, end.timeSec - start.timeSec);
            verifySegs.add(new SpinSegmentData(
                    i, 0, dir, VERIFY_SPEED_RAD_S,
                    start.timeSec, end.timeSec, dur, 0.5 * (start.timeSec + end.timeSec),
                    end.ppHeadingRad - start.ppHeadingRad,
                    end.oqHeadingRad - start.oqHeadingRad,
                    unwrapper.getMaxAbsStepRad(),
                    unwrapper.isWrapCompromised(),
                    unwrapper.getSegmentCrcErrors(),
                    stats.pinpointCrcErrors,
                    stats.dynamicTiltRmsRad,
                    stats.maxTiltExcursionRad,
                    stats.peakAbsOmegaPpRadS,
                    stats.peakAbsOmegaOqRadS
            ));
            prevWin = postWin;
        }

        if (verifySegs.size() < 2) {
            return null;
        }
        return CalibrationMath.evaluateVerification(appliedScalar, calib.recommendedScalar, verifySegs, cfg);
    }

    // =========================================================================
    // Low-Level Synchronized Spin, Stationary Window & Sensor Polling
    // =========================================================================
    private SpinTelemetryStats executeSynchronizedSpin(
            int dir, double targetSpeedRadS, int turns, HeadingUnwrapper unwrapper, String label) {
        // Matches DeviceDrive & CalibrateOdometryOffsets: dir > 0 (CCW) => {-1, +1, -1, +1}
        int[] signs = dir > 0 ? new int[]{-1, +1, -1, +1} : new int[]{+1, -1, +1, -1};
        RestSnapshot start = captureRestSnapshot(unwrapper);
        double targetAngleRad = 2.0 * Math.PI * turns;
        double targetHeadingRad = start.ppHeadingRad + dir * targetAngleRad;

        ElapsedTime timer = new ElapsedTime();
        ElapsedTime stallTimer = new ElapsedTime();
        double prevLoopSec = 0.0;
        double integral = 0.0;
        double lastHeadingProgress = start.ppHeadingRad;
        long lastTelemetryNs = 0L;

        TiltAccumulator dynTilt = new TiltAccumulator();
        double peakOmegaPp = 0.0;
        double peakOmegaOq = 0.0;
        int ppCrcBefore = pinpointTotalCrcErrors;

        while (opModeIsActive()) {
            clearHubCaches();
            boolean ppOk = updatePinpointSoft();
            boolean oqOk = readOctoQuadSoft();

            if (oqOk) {
                unwrapper.update(oqData.heading_rad, true);
                peakOmegaOq = Math.max(peakOmegaOq, Math.abs(oqData.velHeading_radS));
            } else {
                unwrapper.update(0f, false);
            }

            if (!ppOk) {
                continue;
            }

            double nowSec = timer.seconds();
            double dt = Math.max(1e-3, Math.min(0.1, nowSec - prevLoopSec));
            prevLoopSec = nowSec;

            double currentHeading = pinpoint.getHeading(UnnormalizedAngleUnit.RADIANS);
            double omegaPpSigned = pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS);
            peakOmegaPp = Math.max(peakOmegaPp, Math.abs(omegaPpSigned));

            double omegaMeasDir = dir * omegaPpSigned;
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

            long nowNs = System.nanoTime();
            if (nowNs - lastTelemetryNs >= TELEMETRY_PERIOD_NS) {
                lastTelemetryNs = nowNs;
                // Sample Pinpoint V2 pitch/roll at 20 Hz (individual I2C registers outside default bulk scope)
                if (pinpointSupportsTilt) {
                    dynTilt.add(pinpoint.getPitch(AngleUnit.RADIANS), pinpoint.getRoll(AngleUnit.RADIANS));
                }
                double liveRatio = Math.abs(unwrapper.getUnwrappedRad() - start.oqHeadingRad) > 0.5
                        ? (currentHeading - start.ppHeadingRad) / (unwrapper.getUnwrappedRad() - start.oqHeadingRad)
                        : Double.NaN;
                telemetry.addData("Phase", label);
                telemetry.addData("Progress", "%.2f / %d.00 turns",
                        (targetAngleRad - remainingRad) / (2.0 * Math.PI), turns);
                telemetry.addData("Omega (rad/s)", "PP=%.2f | OQ=%.2f | ref=%.2f",
                        omegaMeasDir, dir * oqData.velHeading_radS, omegaRefMag);
                if (Double.isFinite(liveRatio)) {
                    telemetry.addData("Live PP/OQ Ratio", "%.6f", liveRatio);
                }
                telemetry.addData("CRC Faults", "OQ=%d | PP=%d | maxStep=%.2f deg",
                        oqTotalCrcErrors, pinpointTotalCrcErrors, Math.toDegrees(unwrapper.getMaxAbsStepRad()));
                telemetry.update();
            }
        }

        stopAllMotors();
        return new SpinTelemetryStats(
                pinpointTotalCrcErrors - ppCrcBefore,
                dynTilt.dynamicRmsRad(),
                dynTilt.maxExcursionRad(),
                peakOmegaPp,
                peakOmegaOq
        );
    }

    private StationaryWindowCapture captureStationaryWindow(
            int index, HeadingUnwrapper unwrapper, TiltAccumulator allStaticTilt, String label) {
        stopAllMotors();
        RestSnapshot startSnap = captureRestSnapshot(unwrapper);
        List<Double> times = new ArrayList<>(100);
        List<Double> ppHeadings = new ArrayList<>(100);
        List<Double> oqHeadings = new ArrayList<>(100);

        times.add(0.0);
        ppHeadings.add(startSnap.ppHeadingRad);
        oqHeadings.add(startSnap.oqHeadingRad);

        ElapsedTime timer = new ElapsedTime();
        long lastTelNs = 0L;

        while (opModeIsActive() && timer.seconds() < STATIONARY_WINDOW_SEC) {
            sleep(18);
            updatePinpointStrict();
            readOctoQuadStrict();
            unwrapper.update(oqData.heading_rad, true);

            double t = timer.seconds();
            double ppH = pinpoint.getHeading(UnnormalizedAngleUnit.RADIANS);
            double oqH = unwrapper.getUnwrappedRad();
            times.add(t);
            ppHeadings.add(ppH);
            oqHeadings.add(oqH);

            if (pinpointSupportsTilt) {
                allStaticTilt.add(pinpoint.getPitch(AngleUnit.RADIANS), pinpoint.getRoll(AngleUnit.RADIANS));
            }

            long nowNs = System.nanoTime();
            if (nowNs - lastTelNs >= TELEMETRY_PERIOD_NS) {
                lastTelNs = nowNs;
                telemetry.addData("Phase", label);
                telemetry.addData("Progress", "%.2f / %.2f s", t, STATIONARY_WINDOW_SEC);
                telemetry.update();
            }
        }

        RestSnapshot endSnap = captureRestSnapshot(unwrapper);
        times.add(Math.max(1e-3, endSnap.timeSec - startSnap.timeSec));
        ppHeadings.add(endSnap.ppHeadingRad);
        oqHeadings.add(endSnap.oqHeadingRad);

        StationaryWindowData data = CalibrationMath.analyzeStationaryWindow(
                index, startSnap.timeSec, endSnap.timeSec, times, ppHeadings, oqHeadings);
        return new StationaryWindowCapture(startSnap, endSnap, data);
    }

    private void waitUntilSettled(String label) {
        waitUntilSettled(label, null);
    }

    private void waitUntilSettled(String label, HeadingUnwrapper unwrapper) {
        stopAllMotors();
        ElapsedTime minWait = new ElapsedTime();
        while (opModeIsActive() && minWait.milliseconds() < SETTLE_MIN_MS) {
            if (unwrapper != null) {
                if (readOctoQuadSoft()) {
                    unwrapper.update(oqData.heading_rad, true);
                }
            }
            sleep(15);
        }

        ElapsedTime totalTimer = new ElapsedTime();
        ElapsedTime quietTimer = new ElapsedTime();
        RestSnapshot prev = captureRestSnapshot(unwrapper);
        long lastTelNs = 0L;

        while (opModeIsActive() && totalTimer.milliseconds() < SETTLE_TIMEOUT_MS) {
            sleep(20);
            RestSnapshot cur = captureRestSnapshot(unwrapper);
            double omegaPp = Math.abs(pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS));
            double omegaOq = Math.abs(oqData.velHeading_radS);
            boolean still = omegaPp < SETTLE_OMEGA_TOL_RAD_S
                    && omegaOq < SETTLE_OMEGA_TOL_RAD_S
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

            long nowNs = System.nanoTime();
            if (nowNs - lastTelNs >= TELEMETRY_PERIOD_NS) {
                lastTelNs = nowNs;
                telemetry.addData("Phase", label);
                telemetry.addData("Settle omega", "PP=%.4f | OQ=%.4f rad/s", omegaPp, omegaOq);
                telemetry.update();
            }
        }
    }

    private RestSnapshot captureRestSnapshot(HeadingUnwrapper unwrapper) {
        clearHubCaches();
        updatePinpointStrict();
        readOctoQuadStrict();
        double timeSec = System.nanoTime() * 1e-9;

        double oqHeading;
        if (unwrapper != null) {
            unwrapper.update(oqData.heading_rad, true);
            oqHeading = unwrapper.getUnwrappedRad();
        } else {
            oqHeading = oqData.heading_rad;
        }

        return new RestSnapshot(
                timeSec,
                pinpoint.getHeading(UnnormalizedAngleUnit.RADIANS),
                oqHeading,
                motorFL.getCurrentPosition(),
                motorFR.getCurrentPosition(),
                motorBL.getCurrentPosition(),
                motorBR.getCurrentPosition()
        );
    }

    // =========================================================================
    // Strict & Soft I2C Readers (CRC-Protected, Pod-Unplugged Pinpoint Safe)
    // =========================================================================
    private float readPinpointYawScalarStrict() {
        for (int attempt = 0; attempt < 5; attempt++) {
            if (attempt > 0) {
                // Refresh deviceStatus from a clean bulk read so a prior FAULT_BAD_READ cannot stick
                pinpoint.update();
            }
            float ys = pinpoint.getYawScalar();
            GoBildaPinpointDriver.DeviceStatus st = pinpoint.getDeviceStatus();
            if (st != GoBildaPinpointDriver.DeviceStatus.FAULT_BAD_READ && Float.isFinite(ys)) {
                return ys;
            }
            pinpointTotalCrcErrors++;
            sleep(5);
        }
        throw new CalibrationAbortException("Failed to read Pinpoint yawScalar cleanly after 5 attempts.");
    }

    private boolean updatePinpointSoft() {
        pinpoint.update();
        GoBildaPinpointDriver.DeviceStatus status = pinpoint.getDeviceStatus();
        lastPinpointStatus = status;
        if (status == GoBildaPinpointDriver.DeviceStatus.FAULT_BAD_READ) {
            pinpointTotalCrcErrors++;
            return false;
        }
        if (status == GoBildaPinpointDriver.DeviceStatus.FAULT_IMU_RUNAWAY) {
            throw new CalibrationAbortException("Pinpoint reported FAULT_IMU_RUNAWAY!");
        }
        if (!PinpointStatusPolicy.isImuUsable(status)) {
            throw new CalibrationAbortException("Pinpoint IMU not usable: status=" + status);
        }
        if (!isPinpointTelemetrySane()) {
            pinpointTotalCrcErrors++;
            return false;
        }
        return true;
    }

    private void updatePinpointStrict() {
        for (int attempt = 0; attempt < 6; attempt++) {
            if (updatePinpointSoft()) {
                return;
            }
            sleep(5);
        }
        throw new CalibrationAbortException(
                "Pinpoint failed 6 consecutive I2C/CRC reads (status=" + lastPinpointStatus + "). Check I2C wiring.");
    }

    private boolean isPinpointTelemetrySane() {
        int loopUs = pinpoint.getLoopTime();
        double h = pinpoint.getHeading(UnnormalizedAngleUnit.RADIANS);
        double v = pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS);
        return loopUs >= MIN_PINPOINT_LOOP_US && loopUs <= MAX_PINPOINT_LOOP_US
                && Double.isFinite(h) && Double.isFinite(v) && Math.abs(v) < 40.0;
    }

    private boolean readOctoQuadSoft() {
        octoquad.readLocalizerData(oqData);
        if (!oqData.crcOk) {
            oqTotalCrcErrors++;
            return false;
        }
        if (oqData.localizerStatus == OctoQuad.LocalizerStatus.FAULT_NO_IMU) {
            throw new CalibrationAbortException("OctoQuad reported FAULT_NO_IMU during operation!");
        }
        if (oqData.localizerStatus != OctoQuad.LocalizerStatus.RUNNING) {
            throw new CalibrationAbortException(
                    "OctoQuad localizer unexpectedly left RUNNING state: " + oqData.localizerStatus);
        }
        return Float.isFinite(oqData.heading_rad) && Float.isFinite(oqData.velHeading_radS);
    }

    private void readOctoQuadStrict() {
        for (int attempt = 0; attempt < 6; attempt++) {
            if (readOctoQuadSoft()) {
                return;
            }
            sleep(5);
        }
        throw new CalibrationAbortException(
                "OctoQuad failed 6 consecutive CRC16 localizer reads. Check I2C wiring/ESD.");
    }

    // =========================================================================
    // Drivetrain & Voltage Helpers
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
        refreshBatteryVoltage(false);
        return Range.clip(12.0 / Math.max(8.0, cachedBusVoltage), 0.80, 1.35);
    }

    private void refreshBatteryVoltage(boolean force) {
        long nowNs = System.nanoTime();
        if (!force && (nowNs - lastVoltageReadNs) < VOLTAGE_CACHE_NS) {
            return;
        }
        lastVoltageReadNs = nowNs;
        double minV = Double.POSITIVE_INFINITY;
        for (VoltageSensor vs : voltageSensors) {
            double v = vs.getVoltage();
            if (v > 6.0 && v < minV) {
                minV = v;
            }
        }
        if (Double.isFinite(minV)) {
            cachedBusVoltage = minV;
        }
    }

    // =========================================================================
    // Driver Station Results Display (2 Toggleable Pages)
    // =========================================================================
    private void displayResultsLoop(CalibrationResult res, VerificationResult verify) {
        boolean detailPage = false;
        boolean prevA = false;
        boolean prevB = false;

        while (opModeIsActive()) {
            boolean aNow = gamepad1.a;
            boolean bNow = gamepad1.b;
            if (aNow && !prevA) {
                detailPage = !detailPage;
            }
            if (bNow && !prevB) {
                break;
            }
            prevA = aNow;
            prevB = bNow;

            if (!detailPage) {
                displaySummaryPage(res, verify);
            } else {
                displayDetailPage(res, verify);
            }
            telemetry.addLine("----------------------------------------");
            telemetry.addLine("[A] Toggle Summary / Segment Details | [B] or STOP to exit");
            telemetry.addLine("(Full report & copy-paste code written to RobotLog; flash untouched)");
            telemetry.update();
            sleep(30);
        }
    }

    private void displaySummaryPage(CalibrationResult res, VerificationResult verify) {
        telemetry.addLine("=== OCTOQUAD HEADING SCALAR (COPY TO CODE) ===");
        telemetry.addData("float32 (OctoQuad API)", "%.7ff", res.recommendedScalarFloat);
        telemetry.addData("double  (Pedro Config)", "%.8f", res.recommendedScalar);
        telemetry.addData("Stochastic SE (1-sig)", "+/- %.1f ppm (CRLB=%.1f ppm | chi2_v=%.2f | orth=%.2f%%)",
                res.stochasticReportedPpm, res.stochasticCrlbPpm,
                res.reducedChiSquared, res.orthogonalityEfficiency * 100.0);
        telemetry.addData("Total Accuracy Bound", "RSS=%.1f ppm | Worst-Case Sys=%.1f ppm (%.4f deg/turn)",
                res.totalRss1SigmaPpm, res.totalSystematicBoundPpm,
                res.totalSystematicBoundPpm * 1e-6 * 360.0);
        telemetry.addData("Ref Breakdown (ppm)", "PP_fac=%.1f | PP_tilt=%.1f | dynWob=%.1f | f32=%.2f",
                res.pinpointFactoryPpm, res.pinpointStaticTiltPpm,
                res.dynamicWobblePpm, res.float32QuantPpm);

        if (verify != null) {
            telemetry.addLine("--- Stage 3: Live Closed-Loop Verification ---");
            telemetry.addData("Verify Verdict", "%s (residual = %+.1f ppm | %+.4f deg/turn)",
                    verify.verdictLabel(), verify.residualScaleErrorPpm,
                    verify.residualDegPerTurn);
            telemetry.addData("Verify Ratio", "CCW=%.6f | CW=%.6f | joint=%.7f +/- %.1f ppm",
                    verify.ccwRatio, verify.cwRatio, verify.measuredResidualScalar, verify.sePpm);
        }

        telemetry.addLine("--- Physical & Statistical Diagnostics ---");
        telemetry.addData("2-Speed Linearity", "sL=%.7f | sH=%.7f | d=%.1f ppm (z=%.2f)%s",
                res.lowSpeedScalar, res.highSpeedScalar, res.speedDiffPpm, res.speedZScore,
                res.speedNonlinearityWarning ? " [WARN!]" : " [OK]");
        telemetry.addData("Drift & Asymmetry", "quadShift=%+.1f ppm | CCW-CW=%+.1f ppm | b0=%+.4f deg/s",
                res.quadraticDriftShiftPpm, res.ccwCwAsymPpm, Math.toDegrees(res.inMotionBiasRadS));
        telemetry.addData("Segments & CRC", "used=%d/%d (outliers=%d, robust=%s) | CRC OQ=%d PP=%d",
                res.usedSegments, res.totalSegments, res.outlierCount,
                res.usedRobustWeights ? "HUBER" : "EXACT_MLE",
                oqTotalCrcErrors, pinpointTotalCrcErrors);
        if (res.staticTilt.hasSamples()) {
            telemetry.addData("Pinpoint Static Tilt", "%.3f deg (tilt-comp diag scalar=%.7f)",
                    Math.toDegrees(res.staticTilt.tiltRad), res.tiltCompensatedScalar);
        }
    }

    private void displayDetailPage(CalibrationResult res, VerificationResult verify) {
        telemetry.addLine("=== SEGMENT RESIDUALS & BIAS DIAGNOSTICS ===");
        telemetry.addData("In-Motion Bias", "b0=%+.5f deg/s | b1=%+.6f deg/s^2",
                Math.toDegrees(res.inMotionBiasRadS), Math.toDegrees(res.inMotionBiasDriftRadS2));
        telemetry.addData("Stationary Bias", "dBias=%+.5f deg/s (motion-stat=%+.5f deg/s)",
                Math.toDegrees(res.meanStationaryDiffBiasRadS),
                Math.toDegrees(res.motionMinusStationaryBiasRadS));
        telemetry.addData("Effective ARW", "N_eff=%.2f mdps/rtHz | maxDynWob=%.2f deg",
                Math.toDegrees(res.effectiveDiffArwRadPerSqrtSec) * 1000.0,
                Math.toDegrees(res.maxDynamicTiltRmsRad));
        for (SegmentDiagnostic d : res.segmentDiagnostics) {
            telemetry.addData(String.format(Locale.US, "Seg %d (%s %s)",
                            d.index + 1, d.dir > 0 ? "CCW" : "CW", d.speedBucket == 0 ? "L" : "H"),
                    "PP=%.1fd | ratio=%.6f | z=%+.2f | wob=%.2fd | %s",
                    Math.toDegrees(d.dThetaPpRad), d.rawRatio, d.standardizedResidual,
                    Math.toDegrees(d.dynamicTiltRmsRad), d.status);
        }
        if (verify != null) {
            telemetry.addData("Verify Residual", "%+.1f ppm (tol %.1f ppm)",
                    verify.residualScaleErrorPpm, verify.passTolerancePpm);
        }
    }

    // =========================================================================
    // Pure-Java Data Structures & Mathematical Engine (Directly Unit-Testable)
    // =========================================================================
    private static final class CalibrationAbortException extends RuntimeException {
        CalibrationAbortException(String message) {
            super(message);
        }
    }

    /**
     * Explicit Pinpoint V2 status policy allowing pod-unplugged IMU operation while
     * strictly rejecting calibrating, booting, runaway, and corrupt reads.
     */
    static final class PinpointStatusPolicy {
        private PinpointStatusPolicy() {
        }

        static boolean isValidDeviceId(int deviceId) {
            // Pinpoint hardware returns deviceID == 2 (older SDK Javadocs listed 1)
            return deviceId == 2 || deviceId == 1;
        }

        static boolean isImuUsable(GoBildaPinpointDriver.DeviceStatus status) {
            if (status == null) {
                return false;
            }
            switch (status) {
                case READY:
                case FAULT_NO_PODS_DETECTED:
                case FAULT_X_POD_NOT_DETECTED:
                case FAULT_Y_POD_NOT_DETECTED:
                    return true;
                default:
                    return false;
            }
        }

        static boolean isCalibrationPending(GoBildaPinpointDriver.DeviceStatus status) {
            return status == GoBildaPinpointDriver.DeviceStatus.NOT_READY
                    || status == GoBildaPinpointDriver.DeviceStatus.CALIBRATING;
        }
    }

    /**
     * Continuous CRC-guarded unwrapper for OctoQuad's wrapped [-pi, +pi] {@code heading_rad}
     * register with explicit Nyquist wrap-gap integrity detection.
     */
    static final class HeadingUnwrapper {
        private boolean initialized = false;
        private double lastWrappedRad = 0.0;
        private double unwrappedRad = 0.0;
        private double maxAbsStepRad = 0.0;
        private boolean wrapCompromised = false;
        private int validSamples = 0;
        private int segmentCrcErrors = 0;

        boolean update(float wrappedRad, boolean valid) {
            if (!valid || !Float.isFinite(wrappedRad)) {
                segmentCrcErrors++;
                return false;
            }
            if (!initialized) {
                lastWrappedRad = wrappedRad;
                unwrappedRad = wrappedRad;
                initialized = true;
                validSamples = 1;
                return true;
            }
            double delta = CalibrationMath.normalizeRadians(wrappedRad - lastWrappedRad);
            double absDelta = Math.abs(delta);
            if (absDelta > maxAbsStepRad) {
                maxAbsStepRad = absDelta;
            }
            if (absDelta > MAX_SAFE_UNWRAP_STEP_RAD) {
                wrapCompromised = true;
            }
            unwrappedRad += delta;
            lastWrappedRad = wrappedRad;
            validSamples++;
            return true;
        }

        void resetSegmentDiagnostics() {
            maxAbsStepRad = 0.0;
            wrapCompromised = false;
            segmentCrcErrors = 0;
        }

        double getUnwrappedRad() {
            return unwrappedRad;
        }

        double getMaxAbsStepRad() {
            return maxAbsStepRad;
        }

        boolean isWrapCompromised() {
            return wrapCompromised;
        }

        int getValidSamples() {
            return validSamples;
        }

        int getSegmentCrcErrors() {
            return segmentCrcErrors;
        }
    }

    /**
     * Zero-allocation online pitch/roll accumulator computing exact mean static tilt
     * {@code phi = arccos(cos(pitch) * cos(roll))} and dynamic wobble RMS during spins.
     */
    static final class TiltAccumulator {
        private int count = 0;
        private double meanPitch = 0.0;
        private double meanRoll = 0.0;
        private double m2Pitch = 0.0;
        private double m2Roll = 0.0;
        private double maxExcursionSq = 0.0;
        private double firstPitch = 0.0;
        private double firstRoll = 0.0;

        void reset() {
            count = 0;
            meanPitch = 0.0;
            meanRoll = 0.0;
            m2Pitch = 0.0;
            m2Roll = 0.0;
            maxExcursionSq = 0.0;
            firstPitch = 0.0;
            firstRoll = 0.0;
        }

        void add(double pitchRad, double rollRad) {
            if (!Double.isFinite(pitchRad) || !Double.isFinite(rollRad)) {
                return;
            }
            if (count == 0) {
                firstPitch = pitchRad;
                firstRoll = rollRad;
            }
            count++;
            double dp = pitchRad - meanPitch;
            meanPitch += dp / count;
            m2Pitch += dp * (pitchRad - meanPitch);

            double dr = rollRad - meanRoll;
            meanRoll += dr / count;
            m2Roll += dr * (rollRad - meanRoll);

            double exP = pitchRad - firstPitch;
            double exR = rollRad - firstRoll;
            double exSq = exP * exP + exR * exR;
            if (exSq > maxExcursionSq) {
                maxExcursionSq = exSq;
            }
        }

        boolean hasSamples() {
            return count > 0;
        }

        double dynamicRmsRad() {
            if (count < 2) {
                return 0.0;
            }
            return Math.sqrt((m2Pitch + m2Roll) / (count - 1));
        }

        double maxExcursionRad() {
            return Math.sqrt(maxExcursionSq);
        }

        StaticTiltSummary toStaticSummary() {
            if (count == 0) {
                return StaticTiltSummary.unavailable();
            }
            return StaticTiltSummary.fromPitchRoll(meanPitch, meanRoll, count);
        }
    }

    static final class StaticTiltSummary {
        final int sampleCount;
        final double meanPitchRad;
        final double meanRollRad;
        final double cosTilt;
        final double tiltRad;
        final double cosineAttenuationPpm;

        private StaticTiltSummary(int sampleCount, double meanPitchRad, double meanRollRad,
                                  double cosTilt, double tiltRad, double cosineAttenuationPpm) {
            this.sampleCount = sampleCount;
            this.meanPitchRad = meanPitchRad;
            this.meanRollRad = meanRollRad;
            this.cosTilt = cosTilt;
            this.tiltRad = tiltRad;
            this.cosineAttenuationPpm = cosineAttenuationPpm;
        }

        static StaticTiltSummary unavailable() {
            return new StaticTiltSummary(0, 0.0, 0.0, 1.0, 0.0, 0.0);
        }

        static StaticTiltSummary fromPitchRoll(double pitchRad, double rollRad, int sampleCount) {
            double cosPhi = Range.clip(Math.cos(pitchRad) * Math.cos(rollRad), -1.0, 1.0);
            double phi = Math.acos(Math.abs(cosPhi));
            double attenPpm = cosPhi > 1e-6 ? ((1.0 / Math.abs(cosPhi)) - 1.0) * 1e6 : 1e6;
            return new StaticTiltSummary(sampleCount, pitchRad, rollRad, Math.abs(cosPhi), phi, attenPpm);
        }

        boolean hasSamples() {
            return sampleCount > 0;
        }
    }

    private static final class RestSnapshot {
        final double timeSec;
        final double ppHeadingRad;
        final double oqHeadingRad;
        final int qFL, qFR, qBL, qBR;

        RestSnapshot(double timeSec, double ppHeadingRad, double oqHeadingRad,
                     int qFL, int qFR, int qBL, int qBR) {
            this.timeSec = timeSec;
            this.ppHeadingRad = ppHeadingRad;
            this.oqHeadingRad = oqHeadingRad;
            this.qFL = qFL;
            this.qFR = qFR;
            this.qBL = qBL;
            this.qBR = qBR;
        }
    }

    private static final class SpinTelemetryStats {
        final int pinpointCrcErrors;
        final double dynamicTiltRmsRad;
        final double maxTiltExcursionRad;
        final double peakAbsOmegaPpRadS;
        final double peakAbsOmegaOqRadS;

        SpinTelemetryStats(int pinpointCrcErrors, double dynamicTiltRmsRad,
                           double maxTiltExcursionRad, double peakAbsOmegaPpRadS,
                           double peakAbsOmegaOqRadS) {
            this.pinpointCrcErrors = pinpointCrcErrors;
            this.dynamicTiltRmsRad = dynamicTiltRmsRad;
            this.maxTiltExcursionRad = maxTiltExcursionRad;
            this.peakAbsOmegaPpRadS = peakAbsOmegaPpRadS;
            this.peakAbsOmegaOqRadS = peakAbsOmegaOqRadS;
        }
    }

    private static final class StationaryWindowCapture {
        final RestSnapshot startSnapshot;
        final RestSnapshot endSnapshot;
        final StationaryWindowData data;

        StationaryWindowCapture(RestSnapshot startSnapshot, RestSnapshot endSnapshot,
                                StationaryWindowData data) {
            this.startSnapshot = startSnapshot;
            this.endSnapshot = endSnapshot;
            this.data = data;
        }
    }

    private static final class Stage2Capture {
        final List<SpinSegmentData> segments;
        final List<StationaryWindowData> windows;
        final StaticTiltSummary combinedStaticTilt;

        Stage2Capture(List<SpinSegmentData> segments, List<StationaryWindowData> windows,
                      StaticTiltSummary combinedStaticTilt) {
            this.segments = segments;
            this.windows = windows;
            this.combinedStaticTilt = combinedStaticTilt;
        }
    }

    static final class StationaryWindowData {
        final int index;
        final double startTimeSec;
        final double endTimeSec;
        final double ppBiasRadS;
        final double oqBiasRadS;
        final double diffBiasRadS; // oqBias - ppBias
        final double ppResidualStdRad;
        final double oqResidualStdRad;
        final double empiricalDiffArwRadPerSqrtSec;

        StationaryWindowData(int index, double startTimeSec, double endTimeSec,
                             double ppBiasRadS, double oqBiasRadS, double diffBiasRadS,
                             double ppResidualStdRad, double oqResidualStdRad,
                             double empiricalDiffArwRadPerSqrtSec) {
            this.index = index;
            this.startTimeSec = startTimeSec;
            this.endTimeSec = endTimeSec;
            this.ppBiasRadS = ppBiasRadS;
            this.oqBiasRadS = oqBiasRadS;
            this.diffBiasRadS = diffBiasRadS;
            this.ppResidualStdRad = ppResidualStdRad;
            this.oqResidualStdRad = oqResidualStdRad;
            this.empiricalDiffArwRadPerSqrtSec = empiricalDiffArwRadPerSqrtSec;
        }
    }

    static final class SpinSegmentData {
        final int index;
        final int speedBucket; // 0 = low speed, 1 = high speed
        final int dir;         // +1 = CCW, -1 = CW
        final double targetSpeedRadS;
        final double startTimeSec;
        final double endTimeSec;
        final double durationSec;
        final double midTimeSec;
        final double dThetaPpRad;
        final double dThetaOqRad;
        final double maxUnwrapStepRad;
        final boolean wrapCompromised;
        final int oqCrcErrors;
        final int ppCrcErrors;
        final double dynamicTiltRmsRad;
        final double maxTiltExcursionRad;
        final double peakAbsOmegaPpRadS;
        final double peakAbsOmegaOqRadS;

        SpinSegmentData(int index, int speedBucket, int dir, double targetSpeedRadS,
                        double startTimeSec, double endTimeSec, double durationSec, double midTimeSec,
                        double dThetaPpRad, double dThetaOqRad,
                        double maxUnwrapStepRad, boolean wrapCompromised,
                        int oqCrcErrors, int ppCrcErrors,
                        double dynamicTiltRmsRad, double maxTiltExcursionRad,
                        double peakAbsOmegaPpRadS, double peakAbsOmegaOqRadS) {
            this.index = index;
            this.speedBucket = speedBucket;
            this.dir = dir;
            this.targetSpeedRadS = targetSpeedRadS;
            this.startTimeSec = startTimeSec;
            this.endTimeSec = endTimeSec;
            this.durationSec = durationSec;
            this.midTimeSec = midTimeSec;
            this.dThetaPpRad = dThetaPpRad;
            this.dThetaOqRad = dThetaOqRad;
            this.maxUnwrapStepRad = maxUnwrapStepRad;
            this.wrapCompromised = wrapCompromised;
            this.oqCrcErrors = oqCrcErrors;
            this.ppCrcErrors = ppCrcErrors;
            this.dynamicTiltRmsRad = dynamicTiltRmsRad;
            this.maxTiltExcursionRad = maxTiltExcursionRad;
            this.peakAbsOmegaPpRadS = peakAbsOmegaPpRadS;
            this.peakAbsOmegaOqRadS = peakAbsOmegaOqRadS;
        }
    }

    static final class CalibrationConfig {
        final double oqQuantStepRad;
        final double ppQuantStepRad;
        final double oqArwRadPerSqrtSec;
        final double ppArwRadPerSqrtSec;
        final double oqRrwRadPerSec32;
        final double ppRrwRadPerSec32;
        final double pinpointFactoryRelError;
        final double maxDynamicTiltExcursionRad;
        final double outlierZThreshold;
        final double huberDelta;
        final double speedNonlinearityZThreshold;
        final double speedNonlinearityMinDiffPpm;
        final double verifyPassAbsPpm;
        final double verifyPassSigmaMult;

        CalibrationConfig(double oqQuantStepRad, double ppQuantStepRad,
                          double oqArwRadPerSqrtSec, double ppArwRadPerSqrtSec,
                          double oqRrwRadPerSec32, double ppRrwRadPerSec32,
                          double pinpointFactoryRelError, double maxDynamicTiltExcursionRad,
                          double outlierZThreshold, double huberDelta,
                          double speedNonlinearityZThreshold, double speedNonlinearityMinDiffPpm,
                          double verifyPassAbsPpm, double verifyPassSigmaMult) {
            this.oqQuantStepRad = oqQuantStepRad;
            this.ppQuantStepRad = ppQuantStepRad;
            this.oqArwRadPerSqrtSec = oqArwRadPerSqrtSec;
            this.ppArwRadPerSqrtSec = ppArwRadPerSqrtSec;
            this.oqRrwRadPerSec32 = oqRrwRadPerSec32;
            this.ppRrwRadPerSec32 = ppRrwRadPerSec32;
            this.pinpointFactoryRelError = pinpointFactoryRelError;
            this.maxDynamicTiltExcursionRad = maxDynamicTiltExcursionRad;
            this.outlierZThreshold = outlierZThreshold;
            this.huberDelta = huberDelta;
            this.speedNonlinearityZThreshold = speedNonlinearityZThreshold;
            this.speedNonlinearityMinDiffPpm = speedNonlinearityMinDiffPpm;
            this.verifyPassAbsPpm = verifyPassAbsPpm;
            this.verifyPassSigmaMult = verifyPassSigmaMult;
        }

        static CalibrationConfig defaults() {
            return new CalibrationConfig(
                    OCTOQUAD_HEADING_LSB_RAD, // Exact 0.0002 rad (1/5000 rad) int16 LSB
                    3.8e-6,                   // Pinpoint float32 ULP at ~38 rad
                    6.63e-5,                  // 3.8 mdps/sqrt(Hz) conservative LSM6DSV16X ARW
                    6.63e-5,                  // Conservative STM LSM6-family Pinpoint ARW
                    5.0e-6,                   // Conservative in-run bias random walk (rad/s^(3/2))
                    5.0e-6,                   // Conservative in-run bias random walk (rad/s^(3/2))
                    2.0e-5,                   // goBILDA factory calibration spec: +/-0.002% = 20 ppm
                    Math.toRadians(4.0),      // Reject segment if robot tips/bounces > 4 deg
                    4.0,                      // 4-sigma outlier trigger for Huber-IRLS fallback
                    2.5,                      // Huber delta when robust fallback activates
                    2.5,                      // 2-speed nonlinearity z-test threshold
                    100.0,                    // Ignore sub-100 ppm speed differences
                    200.0,                    // Stage 3 verify absolute residual tolerance (0.02% = 0.072 deg/turn)
                    3.0                       // Stage 3 verify 3-sigma statistical gate
            );
        }
    }

    static final class SegmentDiagnostic {
        final int index;
        final int speedBucket;
        final int dir;
        final double dThetaPpRad;
        final double dThetaOqRad;
        final double rawRatio;
        final double standardizedResidual;
        final double robustWeight;
        final double dynamicTiltRmsRad;
        final String status;

        SegmentDiagnostic(int index, int speedBucket, int dir,
                          double dThetaPpRad, double dThetaOqRad, double rawRatio,
                          double standardizedResidual, double robustWeight,
                          double dynamicTiltRmsRad, String status) {
            this.index = index;
            this.speedBucket = speedBucket;
            this.dir = dir;
            this.dThetaPpRad = dThetaPpRad;
            this.dThetaOqRad = dThetaOqRad;
            this.rawRatio = rawRatio;
            this.standardizedResidual = standardizedResidual;
            this.robustWeight = robustWeight;
            this.dynamicTiltRmsRad = dynamicTiltRmsRad;
            this.status = status;
        }
    }

    static final class CalibrationResult {
        final double recommendedScalar;
        final float recommendedScalarFloat;
        final double crlbSeScalar;
        final double reportedSeScalar;
        final double stochasticCrlbPpm;
        final double stochasticReportedPpm;
        final double orthogonalityEfficiency;
        final double reducedChiSquared;
        final boolean usedRobustWeights;
        final int outlierCount;
        final int usedSegments;
        final int totalSegments;

        final double inMotionBiasRadS;
        final double inMotionBiasDriftRadS2;
        final double meanStationaryDiffBiasRadS;
        final double motionMinusStationaryBiasRadS;
        final double effectiveDiffArwRadPerSqrtSec;

        final double quadraticDriftShiftPpm;
        final double lowSpeedScalar;
        final double lowSpeedSeScalar;
        final double highSpeedScalar;
        final double highSpeedSeScalar;
        final double speedDiffPpm;
        final double speedZScore;
        final boolean speedNonlinearityWarning;
        final double ccwCwAsymPpm;

        final StaticTiltSummary staticTilt;
        final double tiltCompensatedScalar;
        final double maxDynamicTiltRmsRad;
        final double pinpointFactoryPpm;
        final double pinpointStaticTiltPpm;
        final double dynamicWobblePpm;
        final double float32QuantPpm;
        final double totalSystematicBoundPpm;
        final double totalRss1SigmaPpm;

        final List<SegmentDiagnostic> segmentDiagnostics;

        CalibrationResult(double recommendedScalar, float recommendedScalarFloat,
                          double crlbSeScalar, double reportedSeScalar,
                          double stochasticCrlbPpm, double stochasticReportedPpm,
                          double orthogonalityEfficiency, double reducedChiSquared,
                          boolean usedRobustWeights, int outlierCount,
                          int usedSegments, int totalSegments,
                          double inMotionBiasRadS, double inMotionBiasDriftRadS2,
                          double meanStationaryDiffBiasRadS, double motionMinusStationaryBiasRadS,
                          double effectiveDiffArwRadPerSqrtSec,
                          double quadraticDriftShiftPpm,
                          double lowSpeedScalar, double lowSpeedSeScalar,
                          double highSpeedScalar, double highSpeedSeScalar,
                          double speedDiffPpm, double speedZScore, boolean speedNonlinearityWarning,
                          double ccwCwAsymPpm,
                          StaticTiltSummary staticTilt, double tiltCompensatedScalar,
                          double maxDynamicTiltRmsRad,
                          double pinpointFactoryPpm, double pinpointStaticTiltPpm,
                          double dynamicWobblePpm, double float32QuantPpm,
                          double totalSystematicBoundPpm, double totalRss1SigmaPpm,
                          List<SegmentDiagnostic> segmentDiagnostics) {
            this.recommendedScalar = recommendedScalar;
            this.recommendedScalarFloat = recommendedScalarFloat;
            this.crlbSeScalar = crlbSeScalar;
            this.reportedSeScalar = reportedSeScalar;
            this.stochasticCrlbPpm = stochasticCrlbPpm;
            this.stochasticReportedPpm = stochasticReportedPpm;
            this.orthogonalityEfficiency = orthogonalityEfficiency;
            this.reducedChiSquared = reducedChiSquared;
            this.usedRobustWeights = usedRobustWeights;
            this.outlierCount = outlierCount;
            this.usedSegments = usedSegments;
            this.totalSegments = totalSegments;
            this.inMotionBiasRadS = inMotionBiasRadS;
            this.inMotionBiasDriftRadS2 = inMotionBiasDriftRadS2;
            this.meanStationaryDiffBiasRadS = meanStationaryDiffBiasRadS;
            this.motionMinusStationaryBiasRadS = motionMinusStationaryBiasRadS;
            this.effectiveDiffArwRadPerSqrtSec = effectiveDiffArwRadPerSqrtSec;
            this.quadraticDriftShiftPpm = quadraticDriftShiftPpm;
            this.lowSpeedScalar = lowSpeedScalar;
            this.lowSpeedSeScalar = lowSpeedSeScalar;
            this.highSpeedScalar = highSpeedScalar;
            this.highSpeedSeScalar = highSpeedSeScalar;
            this.speedDiffPpm = speedDiffPpm;
            this.speedZScore = speedZScore;
            this.speedNonlinearityWarning = speedNonlinearityWarning;
            this.ccwCwAsymPpm = ccwCwAsymPpm;
            this.staticTilt = staticTilt;
            this.tiltCompensatedScalar = tiltCompensatedScalar;
            this.maxDynamicTiltRmsRad = maxDynamicTiltRmsRad;
            this.pinpointFactoryPpm = pinpointFactoryPpm;
            this.pinpointStaticTiltPpm = pinpointStaticTiltPpm;
            this.dynamicWobblePpm = dynamicWobblePpm;
            this.float32QuantPpm = float32QuantPpm;
            this.totalSystematicBoundPpm = totalSystematicBoundPpm;
            this.totalRss1SigmaPpm = totalRss1SigmaPpm;
            this.segmentDiagnostics = segmentDiagnostics;
        }
    }

    static final class VerificationResult {
        final float appliedScalar;
        final double measuredResidualScalar;
        final double residualScaleErrorPpm;
        final double residualDegPerTurn;
        final double sePpm;
        final double ccwRatio;
        final double cwRatio;
        final double passTolerancePpm;
        final boolean passed;
        final boolean suspectedFormulaInversion;

        VerificationResult(float appliedScalar, double measuredResidualScalar,
                           double residualScaleErrorPpm, double residualDegPerTurn,
                           double sePpm, double ccwRatio, double cwRatio,
                           double passTolerancePpm, boolean passed,
                           boolean suspectedFormulaInversion) {
            this.appliedScalar = appliedScalar;
            this.measuredResidualScalar = measuredResidualScalar;
            this.residualScaleErrorPpm = residualScaleErrorPpm;
            this.residualDegPerTurn = residualDegPerTurn;
            this.sePpm = sePpm;
            this.ccwRatio = ccwRatio;
            this.cwRatio = cwRatio;
            this.passTolerancePpm = passTolerancePpm;
            this.passed = passed;
            this.suspectedFormulaInversion = suspectedFormulaInversion;
        }

        String verdictLabel() {
            if (suspectedFormulaInversion) {
                return "FAIL_INVERSION";
            }
            return passed ? "PASS" : "WARN";
        }
    }

    /**
     * Pure-Java metrology engine implementing exact Profile Errors-in-Variables MLE (York/Deming),
     * block-diagonal Fisher information &amp; CRLB computation, Huber-IRLS outlier protection,
     * 4-parameter quadratic drift invariance test, 2-speed nonlinearity test, and Stage 3 verification.
     */
    static final class CalibrationMath {

        private CalibrationMath() {
        }

        static final class EivFit {
            final double a; // y ~= a * x + b0*T + b1*t_tilde*T (+ b_even*|x| + b2*t_tilde^2*T)
            final double[] b;
            final double[] bSe;
            final double scalar; // s = 1 / a
            final double crlbSeScalar;
            final double reportedSeScalar;
            final double orthogonalityEfficiency;
            final double reducedChiSquared;
            final double[] residuals;
            final double[] stdResiduals;
            final double[] weights;
            final int degreesOfFreedom;

            EivFit(double a, double[] b, double[] bSe, double scalar, double crlbSeScalar, double reportedSeScalar,
                   double orthogonalityEfficiency, double reducedChiSquared,
                   double[] residuals, double[] stdResiduals, double[] weights, int degreesOfFreedom) {
                this.a = a;
                this.b = b;
                this.bSe = bSe;
                this.scalar = scalar;
                this.crlbSeScalar = crlbSeScalar;
                this.reportedSeScalar = reportedSeScalar;
                this.orthogonalityEfficiency = orthogonalityEfficiency;
                this.reducedChiSquared = reducedChiSquared;
                this.residuals = residuals;
                this.stdResiduals = stdResiduals;
                this.weights = weights;
                this.degreesOfFreedom = degreesOfFreedom;
            }
        }

        private static final class ProfileEval {
            final double objective;
            final double derivative;
            final double[] b;
            final double[] residuals;
            final double[] variances;
            final double[] weights;

            ProfileEval(double objective, double derivative, double[] b,
                        double[] residuals, double[] variances, double[] weights) {
                this.objective = objective;
                this.derivative = derivative;
                this.b = b;
                this.residuals = residuals;
                this.variances = variances;
                this.weights = weights;
            }
        }

        static double normalizeRadians(double angleRad) {
            double wrapped = angleRad % (2.0 * Math.PI);
            if (wrapped > Math.PI) wrapped -= 2.0 * Math.PI;
            if (wrapped <= -Math.PI) wrapped += 2.0 * Math.PI;
            return wrapped;
        }

        /**
         * Ordinary linear regression of values vs. times during a stationary window.
         *
         * @return {@code [slopePerSec, residualStd]}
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

        static StationaryWindowData analyzeStationaryWindow(
                int index, double startTimeSec, double endTimeSec,
                List<Double> times, List<Double> ppHeadings, List<Double> oqHeadings) {
            double[] ppReg = linearRegressionSlopeAndStd(times, ppHeadings);
            double[] oqReg = linearRegressionSlopeAndStd(times, oqHeadings);
            double diffBias = oqReg[0] - ppReg[0];

            // Estimate empirical differential ARW from multi-step (~0.25 s) stationary increments
            // to avoid quantization dominance at 20 ms step spacing.
            double empArw = 0.0;
            int n = Math.min(times.size(), Math.min(ppHeadings.size(), oqHeadings.size()));
            if (n >= 16) {
                int stride = Math.max(1, n / 6);
                double sumNormSq = 0.0;
                int pairs = 0;
                for (int i = 0; i + stride < n; i += stride) {
                    double dt = times.get(i + stride) - times.get(i);
                    if (dt > 0.05) {
                        double dDiff = (oqHeadings.get(i + stride) - oqHeadings.get(i))
                                - (ppHeadings.get(i + stride) - ppHeadings.get(i))
                                - diffBias * dt;
                        // Subtract theoretical OctoQuad quantization variance before taking sqrt
                        double excessVar = Math.max(0.0, dDiff * dDiff - (OCTOQUAD_HEADING_LSB_RAD * OCTOQUAD_HEADING_LSB_RAD) / 6.0);
                        sumNormSq += excessVar / dt;
                        pairs++;
                    }
                }
                if (pairs > 0) {
                    empArw = Math.sqrt(sumNormSq / pairs);
                }
            }

            return new StationaryWindowData(
                    index, startTimeSec, endTimeSec,
                    ppReg[0], oqReg[0], diffBias,
                    ppReg[1], oqReg[1], empArw
            );
        }

        /**
         * Primary solver: integrity filtering, empirical noise flooring, exact Profile EIV-MLE
         * with optional Huber-IRLS outlier guard, denoised Fisher Information &amp; CRLB,
         * quadratic-drift check, 2-speed nonlinearity test, and full physical error budget.
         */
        static CalibrationResult solve(List<SpinSegmentData> rawSegments,
                                       List<StationaryWindowData> windows,
                                       StaticTiltSummary staticTilt,
                                       CalibrationConfig cfg) {
            if (rawSegments == null || rawSegments.size() < 2) {
                throw new IllegalArgumentException("At least 2 spin segments are required.");
            }
            StaticTiltSummary tilt = staticTilt != null ? staticTilt : StaticTiltSummary.unavailable();

            // 1. Stationary diagnostics & empirical ARW floor
            double meanStatDiffBias = 0.0;
            double empDiffArwSqSum = 0.0;
            int empArwCount = 0;
            if (windows != null && !windows.isEmpty()) {
                for (StationaryWindowData w : windows) {
                    meanStatDiffBias += w.diffBiasRadS;
                    if (w.empiricalDiffArwRadPerSqrtSec > 0.0) {
                        empDiffArwSqSum += w.empiricalDiffArwRadPerSqrtSec * w.empiricalDiffArwRadPerSqrtSec;
                        empArwCount++;
                    }
                }
                meanStatDiffBias /= windows.size();
            }
            double priorDiffArwSq = cfg.oqArwRadPerSqrtSec * cfg.oqArwRadPerSqrtSec
                    + cfg.ppArwRadPerSqrtSec * cfg.ppArwRadPerSqrtSec;
            double empDiffArwSq = empArwCount > 0 ? (empDiffArwSqSum / empArwCount) : 0.0;
            // Never undercut physical datasheet noise floor; inflate only if robot vibration is higher
            double arwScaleFactor = empDiffArwSq > priorDiffArwSq ? Math.sqrt(empDiffArwSq / priorDiffArwSq) : 1.0;
            double effOqArw = cfg.oqArwRadPerSqrtSec * arwScaleFactor;
            double effPpArw = cfg.ppArwRadPerSqrtSec * arwScaleFactor;
            double effDiffArw = Math.hypot(effOqArw, effPpArw);

            // 2. Hard physical integrity screening
            List<SpinSegmentData> valid = new ArrayList<>(rawSegments.size());
            String[] rejectReasons = new String[rawSegments.size()];
            int[] validToRawIdx = new int[rawSegments.size()];
            int validCount = 0;

            for (int i = 0; i < rawSegments.size(); i++) {
                SpinSegmentData s = rawSegments.get(i);
                String reason = checkSegmentIntegrity(s, cfg);
                if (reason == null) {
                    validToRawIdx[validCount++] = i;
                    valid.add(s);
                } else {
                    rejectReasons[i] = reason;
                }
            }
            if (valid.size() < 2) {
                throw new IllegalArgumentException(
                        "Fewer than 2 physically valid segments survived integrity checks (" + valid.size() + "/" + rawSegments.size() + ").");
            }

            // 3. Build per-segment EIV inputs & physical noise variances
            int m = valid.size();
            double[] x = new double[m];
            double[] y = new double[m];
            double[] dur = new double[m];
            double[] tMid = new double[m];
            double[] varX = new double[m];
            double[] varY = new double[m];
            double sumMid = 0.0;
            double sumDynRmsSq = 0.0;
            double maxDynRms = 0.0;

            for (int i = 0; i < m; i++) {
                SpinSegmentData s = valid.get(i);
                x[i] = s.dThetaPpRad;
                y[i] = s.dThetaOqRad;
                dur[i] = Math.max(1e-3, s.durationSec);
                tMid[i] = s.midTimeSec;
                sumMid += tMid[i];

                varX[i] = (cfg.ppQuantStepRad * cfg.ppQuantStepRad) / 6.0
                        + effPpArw * effPpArw * dur[i]
                        + (1.0 / 3.0) * cfg.ppRrwRadPerSec32 * cfg.ppRrwRadPerSec32 * dur[i] * dur[i] * dur[i];
                varY[i] = (cfg.oqQuantStepRad * cfg.oqQuantStepRad) / 6.0
                        + effOqArw * effOqArw * dur[i]
                        + (1.0 / 3.0) * cfg.oqRrwRadPerSec32 * cfg.oqRrwRadPerSec32 * dur[i] * dur[i] * dur[i];

                sumDynRmsSq += s.dynamicTiltRmsRad * s.dynamicTiltRmsRad;
                maxDynRms = Math.max(maxDynRms, s.dynamicTiltRmsRad);
            }
            double tCenter = sumMid / m;
            double[] tCentered = new double[m];
            for (int i = 0; i < m; i++) {
                tCentered[i] = tMid[i] - tCenter;
            }

            // 4. Primary Profile EIV-MLE:
            //    - For m >= 5 with 2 distinct speeds: 4-param (a, b0, b1, b_even) using [T, t*T, |x|]
            //      cancels constant bias (even if ZUPT-masked), linear thermal drift, CW/CCW scale
            //      asymmetry, AND centripetal g-sensitivity identically while keeping 100% CRLB efficiency.
            //    - For m == 4 or single-speed: 3-param (a, b0, b1).
            //    - For m <= 3: 2-param (a, b0).
            boolean hasTwoSpeeds = hasTwoDistinctSpeeds(x, dur);
            int baseBiasOrder = m >= 4 ? 2 : 1;
            boolean useEvenBasis = (m >= 5) && hasTwoSpeeds;
            double[] ones = new double[m];
            Arrays.fill(ones, 1.0);
            EivFit baseFit = fitProfileEivMle(x, y, dur, tCentered, varX, varY, ones, baseBiasOrder, useEvenBasis);

            // 5. Disambiguate global quadratic thermal drift (b2 * t^2 * T) vs. single-segment outlier
            //    using 5-param quadratic model + Leave-One-Out (LOO) residual test.
            EivFit quadCandidate = null;
            boolean promoteQuadratic = false;
            if (m >= 6) {
                quadCandidate = fitProfileEivMle(x, y, dur, tCentered, varX, varY, ones, 3, useEvenBasis);
                int b2Idx = useEvenBasis ? 3 : 2;
                double b2Z = Math.abs(quadCandidate.b[b2Idx]) / Math.max(1e-18, quadCandidate.bSe[b2Idx]);
                double bestLooChi2 = computeBestLeaveOneOutReducedChi2(
                        x, y, dur, tCentered, varX, varY, baseBiasOrder, useEvenBasis);
                // Promote quadratic thermal drift model if b2 is highly significant (>3-sigma) AND
                // explains the data cleanly (better than dropping any single outlier segment).
                if (b2Z > 3.0 && quadCandidate.reducedChiSquared <= Math.max(2.0, 0.5 * bestLooChi2)) {
                    promoteQuadratic = true;
                }
            }

            int activeBiasOrder = promoteQuadratic ? 3 : baseBiasOrder;
            EivFit exactFit = promoteQuadratic ? quadCandidate : baseFit;

            // 6. MAD-scaled outlier detection & LOO-initialized Huber -> Tukey Biweight IRLS fallback.
            //    Scaling by max(1.0, 1.4826 * median(|z|)) ensures globally elevated vibration noise
            //    inflates SE honestly via reduced-chi^2 instead of falsely rejecting clean segments,
            //    while a genuine single-segment glitch (>4x MAD scale) is cleanly zeroed out.
            double baseMadScale = computeMadScale(exactFit.stdResiduals);
            boolean triggerRobust = false;
            for (double z : exactFit.stdResiduals) {
                if (Math.abs(z) / baseMadScale > cfg.outlierZThreshold) {
                    triggerRobust = true;
                    break;
                }
            }
            boolean usedRobust = false;
            EivFit finalFit = exactFit;
            double[] robWeights = ones.clone();

            if (triggerRobust && m >= 6) {
                usedRobust = true;
                double[] looZ = computeLeaveOneOutZScores(
                        x, y, dur, tCentered, varX, varY, activeBiasOrder, useEvenBasis);
                double looScale = computeMadScale(looZ);
                double[] initW = new double[m];
                for (int i = 0; i < m; i++) {
                    double az = Math.abs(looZ[i]) / looScale;
                    initW[i] = az <= cfg.huberDelta ? 1.0 : (cfg.huberDelta / az);
                }
                EivFit curr = fitProfileEivMle(
                        x, y, dur, tCentered, varX, varY, initW, activeBiasOrder, useEvenBasis);
                robWeights = initW;

                // Refine with Huber (4 passes) then Tukey Biweight (4 passes) to zero gross glitches
                for (int iter = 0; iter < 8; iter++) {
                    double currScale = computeMadScale(curr.stdResiduals);
                    double[] nextRob = new double[m];
                    int activeCount = 0;
                    for (int i = 0; i < m; i++) {
                        double az = Math.abs(curr.stdResiduals[i]) / currScale;
                        if (iter < 4) {
                            nextRob[i] = az <= cfg.huberDelta ? 1.0 : (cfg.huberDelta / az);
                        } else {
                            double cTukey = 4.685;
                            if (az >= cTukey) {
                                nextRob[i] = 0.0;
                            } else {
                                double u = az / cTukey;
                                double t2 = 1.0 - u * u;
                                nextRob[i] = t2 * t2;
                            }
                        }
                        if (nextRob[i] > 1e-6) {
                            activeCount++;
                        }
                    }
                    if (activeCount < activeBiasOrder + 2) {
                        break; // Safety floor: never collapse below identifiable sample count
                    }
                    robWeights = nextRob;
                    curr = fitProfileEivMle(
                            x, y, dur, tCentered, varX, varY, robWeights, activeBiasOrder, useEvenBasis);
                }
                finalFit = curr;
            }

            // Count true outliers from the FINAL converged MAD-scaled standardized residuals
            double finalMadScale = computeMadScale(finalFit.stdResiduals);
            int outlierCount = 0;
            for (double z : finalFit.stdResiduals) {
                if (Math.abs(z) / finalMadScale > cfg.outlierZThreshold) {
                    outlierCount++;
                }
            }

            // 7. Quadratic thermal drift sensitivity diagnostic (compare 4-param vs 5-param)
            double quadShiftPpm = 0.0;
            if (m >= 6) {
                EivFit fitNoQuad = promoteQuadratic
                        ? fitProfileEivMle(x, y, dur, tCentered, varX, varY, robWeights, baseBiasOrder, useEvenBasis)
                        : finalFit;
                EivFit fitWithQuad = promoteQuadratic
                        ? finalFit
                        : fitProfileEivMle(x, y, dur, tCentered, varX, varY, robWeights, 3, useEvenBasis);
                quadShiftPpm = ((fitWithQuad.scalar - fitNoQuad.scalar) / finalFit.scalar) * 1e6;
            }

            // 8. Per-speed subset EIV-MLE & 2-speed gyro nonlinearity test
            double lowScalar = Double.NaN, lowSe = Double.NaN;
            double highScalar = Double.NaN, highSe = Double.NaN;
            double speedDiffPpm = 0.0;
            double speedZ = 0.0;
            boolean speedWarn = false;

            EivFit lowFit = fitSubsetBySpeedBucket(valid, 0, tCenter, effPpArw, effOqArw, cfg);
            EivFit highFit = fitSubsetBySpeedBucket(valid, 1, tCenter, effPpArw, effOqArw, cfg);
            if (lowFit != null && highFit != null) {
                lowScalar = lowFit.scalar;
                lowSe = lowFit.reportedSeScalar;
                highScalar = highFit.scalar;
                highSe = highFit.reportedSeScalar;
                speedDiffPpm = ((highScalar - lowScalar) / finalFit.scalar) * 1e6;
                double denomSe = Math.hypot(lowSe, highSe);
                speedZ = denomSe > 1e-12 ? Math.abs(highScalar - lowScalar) / denomSe : 0.0;
                speedWarn = (speedZ > cfg.speedNonlinearityZThreshold)
                        && (Math.abs(speedDiffPpm) > cfg.speedNonlinearityMinDiffPpm);
            }

            // 9. Pure CW vs CCW scale asymmetry (directly from joint b_even coefficient when available)
            double ccwCwAsymPpm;
            if (useEvenBasis && finalFit.b.length >= 3) {
                double deltaA = finalFit.b[2]; // coefficient of |x_i|
                ccwCwAsymPpm = (-2.0 * deltaA / Math.max(1e-9, finalFit.a)) * 1e6;
            } else {
                ccwCwAsymPpm = computeCcwCwAsymmetryPpm(valid, finalFit.a, meanStatDiffBias, finalFit.scalar);
            }

            // 9. Complete Physical Accuracy & Precision Error Budget
            double recScalar = finalFit.scalar;
            float recScalarFloat = (float) recScalar;
            double stochasticCrlbPpm = (finalFit.crlbSeScalar / recScalar) * 1e6;
            double stochasticReportedPpm = (finalFit.reportedSeScalar / recScalar) * 1e6;
            double float32QuantPpm = (0.5 * Math.ulp(recScalarFloat) / recScalar) * 1e6;
            double ppFactoryPpm = cfg.pinpointFactoryRelError * 1e6;
            double ppTiltPpm = tilt.hasSamples() ? tilt.cosineAttenuationPpm : 0.0;
            double meanDynRmsSq = sumDynRmsSq / m;
            double dynWobblePpm = 0.5 * meanDynRmsSq * 1e6;

            double totalSysPpm = ppFactoryPpm + ppTiltPpm + dynWobblePpm + float32QuantPpm;
            double totalRssPpm = Math.sqrt(
                    stochasticReportedPpm * stochasticReportedPpm
                            + ppFactoryPpm * ppFactoryPpm
                            + ppTiltPpm * ppTiltPpm
                            + dynWobblePpm * dynWobblePpm
                            + float32QuantPpm * float32QuantPpm
            );
            double tiltCompScalar = tilt.hasSamples() && tilt.cosTilt > 1e-6
                    ? (recScalar / tilt.cosTilt)
                    : recScalar;

            double b0 = finalFit.b.length >= 1 ? finalFit.b[0] : 0.0;
            double b1 = finalFit.b.length >= 2 ? finalFit.b[1] : 0.0;

            // 10. Per-segment diagnostic table
            List<SegmentDiagnostic> diags = new ArrayList<>(rawSegments.size());
            int vIdx = 0;
            for (int rIdx = 0; rIdx < rawSegments.size(); rIdx++) {
                SpinSegmentData s = rawSegments.get(rIdx);
                double rawRatio = Math.abs(s.dThetaOqRad) > 1e-6 ? (s.dThetaPpRad / s.dThetaOqRad) : Double.NaN;
                if (rejectReasons[rIdx] != null) {
                    diags.add(new SegmentDiagnostic(
                            s.index, s.speedBucket, s.dir, s.dThetaPpRad, s.dThetaOqRad,
                            rawRatio, Double.NaN, 0.0, s.dynamicTiltRmsRad, "REJ:" + rejectReasons[rIdx]));
                } else {
                    double z = finalFit.stdResiduals[vIdx];
                    double rw = robWeights[vIdx];
                    String st = (Math.abs(z) / finalMadScale) > cfg.outlierZThreshold ? "OUTLIER" : "OK";
                    diags.add(new SegmentDiagnostic(
                            s.index, s.speedBucket, s.dir, s.dThetaPpRad, s.dThetaOqRad,
                            rawRatio, z, rw, s.dynamicTiltRmsRad, st));
                    vIdx++;
                }
            }

            return new CalibrationResult(
                    recScalar, recScalarFloat,
                    finalFit.crlbSeScalar, finalFit.reportedSeScalar,
                    stochasticCrlbPpm, stochasticReportedPpm,
                    finalFit.orthogonalityEfficiency, finalFit.reducedChiSquared,
                    usedRobust, outlierCount, m, rawSegments.size(),
                    b0, b1, meanStatDiffBias, b0 - meanStatDiffBias, effDiffArw,
                    quadShiftPpm,
                    lowScalar, lowSe, highScalar, highSe, speedDiffPpm, speedZ, speedWarn,
                    ccwCwAsymPpm,
                    tilt, tiltCompScalar, maxDynRms,
                    ppFactoryPpm, ppTiltPpm, dynWobblePpm, float32QuantPpm,
                    totalSysPpm, totalRssPpm,
                    diags
            );
        }

        private static String checkSegmentIntegrity(SpinSegmentData s, CalibrationConfig cfg) {
            if (s.wrapCompromised) {
                return "WRAP_GAP";
            }
            if (!Double.isFinite(s.dThetaPpRad) || !Double.isFinite(s.dThetaOqRad)) {
                return "NON_FINITE";
            }
            if (Math.abs(s.dThetaPpRad) < 1.0 || Math.abs(s.dThetaOqRad) < 1.0) {
                return "TOO_SHORT";
            }
            if (Math.signum(s.dThetaPpRad) != Math.signum(s.dThetaOqRad)) {
                return "SIGN_MISMATCH";
            }
            double ratio = s.dThetaPpRad / s.dThetaOqRad;
            if (ratio < 0.85 || ratio > 1.15) {
                return "RATIO_RANGE";
            }
            if (s.maxTiltExcursionRad > cfg.maxDynamicTiltExcursionRad) {
                return "EXCESS_TILT";
            }
            return null;
        }

        private static EivFit fitSubsetBySpeedBucket(
                List<SpinSegmentData> valid, int bucket, double tCenter,
                double effPpArw, double effOqArw, CalibrationConfig cfg) {
            List<SpinSegmentData> sub = new ArrayList<>();
            boolean hasCcw = false;
            boolean hasCw = false;
            for (SpinSegmentData s : valid) {
                if (s.speedBucket == bucket) {
                    sub.add(s);
                    if (s.dir > 0) hasCcw = true;
                    if (s.dir < 0) hasCw = true;
                }
            }
            if (sub.size() < 2 || !hasCcw || !hasCw) {
                return null;
            }
            int k = sub.size();
            double[] x = new double[k];
            double[] y = new double[k];
            double[] dur = new double[k];
            double[] tc = new double[k];
            double[] varX = new double[k];
            double[] varY = new double[k];
            double[] ones = new double[k];
            for (int i = 0; i < k; i++) {
                SpinSegmentData s = sub.get(i);
                x[i] = s.dThetaPpRad;
                y[i] = s.dThetaOqRad;
                dur[i] = Math.max(1e-3, s.durationSec);
                tc[i] = s.midTimeSec - tCenter;
                varX[i] = (cfg.ppQuantStepRad * cfg.ppQuantStepRad) / 6.0
                        + effPpArw * effPpArw * dur[i]
                        + (1.0 / 3.0) * cfg.ppRrwRadPerSec32 * cfg.ppRrwRadPerSec32 * dur[i] * dur[i] * dur[i];
                varY[i] = (cfg.oqQuantStepRad * cfg.oqQuantStepRad) / 6.0
                        + effOqArw * effOqArw * dur[i]
                        + (1.0 / 3.0) * cfg.oqRrwRadPerSec32 * cfg.oqRrwRadPerSec32 * dur[i] * dur[i] * dur[i];
                ones[i] = 1.0;
            }
            int order = k >= 4 ? 2 : 1;
            return fitProfileEivMle(x, y, dur, tc, varX, varY, ones, order);
        }

        private static double computeCcwCwAsymmetryPpm(
                List<SpinSegmentData> valid, double aHat, double meanStatDiffBias, double refScalar) {
            // In segment i: r_even_i = y_i - aHat * x_i = b0 * T_i + deltaA * |x_i| + noise.
            // With 2 distinct speeds (wH = 3 * wL), regressing r_even_i / T_i vs |x_i| / T_i = |omega_i|
            // cleanly separates pure CW/CCW scale asymmetry (deltaA) from constant in-motion bias (b0),
            // even if firmware ZUPT masks b0 during stationary windows.
            double sumW = 0.0, sumW2 = 0.0, sumR = 0.0, sumWR = 0.0;
            double minW = Double.POSITIVE_INFINITY, maxW = Double.NEGATIVE_INFINITY;
            int n = 0;
            for (SpinSegmentData s : valid) {
                double t = Math.max(1e-3, s.durationSec);
                double w = Math.abs(s.dThetaPpRad) / t;
                double rateRes = (s.dThetaOqRad - aHat * s.dThetaPpRad) / t;
                sumW += w;
                sumW2 += w * w;
                sumR += rateRes;
                sumWR += w * rateRes;
                minW = Math.min(minW, w);
                maxW = Math.max(maxW, w);
                n++;
            }
            if (n >= 4 && (maxW - minW) > 0.35) {
                double denom = n * sumW2 - sumW * sumW;
                if (denom > 1e-9) {
                    double deltaA = (n * sumWR - sumW * sumR) / denom;
                    // a_+ = a + deltaA, a_- = a - deltaA => (s_+ - s_-) / s ~= -2 * deltaA / a
                    return (-2.0 * deltaA / Math.max(1e-9, aHat)) * 1e6;
                }
            }

            // Fallback for single-speed datasets: subtract stationary differential bias
            double numCcw = 0.0, denCcw = 0.0;
            double numCw = 0.0, denCw = 0.0;
            for (SpinSegmentData s : valid) {
                double yCorr = s.dThetaOqRad - meanStatDiffBias * s.durationSec;
                if (s.dir > 0) {
                    numCcw += s.dThetaPpRad * yCorr;
                    denCcw += s.dThetaPpRad * s.dThetaPpRad;
                } else {
                    numCw += s.dThetaPpRad * yCorr;
                    denCw += s.dThetaPpRad * s.dThetaPpRad;
                }
            }
            if (denCcw < 1.0 || denCw < 1.0 || Math.abs(numCcw) < 1e-6 || Math.abs(numCw) < 1e-6) {
                return 0.0;
            }
            double sCcw = denCcw / numCcw;
            double sCw = denCw / numCw;
            return ((sCcw - sCw) / refScalar) * 1e6;
        }

        /**
         * Overload preserving exact symmetric 2/3-parameter EIV-MLE (no {@code |x|} regressor).
         */
        static EivFit fitProfileEivMle(
                double[] x, double[] y, double[] dur, double[] tCentered,
                double[] varX, double[] varY, double[] robWeights, int biasOrder) {
            return fitProfileEivMle(x, y, dur, tCentered, varX, varY, robWeights, biasOrder, false);
        }

        /**
         * Exact Profile Errors-in-Variables Maximum Likelihood Estimator (York/Deming):
         * minimizes {@code J(a, b) = sum_i robW_i * (y_i - a*x_i - z_i^T b)^2 / (varY_i + a^2 * varX_i)}
         * by finding the exact root of the envelope derivative {@code dJ/da = 0}.
         *
         * <p>Zero attenuation bias (even in finite samples) and exact symmetry under {@code x <-> y}
         * when {@code includeEvenSpeed == false}.
         */
        static EivFit fitProfileEivMle(
                double[] x, double[] y, double[] dur, double[] tCentered,
                double[] varX, double[] varY, double[] robWeights, int biasOrder, boolean includeEvenSpeed) {
            int m = x.length;
            double[][] z = buildBiasBasis(x, dur, tCentered, biasOrder, includeEvenSpeed);
            int nb = z[0].length;

            // Initial guess a0 from simple weighted ratio
            double num0 = 0.0;
            double den0 = 0.0;
            for (int i = 0; i < m; i++) {
                double w0 = robWeights[i] / Math.max(1e-18, varY[i] + varX[i]);
                num0 += w0 * x[i] * y[i];
                den0 += w0 * x[i] * x[i];
            }
            double aInit = den0 > 1e-12 ? num0 / den0 : 1.0;
            aInit = Range.clip(aInit, 0.5, 2.0);

            // Safeguarded bracketed secant / bisection on J'(a) = 0
            double lo = Math.max(0.25, aInit - 0.25);
            double hi = Math.min(4.0, aInit + 0.25);
            double dLo = evaluateProfile(lo, x, y, z, varX, varY, robWeights).derivative;
            double dHi = evaluateProfile(hi, x, y, z, varX, varY, robWeights).derivative;

            // Expand bracket if necessary
            int expand = 0;
            while (dLo * dHi > 0.0 && expand < 6) {
                lo = Math.max(0.05, lo * 0.5);
                hi = Math.min(20.0, hi * 2.0);
                dLo = evaluateProfile(lo, x, y, z, varX, varY, robWeights).derivative;
                dHi = evaluateProfile(hi, x, y, z, varX, varY, robWeights).derivative;
                expand++;
            }

            double aHat = aInit;
            if (dLo * dHi <= 0.0) {
                double aCurr = aInit;
                double dCurr = evaluateProfile(aCurr, x, y, z, varX, varY, robWeights).derivative;
                int lastSide = 0;
                for (int iter = 0; iter < 80; iter++) {
                    if (Math.abs(dCurr) < 1e-13 || (hi - lo) < 1e-14) {
                        break;
                    }
                    if (dCurr * dLo > 0.0) {
                        lo = aCurr;
                        dLo = dCurr;
                        if (lastSide == -1) {
                            dHi *= 0.5; // Illinois damping prevents one-sided stalling
                        }
                        lastSide = -1;
                    } else {
                        hi = aCurr;
                        dHi = dCurr;
                        if (lastSide == +1) {
                            dLo *= 0.5;
                        }
                        lastSide = +1;
                    }
                    double secant = (Math.abs(dHi - dLo) > 1e-18)
                            ? (lo * dHi - hi * dLo) / (dHi - dLo)
                            : 0.5 * (lo + hi);
                    double margin = 0.05 * (hi - lo);
                    double next = ((iter % 4 != 3) && secant > lo + margin && secant < hi - margin)
                            ? secant
                            : 0.5 * (lo + hi);
                    aCurr = next;
                    dCurr = evaluateProfile(aCurr, x, y, z, varX, varY, robWeights).derivative;
                }
                aHat = aCurr;
            }

            ProfileEval best = evaluateProfile(aHat, x, y, z, varX, varY, robWeights);
            int p = 1 + nb;

            // Exact denoised Fisher Information Matrix I = H^T W H using latent Theta*_i
            double[][] info = new double[p][p];
            int activeM = 0;
            for (int i = 0; i < m; i++) {
                if (robWeights[i] > 1e-6) {
                    activeM++;
                }
                double biasTerm = 0.0;
                for (int j = 0; j < nb; j++) {
                    biasTerm += z[i][j] * best.b[j];
                }
                double invVx = 1.0 / Math.max(1e-18, varX[i]);
                double invVy = 1.0 / Math.max(1e-18, varY[i]);
                double thetaHat = (x[i] * invVx + aHat * (y[i] - biasTerm) * invVy)
                        / (invVx + aHat * aHat * invVy);

                double[] row = new double[p];
                row[0] = thetaHat;
                for (int j = 0; j < nb; j++) {
                    row[1 + j] = (includeEvenSpeed && j == 2) ? Math.abs(thetaHat) : z[i][j];
                }
                double w = best.weights[i];
                for (int r = 0; r < p; r++) {
                    for (int c = 0; c < p; c++) {
                        info[r][c] += w * row[r] * row[c];
                    }
                }
            }

            double[][] cov = invertSymmetricMatrix(info);
            double varACrlb = Math.max(1e-18, cov[0][0]);
            double oracleVarA = 1.0 / Math.max(1e-18, info[0][0]);
            double orthEff = Range.clip(oracleVarA / varACrlb, 0.0, 1.0);

            int df = Math.max(0, activeM - p);
            double reducedChi2 = df > 0 ? (best.objective / df) : 1.0;
            double scalar = 1.0 / aHat;
            double dSdA = scalar * scalar; // |d(1/a)/da| = 1/a^2 = s^2
            double crlbSeScalar = dSdA * Math.sqrt(varACrlb);
            double reportedSeScalar = crlbSeScalar * Math.sqrt(Math.max(1.0, reducedChi2));

            double[] bSe = new double[nb];
            for (int j = 0; j < nb; j++) {
                bSe[j] = Math.sqrt(Math.max(1e-18, cov[1 + j][1 + j]));
            }

            double[] stdRes = new double[m];
            for (int i = 0; i < m; i++) {
                stdRes[i] = best.residuals[i] / Math.sqrt(Math.max(1e-18, best.variances[i]));
            }

            return new EivFit(
                    aHat, best.b, bSe, scalar, crlbSeScalar, reportedSeScalar,
                    orthEff, reducedChi2, best.residuals, stdRes, best.weights, df
            );
        }

        private static double computeMadScale(double[] stdResiduals) {
            int n = stdResiduals.length;
            if (n == 0) {
                return 1.0;
            }
            double[] absVals = new double[n];
            for (int i = 0; i < n; i++) {
                absVals[i] = Math.abs(stdResiduals[i]);
            }
            Arrays.sort(absVals);
            double median = (n % 2 == 1)
                    ? absVals[n / 2]
                    : 0.5 * (absVals[n / 2 - 1] + absVals[n / 2]);
            return Math.max(1.0, 1.4826 * median);
        }

        private static boolean hasTwoDistinctSpeeds(double[] x, double[] dur) {
            double minW = Double.POSITIVE_INFINITY;
            double maxW = Double.NEGATIVE_INFINITY;
            for (int i = 0; i < x.length; i++) {
                double w = Math.abs(x[i]) / Math.max(1e-3, dur[i]);
                minW = Math.min(minW, w);
                maxW = Math.max(maxW, w);
            }
            return (maxW - minW) > 0.35;
        }

        private static double[] computeLeaveOneOutZScores(
                double[] x, double[] y, double[] dur, double[] tCentered,
                double[] varX, double[] varY, int biasOrder, boolean includeEvenSpeed) {
            int m = x.length;
            double[] looZ = new double[m];
            double[] mask = new double[m];
            for (int drop = 0; drop < m; drop++) {
                Arrays.fill(mask, 1.0);
                mask[drop] = 0.0;
                EivFit sub = fitProfileEivMle(
                        x, y, dur, tCentered, varX, varY, mask, biasOrder, includeEvenSpeed);
                looZ[drop] = sub.stdResiduals[drop];
            }
            return looZ;
        }

        private static double computeBestLeaveOneOutReducedChi2(
                double[] x, double[] y, double[] dur, double[] tCentered,
                double[] varX, double[] varY, int biasOrder, boolean includeEvenSpeed) {
            int m = x.length;
            double best = Double.POSITIVE_INFINITY;
            double[] mask = new double[m];
            for (int drop = 0; drop < m; drop++) {
                Arrays.fill(mask, 1.0);
                mask[drop] = 0.0;
                EivFit sub = fitProfileEivMle(
                        x, y, dur, tCentered, varX, varY, mask, biasOrder, includeEvenSpeed);
                if (sub.degreesOfFreedom > 0 && sub.reducedChiSquared < best) {
                    best = sub.reducedChiSquared;
                }
            }
            return best;
        }

        private static double[][] buildBiasBasis(
                double[] x, double[] dur, double[] tCentered, int biasOrder, boolean includeEvenSpeed) {
            int m = dur.length;
            // Column layout:
            //   col 0: T_i              (constant in-motion bias b0)
            //   col 1: t_tilde_i * T_i  (linear thermal bias drift b1)     [if biasOrder >= 2]
            //   col 2: |x_i|            (CW/CCW asym + centripetal b_even) [if includeEvenSpeed]
            //   last : t_tilde_i^2 * T_i (quadratic thermal drift b2)      [if biasOrder >= 3]
            int nb = biasOrder + (includeEvenSpeed ? 1 : 0);
            double[][] z = new double[m][nb];
            for (int i = 0; i < m; i++) {
                int col = 0;
                if (biasOrder >= 1) {
                    z[i][col++] = dur[i];
                }
                if (biasOrder >= 2) {
                    z[i][col++] = tCentered[i] * dur[i];
                }
                if (includeEvenSpeed) {
                    z[i][col++] = Math.abs(x[i]);
                }
                if (biasOrder >= 3) {
                    z[i][col] = tCentered[i] * tCentered[i] * dur[i];
                }
            }
            return z;
        }

        private static ProfileEval evaluateProfile(
                double a, double[] x, double[] y, double[][] z,
                double[] varX, double[] varY, double[] robWeights) {
            int m = x.length;
            int nb = z[0].length;
            double[] variances = new double[m];
            double[] weights = new double[m];
            for (int i = 0; i < m; i++) {
                variances[i] = Math.max(1e-18, varY[i] + a * a * varX[i]);
                weights[i] = robWeights[i] / variances[i];
            }

            // Solve exact weighted normal equations M * b = g for fixed a
            double[][] mat = new double[nb][nb];
            double[] rhs = new double[nb];
            for (int i = 0; i < m; i++) {
                double diff = y[i] - a * x[i];
                double w = weights[i];
                for (int r = 0; r < nb; r++) {
                    rhs[r] += w * z[i][r] * diff;
                    for (int c = 0; c < nb; c++) {
                        mat[r][c] += w * z[i][r] * z[i][c];
                    }
                }
            }
            double[] b = solveLinearSystem(mat, rhs);

            // Evaluate J(a) and exact envelope derivative dJ/da
            double obj = 0.0;
            double deriv = 0.0;
            double[] res = new double[m];
            for (int i = 0; i < m; i++) {
                double bz = 0.0;
                for (int j = 0; j < nb; j++) {
                    bz += z[i][j] * b[j];
                }
                double r = y[i] - a * x[i] - bz;
                res[i] = r;
                double w = weights[i];
                obj += w * r * r;
                // d/da [robW * r^2 / v] = robW * (-2*r*x / v - 2*a*varX*r^2 / v^2)
                deriv += -2.0 * w * r * x[i] - 2.0 * a * varX[i] * w * (r * r) / variances[i];
            }
            return new ProfileEval(obj, deriv, b, res, variances, weights);
        }

        /**
         * Evaluates Stage 3 bidirectional CCW+CW closed-loop verification after applying
         * {@code appliedScalar} to OctoQuad RAM.
         */
        static VerificationResult evaluateVerification(
                float appliedScalar, double calibratedScalar,
                List<SpinSegmentData> verifySegments, CalibrationConfig cfg) {
            if (verifySegments == null || verifySegments.size() < 2) {
                throw new IllegalArgumentException("Verification requires at least 2 segments (CCW + CW).");
            }
            int m = verifySegments.size();
            double[] x = new double[m];
            double[] y = new double[m];
            double[] dur = new double[m];
            double[] tc = new double[m];
            double[] varX = new double[m];
            double[] varY = new double[m];
            double[] ones = new double[m];

            double ccwRatio = Double.NaN;
            double cwRatio = Double.NaN;

            for (int i = 0; i < m; i++) {
                SpinSegmentData s = verifySegments.get(i);
                x[i] = s.dThetaPpRad;
                y[i] = s.dThetaOqRad;
                dur[i] = Math.max(1e-3, s.durationSec);
                tc[i] = 0.0;
                varX[i] = (cfg.ppQuantStepRad * cfg.ppQuantStepRad) / 6.0
                        + cfg.ppArwRadPerSqrtSec * cfg.ppArwRadPerSqrtSec * dur[i]
                        + (1.0 / 3.0) * cfg.ppRrwRadPerSec32 * cfg.ppRrwRadPerSec32 * dur[i] * dur[i] * dur[i];
                varY[i] = (cfg.oqQuantStepRad * cfg.oqQuantStepRad) / 6.0
                        + cfg.oqArwRadPerSqrtSec * cfg.oqArwRadPerSqrtSec * dur[i]
                        + (1.0 / 3.0) * cfg.oqRrwRadPerSec32 * cfg.oqRrwRadPerSec32 * dur[i] * dur[i] * dur[i];
                ones[i] = 1.0;

                double rawRatio = Math.abs(s.dThetaOqRad) > 1e-6 ? (s.dThetaPpRad / s.dThetaOqRad) : Double.NaN;
                if (s.dir > 0) ccwRatio = rawRatio;
                if (s.dir < 0) cwRatio = rawRatio;
            }

            // Fit 2-parameter (a, b0) over CCW + CW pair -> cancels constant bias exactly
            EivFit fit = fitProfileEivMle(x, y, dur, tc, varX, varY, ones, 1);
            double resScalar = fit.scalar;
            double resErrPpm = (resScalar - 1.0) * 1e6;
            double resDegPerTurn = (resScalar - 1.0) * 360.0;
            double sePpm = (fit.crlbSeScalar / resScalar) * 1e6;
            double tolPpm = Math.max(cfg.verifyPassAbsPpm, cfg.verifyPassSigmaMult * sePpm);

            // Detect formula inversion: if original error |s - 1| > 1000 ppm and residual ~= 2*(s - 1)
            double origErrPpm = (calibratedScalar - 1.0) * 1e6;
            boolean inversion = Math.abs(origErrPpm) > 1000.0
                    && Math.abs(resErrPpm) > 1.4 * Math.abs(origErrPpm)
                    && Math.signum(resErrPpm) == Math.signum(origErrPpm);

            boolean passed = !inversion && Math.abs(resErrPpm) <= tolPpm;
            return new VerificationResult(
                    appliedScalar, resScalar, resErrPpm, resDegPerTurn,
                    sePpm, ccwRatio, cwRatio, tolPpm, passed, inversion
            );
        }

        static String formatLogReport(
                CalibrationResult res, VerificationResult verify,
                OctoQuad.FirmwareVersion oqFw, OctoQuad.LocalizerYawAxis yawAxis, int imuDiag,
                int ppFw, float ppYawScalar, int oqCrcErrs, int ppCrcErrs) {
            StringBuilder sb = new StringBuilder();
            sb.append("=================================================================\n");
            sb.append(" CalibrateOctoQuadHeading — Metrology & Verification Report\n");
            sb.append("=================================================================\n");
            sb.append(String.format(Locale.US,
                    "OctoQuad FW v%s | YawAxis=%s | IMUDiag=%d | CRC_Err=%d | FLASH_WRITTEN=FALSE\n",
                    oqFw != null ? oqFw.toString() : "unknown", yawAxis, imuDiag, oqCrcErrs));
            sb.append(String.format(Locale.US,
                    "Pinpoint FW v%d | FactoryYawScalar=%.7f | CRC_Err=%d\n",
                    ppFw, ppYawScalar, ppCrcErrs));
            sb.append("-----------------------------------------------------------------\n");
            sb.append(String.format(Locale.US, "RECOMMENDED HEADING SCALAR (float):  %.7ff\n", res.recommendedScalarFloat));
            sb.append(String.format(Locale.US, "RECOMMENDED HEADING SCALAR (double): %.8f\n", res.recommendedScalar));
            sb.append(String.format(Locale.US, "Stochastic SE (1-sigma):             +/- %.2f ppm (CRLB=%.2f ppm, chi2_nu=%.3f, orthEff=%.3f%%)\n",
                    res.stochasticReportedPpm, res.stochasticCrlbPpm, res.reducedChiSquared, res.orthogonalityEfficiency * 100.0));
            sb.append(String.format(Locale.US, "Error Budget (ppm):                  PP_factory=%.1f | PP_tilt=%.1f | dynWobble=%.1f | float32=%.2f\n",
                    res.pinpointFactoryPpm, res.pinpointStaticTiltPpm, res.dynamicWobblePpm, res.float32QuantPpm));
            sb.append(String.format(Locale.US, "Total Bound:                         RSS_1sig=%.1f ppm | WorstCase_Sys=%.1f ppm (%.5f deg/turn)\n",
                    res.totalRss1SigmaPpm, res.totalSystematicBoundPpm, res.totalSystematicBoundPpm * 1e-6 * 360.0));
            if (res.staticTilt.hasSamples()) {
                sb.append(String.format(Locale.US, "Pinpoint Static Tilt:                %.3f deg (pitch=%.3f, roll=%.3f) | tilt-comp diag=%.7f\n",
                        Math.toDegrees(res.staticTilt.tiltRad), Math.toDegrees(res.staticTilt.meanPitchRad),
                        Math.toDegrees(res.staticTilt.meanRollRad), res.tiltCompensatedScalar));
            }
            sb.append(String.format(Locale.US, "Diagnostics:                         2-Speed d=%+.1f ppm (z=%.2f, warn=%s) | QuadShift=%+.2f ppm | CCW-CW=%+.1f ppm\n",
                    res.speedDiffPpm, res.speedZScore, res.speedNonlinearityWarning, res.quadraticDriftShiftPpm, res.ccwCwAsymPpm));
            sb.append(String.format(Locale.US, "Bias:                                inMotion b0=%+.5f deg/s, b1=%+.6f deg/s^2 | stat=%+.5f deg/s\n",
                    Math.toDegrees(res.inMotionBiasRadS), Math.toDegrees(res.inMotionBiasDriftRadS2),
                    Math.toDegrees(res.meanStationaryDiffBiasRadS)));
            if (verify != null) {
                sb.append(String.format(Locale.US, "Stage 3 Live Verification:           %s | residual=%+.2f ppm (%+.5f deg/turn) | tol=+/-%.1f ppm\n",
                        verify.verdictLabel(), verify.residualScaleErrorPpm, verify.residualDegPerTurn, verify.passTolerancePpm));
            }
            sb.append("-----------------------------------------------------------------\n");
            sb.append("Copy-Paste Snippets:\n");
            sb.append(String.format(Locale.US, "  // Direct OctoQuad API:\n  octoquad.setLocalizerImuHeadingScalar(%.7ff);\n",
                    res.recommendedScalarFloat));
            sb.append(String.format(Locale.US, "  // Pedro Pathing OctoQuadConfig:\n  c.headingScalar.set(%.8f);\n",
                    res.recommendedScalar));
            sb.append("-----------------------------------------------------------------\n");
            sb.append("Per-Segment Diagnostics:\n");
            for (SegmentDiagnostic d : res.segmentDiagnostics) {
                sb.append(String.format(Locale.US,
                        "  Seg %d (%s %s): PP=%+8.2f deg | OQ=%+8.2f deg | ratio=%.7f | z=%+5.2f | w=%.2f | wob=%.3f deg | %s\n",
                        d.index + 1, d.dir > 0 ? "CCW" : " CW", d.speedBucket == 0 ? "LOW " : "HIGH",
                        Math.toDegrees(d.dThetaPpRad), Math.toDegrees(d.dThetaOqRad),
                        d.rawRatio, d.standardizedResidual, d.robustWeight,
                        Math.toDegrees(d.dynamicTiltRmsRad), d.status));
            }
            sb.append("=================================================================\n");
            return sb.toString();
        }

        // Small dense linear algebra (n <= 4) with partial pivoting
        static double[] solveLinearSystem(double[][] aIn, double[] bIn) {
            int n = bIn.length;
            double[][] a = new double[n][n];
            double[] b = new double[n];
            for (int i = 0; i < n; i++) {
                System.arraycopy(aIn[i], 0, a[i], 0, n);
                b[i] = bIn[i];
            }
            for (int k = 0; k < n; k++) {
                int piv = k;
                double maxAbs = Math.abs(a[k][k]);
                for (int i = k + 1; i < n; i++) {
                    if (Math.abs(a[i][k]) > maxAbs) {
                        maxAbs = Math.abs(a[i][k]);
                        piv = i;
                    }
                }
                if (maxAbs < 1e-18) {
                    a[k][k] = 1e-18;
                    continue;
                }
                if (piv != k) {
                    double[] tmpRow = a[k];
                    a[k] = a[piv];
                    a[piv] = tmpRow;
                    double tmpB = b[k];
                    b[k] = b[piv];
                    b[piv] = tmpB;
                }
                double diag = a[k][k];
                for (int i = k + 1; i < n; i++) {
                    double f = a[i][k] / diag;
                    b[i] -= f * b[k];
                    for (int j = k; j < n; j++) {
                        a[i][j] -= f * a[k][j];
                    }
                }
            }
            double[] sol = new double[n];
            for (int i = n - 1; i >= 0; i--) {
                double sum = b[i];
                for (int j = i + 1; j < n; j++) {
                    sum -= a[i][j] * sol[j];
                }
                sol[i] = Math.abs(a[i][i]) > 1e-18 ? (sum / a[i][i]) : 0.0;
            }
            return sol;
        }

        static double[][] invertSymmetricMatrix(double[][] mat) {
            int n = mat.length;
            double[][] inv = new double[n][n];
            for (int col = 0; col < n; col++) {
                double[] e = new double[n];
                e[col] = 1.0;
                double[] sol = solveLinearSystem(mat, e);
                for (int row = 0; row < n; row++) {
                    inv[row][col] = sol[row];
                }
            }
            return inv;
        }
    }
}
