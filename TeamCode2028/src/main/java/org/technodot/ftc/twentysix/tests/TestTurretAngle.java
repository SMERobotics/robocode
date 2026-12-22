package org.technodot.ftc.twentysix.tests;

import com.qualcomm.hardware.digitalchickenlabs.OctoQuad;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import java.util.Locale;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@TeleOp(name = "TestTurretAngle", group = "TechnoCode")
public class TestTurretAngle extends OpMode {

    // OctoQuad port assignments (Bank 1: 0-3 Quadrature, Bank 2: 4-7 Pulse Width)
    private static final int QUAD_PORT = 0;
    private static final int ABS_PORT = 4;

    // Mechanical gear ratio: 1 turret rotation = 2 encoder rotations
    private static final double ENCODER_REVS_PER_TURRET_REV = 2.0;

    // REV Through Bore Encoder V2 (REV-11-3174) specifications
    // Quadrature: 2048 cycles/rev = 8192 counts/rev (16,384 counts per turret rev)
    private static final double QUAD_TICKS_PER_ENCODER_REV = 8192.0;
    private static final double ENCODER_DEGREES_PER_TICK = 360.0 / QUAD_TICKS_PER_ENCODER_REV;

    // Absolute PWM: 1000 us period (1 kHz), 3.884 us (0 deg) to 998.06 us (360 deg)
    private static final double MIN_PULSE_US = 3.884;
    private static final double MAX_PULSE_US = 998.06;
    private static final int MIN_VALID_PULSE_US = 2;
    private static final int MAX_VALID_PULSE_US = 1000;

    // Hardware velocity sampling windows (1-255 ms)
    // Quad at 20 ms (50 Hz) for snappy turret velocity (~1.10 deg/s turret resolution per tick)
    // ABS at 100 ms (10 Hz) to smooth 1 us quantization jitter in diagnostics (~3.62 deg/s enc per us)
    private static final int QUAD_VEL_INTERVAL_MS = 20;
    private static final double QUAD_VEL_SAMPLES_PER_SEC = 1000.0 / QUAD_VEL_INTERVAL_MS;
    private static final int ABS_VEL_INTERVAL_MS = 100;
    private static final double ABS_VEL_SAMPLES_PER_SEC = 1000.0 / ABS_VEL_INTERVAL_MS;

    // Direction calibration:
    // Port 0 (Quad) and Port 4 (ABS) are paired opposite to keep them locked in sync.
    // Convention: rotating turret CLOCKWISE must produce POSITIVE degrees.
    // If rotating the turret CW makes degrees go NEGATIVE, flip this single boolean to true.
    private static final boolean INVERT_TURRET_DIRECTION = false;

    // Zero calibration:
    // Straight-forward turret (0 deg) corresponds to 180.0 deg on the calibrated encoder,
    // so turret [-90, +90) deg maps unambiguously to encoder [0, 360) deg on init.
    private static final double ENCODER_FORWARD_CAL_DEG = 180.0;
    // Leave at 180.0 if the encoder is physically aligned to 180 deg at straight forward;
    // otherwise enter the measured "ABS Raw" angle at straight forward to trim any small offset.
    private static final double ENCODER_FORWARD_RAW_DEG = 180.0;
    private static final double ENCODER_RAW_OFFSET_DEG = ENCODER_FORWARD_RAW_DEG - ENCODER_FORWARD_CAL_DEG;

    // Turret safe rotation limits from zero heading (CW = +, CCW = -)
    private static final double MIN_SAFE_TURRET_REV = -0.75; // -270.0 deg (CCW limit)
    private static final double MAX_SAFE_TURRET_REV = 0.75;  // +270.0 deg (CW limit)
    private static final double MIN_SAFE_TURRET_DEG = MIN_SAFE_TURRET_REV * 360.0;
    private static final double MAX_SAFE_TURRET_DEG = MAX_SAFE_TURRET_REV * 360.0;
    private static final double LIMIT_WARNING_MARGIN_DEG = 30.0;

    private OctoQuad octoquad;
    private final OctoQuad.EncoderDataBlock encoderDataBlock = new OctoQuad.EncoderDataBlock();

    private boolean octoquadOk = false;
    private boolean seeded = false;
    private int seedQuadTicks = 0;
    private double seedEncoderDeg = ENCODER_FORWARD_CAL_DEG;

    @Override
    public void init() {
        octoquad = hardwareMap.get(OctoQuad.class, "octoquad");

        if (octoquad.getChipId() != OctoQuad.OCTOQUAD_CHIP_ID) {
            octoquadOk = false;
            telemetry.addLine("ERROR: Cannot communicate with OctoQuad! Check I2C wiring & config.");
            return;
        }

        octoquadOk = true;
        seeded = false;

        // Bank 1 (ports 0-3) = Quadrature, Bank 2 (ports 4-7) = Pulse Width
        octoquad.setChannelBankConfig(OctoQuad.ChannelBankConfig.BANK1_QUADRATURE_BANK2_PULSE_WIDTH);

        // Configure Port 0 (Quadrature A & B) — paired with INVERT_TURRET_DIRECTION to match Port 4 ABS
        OctoQuad.EncoderDirection quadDirection = INVERT_TURRET_DIRECTION
            ? OctoQuad.EncoderDirection.FORWARD
            : OctoQuad.EncoderDirection.REVERSE;
        octoquad.setSingleEncoderDirection(QUAD_PORT, quadDirection);
        octoquad.setSingleVelocitySampleInterval(QUAD_PORT, QUAD_VEL_INTERVAL_MS);

        // Configure Port 4 (Absolute PWM)
        octoquad.setSingleChannelPulseWidthParams(ABS_PORT, new OctoQuad.ChannelPulseWidthParams(4, 998));
        octoquad.setSingleChannelPulseWidthTracksWrap(ABS_PORT, false);
        octoquad.setSingleVelocitySampleInterval(ABS_PORT, ABS_VEL_INTERVAL_MS);

        octoquad.saveParametersToFlash();

        telemetry.addData("OctoQuad Status", "OK (FW v%s) - Waiting for ABS seed...",
            octoquad.getFirmwareVersion());
    }

    @Override
    public void init_loop() {
        updateAndReport();
    }

    @Override
    public void start() {
    }

    @Override
    public void loop() {
        updateAndReport();
    }

    @Override
    public void stop() {
    }

    private void updateAndReport() {
        if (!octoquadOk) {
            telemetry.addLine("ERROR: OctoQuad not detected during init.");
            return;
        }

        // Atomic bulk read of both ports' positions & velocities
        octoquad.readAllEncoderData(encoderDataBlock);

        int quadTicks = encoderDataBlock.positions[QUAD_PORT];
        int quadVelTicks = encoderDataBlock.velocities[QUAD_PORT];

        int absPulseUs = encoderDataBlock.positions[ABS_PORT];
        int absVelUs = encoderDataBlock.velocities[ABS_PORT];
        boolean absValid = (absPulseUs >= MIN_VALID_PULSE_US && absPulseUs <= MAX_VALID_PULSE_US);

        // Seed once from Port 4 ABS.
        // Because turret starts inside (-90, +90) deg and straight forward = 180 deg encoder,
        // absCalDeg0To360 in [0, 360) maps directly to turret [-90, +90) with zero ambiguity.
        if (!seeded) {
            if (!absValid) {
                telemetry.addData("Status", "Waiting for valid ABS signal on Port %d (raw=%d us)...",
                    ABS_PORT, absPulseUs);
                return;
            }
            seedQuadTicks = quadTicks;
            seedEncoderDeg = pulseUsToCalibratedDeg0To360(absPulseUs);
            seeded = true;
        }

        // --- ENCODER CALCULATIONS ---
        double deltaEncoderDeg = (quadTicks - seedQuadTicks) * ENCODER_DEGREES_PER_TICK;
        double totalEncoderDeg = seedEncoderDeg + deltaEncoderDeg; // 180.0 deg = turret straight forward
        double totalEncoderRevs = totalEncoderDeg / 360.0;
        double encoderWrapped0To360 = wrap0To360(totalEncoderDeg);

        double encoderTicksPerSec = quadVelTicks * QUAD_VEL_SAMPLES_PER_SEC;
        double encoderDegPerSec = encoderTicksPerSec * ENCODER_DEGREES_PER_TICK;
        double encoderRpm = (encoderTicksPerSec / QUAD_TICKS_PER_ENCODER_REV) * 60.0;

        // --- TURRET CALCULATIONS (2:1 overdrive, CW = +) ---
        double totalTurretDeg = (totalEncoderDeg - ENCODER_FORWARD_CAL_DEG) / ENCODER_REVS_PER_TURRET_REV;
        double totalTurretRevs = totalTurretDeg / 360.0;
        double turretHeadingNeg180To180 = AngleUnit.normalizeDegrees(totalTurretDeg);
        double turretHeading0To360 = wrap0To360(totalTurretDeg);

        double turretDegPerSec = encoderDegPerSec / ENCODER_REVS_PER_TURRET_REV;
        double turretRpm = encoderRpm / ENCODER_REVS_PER_TURRET_REV;

        // Safe rotation limit checks
        double roomToCwLimitDeg = MAX_SAFE_TURRET_DEG - totalTurretDeg;
        double roomToCcwLimitDeg = totalTurretDeg - MIN_SAFE_TURRET_DEG;
        String limitStatus;
        if (totalTurretDeg > MAX_SAFE_TURRET_DEG) {
            limitStatus = String.format(Locale.US, "EXCEEDED CW! Wrap CCW -> %.1f deg",
                totalTurretDeg - 360.0);
        } else if (totalTurretDeg < MIN_SAFE_TURRET_DEG) {
            limitStatus = String.format(Locale.US, "EXCEEDED CCW! Wrap CW -> %.1f deg",
                totalTurretDeg + 360.0);
        } else if (roomToCwLimitDeg <= LIMIT_WARNING_MARGIN_DEG) {
            limitStatus = "NEAR CW LIMIT";
        } else if (roomToCcwLimitDeg <= LIMIT_WARNING_MARGIN_DEG) {
            limitStatus = "NEAR CCW LIMIT";
        } else {
            limitStatus = "OK";
        }

        // --- TELEMETRY: TURRET ---
        telemetry.addLine("=== TURRET (2:1, CW = +) ===");
        telemetry.addData("Total Rotation", "%.2f deg (%.3f rev)", totalTurretDeg, totalTurretRevs);
        telemetry.addData("Heading [-180, 180)", "%.2f deg", turretHeadingNeg180To180);
        telemetry.addData("Heading [0, 360)", "%.2f deg", turretHeading0To360);
        telemetry.addData("Velocity", "%.2f deg/s (%.2f RPM)", turretDegPerSec, turretRpm);
        telemetry.addData("Limit Status", "%s", limitStatus);
        telemetry.addData("Margin CW / CCW", "%.1f deg (%.2f rev) / %.1f deg (%.2f rev)",
            roomToCwLimitDeg, roomToCwLimitDeg / 360.0,
            roomToCcwLimitDeg, roomToCcwLimitDeg / 360.0);

        // --- TELEMETRY: ENCODER ---
        telemetry.addLine("=== ENCODER (P0 Quad / P4 ABS) ===");
        telemetry.addData("Enc Total (Fwd=180)", "%.2f deg (%.3f rev)", totalEncoderDeg, totalEncoderRevs);
        telemetry.addData("Enc Cal [0, 360)", "%.2f deg", encoderWrapped0To360);
        telemetry.addData("Enc Velocity (Quad)", "%.2f deg/s (%.2f RPM)", encoderDegPerSec, encoderRpm);
        telemetry.addData("Quad Raw Ticks", quadTicks);

        if (absValid) {
            double absRawDeg = pulseUsToRawDeg0To360(absPulseUs);
            double absCalDeg = pulseUsToCalibratedDeg0To360(absPulseUs);
            double syncErrorDeg = AngleUnit.normalizeDegrees(encoderWrapped0To360 - absCalDeg);

            double absDegPerSec = ((absVelUs * ABS_VEL_SAMPLES_PER_SEC)
                / (MAX_PULSE_US - MIN_PULSE_US)) * 360.0;
            if (INVERT_TURRET_DIRECTION) {
                absDegPerSec = -absDegPerSec;
            }

            telemetry.addData("Quad/ABS Sync Err", "%.2f deg", syncErrorDeg);
            telemetry.addData("ABS Cal / Raw", "%.2f / %.2f deg (%d us)", absCalDeg, absRawDeg, absPulseUs);
            telemetry.addData("Enc Velocity (ABS)", "%.2f deg/s", absDegPerSec);
        } else {
            telemetry.addData("ABS Warning", "INVALID SIGNAL (%d us) - Running on Quad only", absPulseUs);
        }
    }

    /**
     * Ready-to-use helper for your turret controller:
     * Given the current continuous turret angle and any desired heading, returns the closest
     * coterminal turret target angle inside [MIN_SAFE_TURRET_DEG, MAX_SAFE_TURRET_DEG],
     * automatically wrapping by +/-360 deg whenever continuing further would exceed a limit.
     */
    public static double resolveSafeTurretTargetDeg(double currentTotalTurretDeg, double desiredHeadingDeg) {
        double baseHeading = AngleUnit.normalizeDegrees(desiredHeadingDeg);
        double bestTarget = baseHeading;
        double bestDistance = Double.POSITIVE_INFINITY;

        for (int k = -2; k <= 2; k++) {
            double candidate = baseHeading + 360.0 * k;
            if (candidate >= MIN_SAFE_TURRET_DEG && candidate <= MAX_SAFE_TURRET_DEG) {
                double distance = Math.abs(candidate - currentTotalTurretDeg);
                if (distance < bestDistance) {
                    bestDistance = distance;
                    bestTarget = candidate;
                }
            }
        }
        return bestTarget;
    }

    private double pulseUsToRawDeg0To360(int pulseUs) {
        double rawDeg = ((pulseUs - MIN_PULSE_US) / (MAX_PULSE_US - MIN_PULSE_US)) * 360.0;
        if (INVERT_TURRET_DIRECTION) {
            rawDeg = 360.0 - rawDeg;
        }
        return wrap0To360(rawDeg);
    }

    private double pulseUsToCalibratedDeg0To360(int pulseUs) {
        return wrap0To360(pulseUsToRawDeg0To360(pulseUs) - ENCODER_RAW_OFFSET_DEG);
    }

    private static double wrap0To360(double degrees) {
        return ((degrees % 360.0) + 360.0) % 360.0;
    }
}