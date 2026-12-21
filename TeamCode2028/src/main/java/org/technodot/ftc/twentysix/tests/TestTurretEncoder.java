package org.technodot.ftc.twentysix.tests;

import com.qualcomm.hardware.digitalchickenlabs.OctoQuad;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@TeleOp(name = "TestTurretEncoder", group = "TechnoCode")
public class TestTurretEncoder extends OpMode {

    // OctoQuad port assignments (Bank 1: 0-3 Quadrature, Bank 2: 4-7 Pulse Width)
    private static final int QUAD_PORT = 0;
    private static final int ABS_PORT = 4;

    // REV Through Bore Encoder V2 (REV-11-3174) specifications
    // Quadrature: 2048 cycles/rev = 8192 counts/rev
    private static final double QUAD_TICKS_PER_REV = 8192.0;
    private static final double DEGREES_PER_TICK = 360.0 / QUAD_TICKS_PER_REV;

    // Absolute PWM: 1000 us period (1 kHz), 3.884 us (0 deg) to 998.06 us (360 deg)
    private static final double MIN_PULSE_US = 3.884;
    private static final double MAX_PULSE_US = 998.06;
    private static final int MIN_VALID_PULSE_US = 2;
    private static final int MAX_VALID_PULSE_US = 1000;

    // Hardware velocity sampling window (20 ms = 50 updates/sec; range 1-255 ms)
    private static final int VELOCITY_SAMPLE_INTERVAL_MS = 20;
    private static final double VELOCITY_SAMPLES_PER_SEC = 1000.0 / VELOCITY_SAMPLE_INTERVAL_MS;

    // Direction & zero calibration
    // Note: OctoQuad's setSingleEncoderDirection only affects quadrature channels,
    // so ABS inversion is handled cleanly in software below.
    private static final OctoQuad.EncoderDirection QUAD_DIRECTION = OctoQuad.EncoderDirection.REVERSE;
    private static final boolean INVERT_ABS_ANGLE = false;


    // Point turret to physical 0 deg, read "ABS Raw [0, 360)" in telemetry, and enter it here
    private static final double ZERO_OFFSET_DEG = 0.0;

    private OctoQuad octoquad;
    private final OctoQuad.EncoderDataBlock encoderDataBlock = new OctoQuad.EncoderDataBlock();

    private boolean octoquadOk = false;
    private boolean seeded = false;
    private int seedQuadTicks = 0;
    private double seedAbsDeg = 0.0;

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

        // Configure Port 0 (Quadrature A & B)
        octoquad.setSingleEncoderDirection(QUAD_PORT, QUAD_DIRECTION);
        octoquad.setSingleVelocitySampleInterval(QUAD_PORT, VELOCITY_SAMPLE_INTERVAL_MS);

        // Configure Port 4 (Absolute PWM)
        octoquad.setSingleChannelPulseWidthParams(ABS_PORT, new OctoQuad.ChannelPulseWidthParams(4, 998));
        octoquad.setSingleChannelPulseWidthTracksWrap(ABS_PORT, false);
        octoquad.setSingleVelocitySampleInterval(ABS_PORT, VELOCITY_SAMPLE_INTERVAL_MS);

        // Persist configuration to flash so settings survive brief power glitches
        octoquad.saveParametersToFlash();

        telemetry.addData("OctoQuad Status", "OK (FW v%s) - Waiting for ABS seed...",
            octoquad.getFirmwareVersion());
    }

    @Override
    public void init_loop() {
        // Seed on the first valid ABS pulse and preview live readings before pressing START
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

        // Single bulk I2C read captures both Port 0 and Port 4 positions & velocities atomically
        octoquad.readAllEncoderData(encoderDataBlock);

        int quadTicks = encoderDataBlock.positions[QUAD_PORT];
        int quadVelTicksPerInterval = encoderDataBlock.velocities[QUAD_PORT];

        int absPulseUs = encoderDataBlock.positions[ABS_PORT];
        int absVelUsPerInterval = encoderDataBlock.velocities[ABS_PORT];
        boolean absValid = (absPulseUs >= MIN_VALID_PULSE_US && absPulseUs <= MAX_VALID_PULSE_US);

        // Seed initial turret angle once from Port 4 (handles settling delay after bank switch)
        if (!seeded) {
            if (!absValid) {
                telemetry.addData("Status", "Waiting for valid ABS signal on Port %d (raw=%d us)...",
                    ABS_PORT, absPulseUs);
                return;
            }
            seedQuadTicks = quadTicks;
            // Boot angle seeded into [-180, +180) so slight left/right of 0 deg doesn't jump to ~350 deg.
            // (If your turret's physical range is 0 to 360 instead of centered around 0, use [0, 360) here.)
            seedAbsDeg = pulseUsToCalibratedDeg(absPulseUs);
            seeded = true;
        }

        // Total continuous turret rotation (tracks multiple revolutions beyond +/-360 deg)
        double deltaQuadDeg = (quadTicks - seedQuadTicks) * DEGREES_PER_TICK;
        double totalTurretDeg = seedAbsDeg + deltaQuadDeg;
        double totalTurretRevs = totalTurretDeg / 360.0;

        // Wrapped headings
        double headingNeg180To180 = AngleUnit.normalizeDegrees(totalTurretDeg);
        double heading0To360 = ((totalTurretDeg % 360.0) + 360.0) % 360.0;

        // High-precision angular velocity from Quadrature Port 0
        double quadTicksPerSec = quadVelTicksPerInterval * VELOCITY_SAMPLES_PER_SEC;
        double turretDegPerSec = quadTicksPerSec * DEGREES_PER_TICK;
        double turretRpm = (quadTicksPerSec / QUAD_TICKS_PER_REV) * 60.0;

        telemetry.addData("Total Rotation", "%.2f deg (%.3f rev)", totalTurretDeg, totalTurretRevs);
        telemetry.addData("Heading [-180, 180)", "%.2f deg", headingNeg180To180);
        telemetry.addData("Heading [0, 360)", "%.2f deg", heading0To360);
        telemetry.addData("Velocity (Quad)", "%.2f deg/s (%.2f RPM)", turretDegPerSec, turretRpm);

        // Live Port 4 ABS diagnostics & Quad-vs-ABS cross-check
        if (absValid) {
            double absRawDeg = pulseUsToRawDeg(absPulseUs);
            double absCalibratedDeg = pulseUsToCalibratedDeg(absPulseUs);
            double syncErrorDeg = AngleUnit.normalizeDegrees(headingNeg180To180 - absCalibratedDeg);

            double absDegPerSec = ((absVelUsPerInterval * VELOCITY_SAMPLES_PER_SEC)
                / (MAX_PULSE_US - MIN_PULSE_US)) * 360.0;
            if (INVERT_ABS_ANGLE) {
                absDegPerSec = -absDegPerSec;
            }

            telemetry.addLine("--- Diagnostics ---");
            telemetry.addData("Quad/ABS Sync Err", "%.2f deg (should stay within ~1 deg)", syncErrorDeg);
            telemetry.addData("Velocity (ABS)", "%.2f deg/s", absDegPerSec);
            telemetry.addData("ABS Raw [0, 360)", "%.2f deg (%d us)", absRawDeg, absPulseUs);
            telemetry.addData("Quad Raw Ticks", quadTicks);
        } else {
            telemetry.addLine("--- Diagnostics ---");
            telemetry.addData("ABS Port Warning", "INVALID SIGNAL (%d us) - Running on Quad only", absPulseUs);
            telemetry.addData("Quad Raw Ticks", quadTicks);
        }
    }

    private double pulseUsToRawDeg(int pulseUs) {
        double rawDeg = ((pulseUs - MIN_PULSE_US) / (MAX_PULSE_US - MIN_PULSE_US)) * 360.0;
        if (INVERT_ABS_ANGLE) {
            rawDeg = 360.0 - rawDeg;
        }
        return ((rawDeg % 360.0) + 360.0) % 360.0;
    }

    private double pulseUsToCalibratedDeg(int pulseUs) {
        return AngleUnit.normalizeDegrees(pulseUsToRawDeg(pulseUs) - ZERO_OFFSET_DEG);
    }
}