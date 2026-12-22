package org.technodot.ftc.twentysix.robocore;

import com.qualcomm.hardware.digitalchickenlabs.OctoQuad;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

public class DeviceEncoder extends Device {

    private static final int Q = 0;
    private static final int A = 4;

    private static final int Q_VEL_MS = 10;
    private static final int A_VEL_MS = 100;

    // Turret 0 deg (straight forward) is physically aligned to 180 deg on the encoder (2:1 overdrive)
    private static final double ENCODER_FORWARD_DEG = 180.0;
    private static final double TURRET_DEG_PER_TICK = 360.0 / (8192.0 * 2.0);
    private static final double TURRET_VEL_SCALE = TURRET_DEG_PER_TICK * (1000.0 / Q_VEL_MS);
    private static final double MAX_SYNC_ERR_DEG = 5.0; // turret deg; allows ~1-2 ms PWM lag at high slew rates

    private static OctoQuad octoquad;
    private static final OctoQuad.EncoderDataBlock data = new OctoQuad.EncoderDataBlock();

    private static boolean connected = false;
    private static boolean seeded = false;
    private static int seedQuadTicks = 0;
    private static double seedTurretDeg = 0.0;

    private static double positionDeg = 0.0;
    private static double velocityDegPerSec = 0.0;
    private static double syncErrorDeg = Double.NaN;
    private static boolean absValid = false;

    private static long lastReadNs = 0L;
    private static double dt = 0.0;

    @Override
    public void init() {
        octoquad = h.get(OctoQuad.class, "octoquad");
        connected = (octoquad.getChipId() == OctoQuad.OCTOQUAD_CHIP_ID);
        lastReadNs = 0L;
        dt = 0.0;

        if (!connected) return;

        octoquad.setChannelBankConfig(OctoQuad.ChannelBankConfig.BANK1_QUADRATURE_BANK2_PULSE_WIDTH);
        octoquad.setSingleEncoderDirection(Q, OctoQuad.EncoderDirection.REVERSE);
        octoquad.setSingleVelocitySampleInterval(Q, Q_VEL_MS);

        octoquad.setSingleChannelPulseWidthParams(A, new OctoQuad.ChannelPulseWidthParams(4, 998));
        octoquad.setSingleChannelPulseWidthTracksWrap(A, false);
        octoquad.setSingleVelocitySampleInterval(A, A_VEL_MS);

        octoquad.saveParametersToFlash();

        if (!seeded) seedEncoder();
    }

    @Override
    public void init_loop() {
        // Retry seeding only until a valid ABS pulse latches (zero I2C traffic once seeded)
        if (connected && !seeded) seedEncoder();
    }

    @Override
    public void start() {
        // Prevent the first read() after START from seeing a huge dt from waiting in INIT
        lastReadNs = 0L;
        dt = 0.0;
    }

    @Override
    public void loop() {
        // Intentionally empty; caller invokes read() on demand
    }

    @Override
    public void stop() {
    }

    /** Performs a single bulk I2C read and updates all cached turret measurements and dt. */
    public static void read() {
        if (!connected) return;

        octoquad.readAllEncoderData(data);
        long nowNs = System.nanoTime();
        dt = (lastReadNs == 0L) ? 0.0 : (nowNs - lastReadNs) * 1e-9;
        lastReadNs = nowNs;

        if (!seeded) trySeedFromData();
        updateFromData();
    }

    /** Continuous unwrapped turret position in degrees (0 = forward, CW = +, ~0.022 deg resolution). */
    public static double getPosition() {
        return positionDeg;
    }

    /** Hardware-computed turret velocity in deg/s (~2.2 deg/s resolution, ~5 ms avg group delay). */
    public static double getVelocity() {
        return velocityDegPerSec;
    }

    /** Quad-vs-ABS disagreement in turret degrees (Double.NaN if ABS signal is invalid or unseeded). */
    public static double getSyncError() {
        return syncErrorDeg;
    }

    /** Exact seconds elapsed between the two most recent read() calls (0.0 on first read). */
    public static double getDt() {
        return dt;
    }

    /** System.nanoTime() captured immediately after the latest I2C read. */
    public static long getReadTimestampNs() {
        return lastReadNs;
    }

    /** True if the OctoQuad is connected, seeded, and Quad agrees with ABS (when ABS is valid). */
    public static boolean isHealthy() {
        return connected && seeded && (!absValid || Math.abs(syncErrorDeg) < MAX_SYNC_ERR_DEG);
    }

    public static boolean isSeeded() {
        return seeded;
    }

    public static boolean isAbsValid() {
        return absValid;
    }

    /** Forces a fresh ABS seed (only call when turret is inside (-90, +90) deg). */
    public static void reseed() {
        seeded = false;
        seedEncoder();
    }

    private static void seedEncoder() {
        if (!connected) return;
        octoquad.readAllEncoderData(data);
        trySeedFromData();
        updateFromData();
    }

    private static void trySeedFromData() {
        int pulseUs = data.positions[A];
        if (pulseUs < 2 || pulseUs > 1000) return;

        seedQuadTicks = data.positions[Q];
        seedTurretDeg = (absToEncDeg(pulseUs) - ENCODER_FORWARD_DEG) / 2.0;
        seeded = true;
    }

    private static void updateFromData() {
        velocityDegPerSec = data.velocities[Q] * TURRET_VEL_SCALE;

        int pulseUs = data.positions[A];
        absValid = (pulseUs >= 2 && pulseUs <= 1000);

        if (!seeded) {
            syncErrorDeg = Double.NaN;
            return;
        }

        positionDeg = seedTurretDeg + (data.positions[Q] - seedQuadTicks) * TURRET_DEG_PER_TICK;

        if (absValid) {
            double quadEncDeg = wrap360(positionDeg * 2.0 + ENCODER_FORWARD_DEG);
            syncErrorDeg = AngleUnit.normalizeDegrees(quadEncDeg - absToEncDeg(pulseUs)) / 2.0;
        } else {
            syncErrorDeg = Double.NaN;
        }
    }

    private static double absToEncDeg(int pulseUs) {
        return wrap360(((pulseUs - 3.884) / 994.176) * 360.0);
    }

    private static double wrap360(double deg) {
        return ((deg % 360.0) + 360.0) % 360.0;
    }
}