package org.technodot.ftc.twentysix.robocore;

import com.qualcomm.hardware.digitalchickenlabs.OctoQuad;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

public class DeviceEncoder extends Device {

    private static final int Q = 0;
    private static final int A = 4;

    private static final int Q_VEL_MS = 10;
    private static final int A_VEL_MS = 100;

    // REV Through Bore V2 absolute PWM pulse range (us) for [0, 360] deg on the encoder
    private static final double MIN_PULSE_US = 3.884;
    private static final double MAX_PULSE_US = 998.06;
    private static final double PULSE_SPAN_US = MAX_PULSE_US - MIN_PULSE_US;
    private static final int MIN_VALID_PULSE_US = 2;
    private static final int MAX_VALID_PULSE_US = 1000;

    // Multi-sample glitch-proof ABS seeding (turret must be stationary in (-90, +90) deg)
    private static final int SEED_SAMPLE_COUNT = 5;
    private static final int SEED_MAX_SPREAD_US = 3;
    private static final int SEED_MAX_QUAD_DRIFT_TICKS = 20; // ~0.44 turret deg

    // Turret 0 deg (straight forward) is physically aligned to 180 deg on the encoder (2:1 overdrive)
    private static final double ENCODER_FORWARD_DEG = 180.0;
    public static final double TURRET_DEG_PER_TICK = 360.0 / (8192.0 * 2.0);
    private static final double TURRET_VEL_SCALE = TURRET_DEG_PER_TICK * (1000.0 / Q_VEL_MS);
    private static final double PWM_LAG_SEC = 0.001; // 1 kHz PWM capture period
    private static final double MAX_SYNC_ERR_DEG = 5.0;
    private static final double MAX_PLAUSIBLE_SPEED_DEG_S = 1200.0; // ~1.8x physical free speed
    private static final double MAX_STEP_JUMP_MARGIN_DEG = 10.0;

    private static OctoQuad octoquad;
    private static final OctoQuad.EncoderDataBlock data = new OctoQuad.EncoderDataBlock();

    private static boolean connected = false;
    private static boolean seeded = false;
    private static int lastUptimeMs = -1;
    private static int seedQuadTicks = 0;
    private static double seedTurretDeg = 0.0;

    // Primitive-only seed accumulator (zero allocations)
    private static int seedCount = 0;
    private static int seedMinPulseUs = 0;
    private static int seedMaxPulseUs = 0;
    private static double seedPulseSumUs = 0.0;
    private static int seedStartQuadTicks = 0;

    private static double positionDeg = 0.0;
    private static double velocityDegPerSec = 0.0;
    private static double syncErrorDeg = Double.NaN;
    private static boolean absValid = false;
    private static boolean hasPrevPosition = false;
    private static boolean spikeDetected = false;
    private static int rawQuadTicks = 0;
    private static int rawAbsPulseUs = 0;

    private static long lastReadNs = 0L;
    private static double dt = 0.0;

    @Override
    public void init() {
        octoquad = h.get(OctoQuad.class, "octoquad");
        connected = (octoquad.getChipId() == OctoQuad.OCTOQUAD_CHIP_ID);
        lastReadNs = 0L;
        dt = 0.0;
        hasPrevPosition = false;
        spikeDetected = false;

        if (!connected) return;

        // Detect OctoQuad power-cycle / ESD reset between OpModes so stale quad offsets are never trusted
        int uptimeMs = octoquad.getUptimeMs();
        if (seeded && lastUptimeMs >= 0 && uptimeMs < lastUptimeMs) {
            seeded = false;
            resetSeedAccumulator();
        }
        lastUptimeMs = uptimeMs;

        // Avoid redundant flash writes on every OpMode init
        configureOctoQuadIfNeeded();

        if (!seeded) {
            resetSeedAccumulator();
            seedEncoder();
        } else {
            // Refresh live cache immediately so init_loop() telemetry & isHealthy() are never stale
            octoquad.readAllEncoderData(data);
            updateFromData();
        }
    }

    @Override
    public void init_loop() {
        // Accumulate clean ABS seed samples until latched (zero I2C traffic once seeded)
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

    /**
     * Blocking multi-sample seed helper for LinearOpMode utilities (e.g., calibration OpModes).
     * Returns true once seeded within {@code timeoutMs}.
     */
    public static boolean seedBlocking(long timeoutMs) {
        if (!connected) return false;
        long deadlineNs = System.nanoTime() + timeoutMs * 1_000_000L;
        while (!seeded && System.nanoTime() < deadlineNs) {
            seedEncoder();
            if (seeded) break;
            try {
                Thread.sleep(4);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
                break;
            }
        }
        return seeded;
    }

    /** Continuous unwrapped turret position in degrees (0 = forward, CW = +, ~0.022 deg resolution). */
    public static double getPosition() {
        return positionDeg;
    }

    /** Hardware-computed turret velocity in deg/s (~2.2 deg/s resolution, ~5 ms avg group delay). */
    public static double getVelocity() {
        return velocityDegPerSec;
    }

    /** Velocity-lag-compensated Quad-vs-ABS disagreement in turret degrees (NaN if invalid/unseeded). */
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

    /** Latest raw 32-bit quadrature counts from OctoQuad Port 0. */
    public static int getRawQuadTicks() {
        return rawQuadTicks;
    }

    /** Latest raw PWM pulse width in microseconds from OctoQuad Port 4. */
    public static int getRawAbsPulseUs() {
        return rawAbsPulseUs;
    }

    /** Latest clamped ABS encoder angle in [0, 360] deg (NaN if ABS pulse is invalid). */
    public static double getRawAbsEncDeg() {
        return absValid ? absToEncDeg(rawAbsPulseUs) : Double.NaN;
    }

    public static boolean isConnected() {
        return connected;
    }

    /** True if the OctoQuad is connected, seeded, glitch-free, and Quad agrees with ABS (when valid). */
    public static boolean isHealthy() {
        return connected && seeded && !spikeDetected
                && (!absValid || Math.abs(syncErrorDeg) < MAX_SYNC_ERR_DEG);
    }

    public static boolean isSeeded() {
        return seeded;
    }

    public static boolean isAbsValid() {
        return absValid;
    }

    /** Forces a fresh multi-sample ABS seed (only call when turret is stationary inside (-90, +90) deg). */
    public static void reseed() {
        seeded = false;
        hasPrevPosition = false;
        spikeDetected = false;
        resetSeedAccumulator();
        seedEncoder();
    }

    private static void configureOctoQuadIfNeeded() {
        boolean needsConfig = octoquad.getChannelBankConfig()
                != OctoQuad.ChannelBankConfig.BANK1_QUADRATURE_BANK2_PULSE_WIDTH
                || octoquad.getSingleEncoderDirection(Q) != OctoQuad.EncoderDirection.REVERSE
                || octoquad.getSingleVelocitySampleInterval(Q) != Q_VEL_MS
                || octoquad.getSingleChannelPulseWidthTracksWrap(A)
                || octoquad.getSingleVelocitySampleInterval(A) != A_VEL_MS
                || octoquad.getI2cRecoveryMode()
                        != OctoQuad.I2cRecoveryMode.MODE_2_M1_PLUS_SCL_IDLE_ONESHOT_TGL;

        if (!needsConfig) {
            OctoQuad.ChannelPulseWidthParams pw = octoquad.getSingleChannelPulseWidthParams(A);
            if (pw == null || pw.min_length_us != 4 || pw.max_length_us != 998) {
                needsConfig = true;
            }
        }

        if (needsConfig) {
            octoquad.setChannelBankConfig(OctoQuad.ChannelBankConfig.BANK1_QUADRATURE_BANK2_PULSE_WIDTH);
            octoquad.setSingleEncoderDirection(Q, OctoQuad.EncoderDirection.REVERSE);
            octoquad.setSingleVelocitySampleInterval(Q, Q_VEL_MS);

            octoquad.setSingleChannelPulseWidthParams(A, new OctoQuad.ChannelPulseWidthParams(4, 998));
            octoquad.setSingleChannelPulseWidthTracksWrap(A, false);
            octoquad.setSingleVelocitySampleInterval(A, A_VEL_MS);
            octoquad.setI2cRecoveryMode(OctoQuad.I2cRecoveryMode.MODE_2_M1_PLUS_SCL_IDLE_ONESHOT_TGL);

            octoquad.saveParametersToFlash();
        }
    }

    private static void resetSeedAccumulator() {
        seedCount = 0;
        seedMinPulseUs = Integer.MAX_VALUE;
        seedMaxPulseUs = Integer.MIN_VALUE;
        seedPulseSumUs = 0.0;
        seedStartQuadTicks = 0;
    }

    private static void seedEncoder() {
        if (!connected) return;
        octoquad.readAllEncoderData(data);
        trySeedFromData();
        updateFromData();
    }

    private static void trySeedFromData() {
        int pulseUs = data.positions[A];
        if (pulseUs < MIN_VALID_PULSE_US || pulseUs > MAX_VALID_PULSE_US) return;

        int quadTicks = data.positions[Q];
        if (seedCount == 0) {
            seedStartQuadTicks = quadTicks;
            seedMinPulseUs = pulseUs;
            seedMaxPulseUs = pulseUs;
            seedPulseSumUs = pulseUs;
            seedCount = 1;
            return;
        }

        int newMin = Math.min(seedMinPulseUs, pulseUs);
        int newMax = Math.max(seedMaxPulseUs, pulseUs);
        if ((newMax - newMin) > SEED_MAX_SPREAD_US
                || Math.abs(quadTicks - seedStartQuadTicks) > SEED_MAX_QUAD_DRIFT_TICKS) {
            // Transient glitch or movement while seeding; restart clean window from this sample
            seedStartQuadTicks = quadTicks;
            seedMinPulseUs = pulseUs;
            seedMaxPulseUs = pulseUs;
            seedPulseSumUs = pulseUs;
            seedCount = 1;
            return;
        }

        seedMinPulseUs = newMin;
        seedMaxPulseUs = newMax;
        seedPulseSumUs += pulseUs;
        seedCount++;

        if (seedCount >= SEED_SAMPLE_COUNT) {
            double meanPulseUs = seedPulseSumUs / seedCount;
            seedQuadTicks = quadTicks;
            seedTurretDeg = (absToEncDeg(meanPulseUs) - ENCODER_FORWARD_DEG) / 2.0;
            seeded = true;
        }
    }

    private static void updateFromData() {
        rawQuadTicks = data.positions[Q];
        rawAbsPulseUs = data.positions[A];
        velocityDegPerSec = data.velocities[Q] * TURRET_VEL_SCALE;

        absValid = (rawAbsPulseUs >= MIN_VALID_PULSE_US && rawAbsPulseUs <= MAX_VALID_PULSE_US);

        if (!seeded) {
            syncErrorDeg = Double.NaN;
            return;
        }

        double candidatePosDeg = seedTurretDeg + (rawQuadTicks - seedQuadTicks) * TURRET_DEG_PER_TICK;

        // Reject physically impossible single-tick I2C corruption jumps (triggers clean motor failover)
        if (hasPrevPosition && dt > 0.0 && dt < 0.25) {
            double maxPlausibleJump = MAX_PLAUSIBLE_SPEED_DEG_S * dt + MAX_STEP_JUMP_MARGIN_DEG;
            if (Math.abs(candidatePosDeg - positionDeg) > maxPlausibleJump) {
                spikeDetected = true;
                syncErrorDeg = Double.NaN;
                return;
            }
        }
        spikeDetected = false;
        positionDeg = candidatePosDeg;
        hasPrevPosition = true;

        if (absValid) {
            // Account for ~1 ms PWM capture period lag during high-speed slews
            double lagCompTurretDeg = positionDeg - velocityDegPerSec * PWM_LAG_SEC;
            double quadEncDeg = wrap360(lagCompTurretDeg * 2.0 + ENCODER_FORWARD_DEG);
            syncErrorDeg = AngleUnit.normalizeDegrees(quadEncDeg - absToEncDeg(rawAbsPulseUs)) / 2.0;
        } else {
            syncErrorDeg = Double.NaN;
        }
    }

    /** Maps a valid PWM pulse in [2, 1000] us linearly into [0, 360] deg without wrap-flip at the edges. */
    private static double absToEncDeg(double pulseUs) {
        double clamped = Math.max(MIN_PULSE_US, Math.min(MAX_PULSE_US, pulseUs));
        return ((clamped - MIN_PULSE_US) / PULSE_SPAN_US) * 360.0;
    }

    private static double wrap360(double deg) {
        return ((deg % 360.0) + 360.0) % 360.0;
    }
}