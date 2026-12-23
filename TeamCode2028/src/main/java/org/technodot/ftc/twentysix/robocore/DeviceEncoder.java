package org.technodot.ftc.twentysix.robocore;

import com.qualcomm.hardware.digitalchickenlabs.OctoQuad;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

/**
 * Turret encoder device backed by {@link DeviceOctoQuad} (REV Through Bore Encoder V2 at 2:1
 * overdrive: quadrature on {@link #QUAD_CHANNEL}, absolute PWM on {@link #ABS_CHANNEL}).
 *
 * <p>Handles glitch-proof multi-sample ABS boot seeding, continuous unwrapped turret position
 * tracking, velocity scaling, PWM lag-compensated Quad-vs-ABS cross-checking, and single-tick
 * jump rejection. Delegates OctoQuad hardware ownership, reboot detection, flash-safe channel
 * configuration, and bulk I2C reads to {@link DeviceOctoQuad}.
 */
public class DeviceEncoder extends Device {

    public static final int QUAD_CHANNEL = 0;
    public static final int ABS_CHANNEL = 4;

    private static final int Q_VEL_MS = 10;
    private static final int A_VEL_MS = 100;
    private static final int ABS_MIN_PULSE_PARAM_US = 4;
    private static final int ABS_MAX_PULSE_PARAM_US = 998;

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

    private static boolean seeded = false;
    private static int seededBootGeneration = -1;
    private static int seedQuadTicks = 0;
    private static double seedTurretDeg = 0.0;

    // Primitive-only seed accumulator (zero allocations)
    private static int seedCount = 0;
    private static int seedMinPulseUs = Integer.MAX_VALUE;
    private static int seedMaxPulseUs = Integer.MIN_VALUE;
    private static double seedPulseSumUs = 0.0;
    private static int seedStartQuadTicks = 0;

    private static double positionDeg = 0.0;
    private static double velocityDegPerSec = 0.0;
    private static double syncErrorDeg = Double.NaN;
    private static boolean absValid = false;
    private static boolean dataValid = false;
    private static boolean hasPrevPosition = false;
    private static boolean spikeDetected = false;
    private static int rawQuadTicks = 0;
    private static int rawAbsPulseUs = 0;

    private static long lastReadNs = 0L;
    private static long lastValidPositionNs = 0L;
    private static double dt = 0.0;
    private static long lastProcessedReadSeq = -1L;

    @Override
    public void init() {
        if (!DeviceOctoQuad.isInitialized()) {
            DeviceOctoQuad octoQuad = new DeviceOctoQuad();
            octoQuad.setup(h, t, a);
            octoQuad.init();
        }
        initAfterOctoQuad();
    }

    static void initAfterOctoQuad() {
        lastReadNs = 0L;
        lastValidPositionNs = 0L;
        dt = 0.0;
        hasPrevPosition = false;
        spikeDetected = false;
        dataValid = false;
        lastProcessedReadSeq = DeviceOctoQuad.getEncoderReadSeq();

        if (!DeviceOctoQuad.isConnected()) return;

        // Detect OctoQuad power-cycle / ESD reset between OpModes so stale quad offsets are never trusted
        int bootGen = DeviceOctoQuad.getBootGeneration();
        if (seeded && seededBootGeneration != bootGen) {
            seeded = false;
            seededBootGeneration = -1;
            resetSeedAccumulator();
        }

        // Configure turret channels only if they differ from current OctoQuad settings (avoids flash wear)
        DeviceOctoQuad.configureQuadratureChannel(
                QUAD_CHANNEL, OctoQuad.EncoderDirection.REVERSE, Q_VEL_MS);
        DeviceOctoQuad.configurePulseWidthChannel(
                ABS_CHANNEL, ABS_MIN_PULSE_PARAM_US, ABS_MAX_PULSE_PARAM_US, false, A_VEL_MS);
        DeviceOctoQuad.saveParametersToFlashIfNeeded();

        if (!seeded) {
            resetSeedAccumulator();
            seedEncoder();
        } else {
            // Refresh live cache immediately so init_loop() telemetry & isHealthy() are never stale
            DeviceOctoQuad.forceReadEncoderData();
            processSnapshot(false);
        }
    }

    @Override
    public void init_loop() {
        // Accumulate clean ABS seed samples until latched (zero I2C traffic once seeded)
        if (DeviceOctoQuad.isConnected() && !seeded) seedEncoder();
    }

    @Override
    public void start() {
        // Prevent the first read()/update() after START from seeing a huge dt from waiting in INIT
        lastReadNs = 0L;
        dt = 0.0;
        lastProcessedReadSeq = DeviceOctoQuad.getEncoderReadSeq();
    }

    @Override
    public void loop() {
        // Intentionally empty; caller invokes read() or update() on demand
    }

    @Override
    public void stop() {
    }

    /**
     * Fetches fresh encoder data via {@link DeviceOctoQuad#readEncoderData()} (or reuses the
     * current cycle's bulk snapshot when manual bulk caching is enabled) and updates all cached
     * turret measurements and {@code dt}.
     */
    public static void read() {
        if (!DeviceOctoQuad.isConnected()) return;
        DeviceOctoQuad.readEncoderData();
        update();
    }

    /**
     * Updates cached turret measurements and {@code dt} from the latest encoder snapshot already
     * read by {@link DeviceOctoQuad} (e.g., after {@link DeviceOctoQuad#readAll()}), without
     * initiating an extra I2C transaction. No-op if the latest snapshot was already processed.
     */
    public static void update() {
        if (!DeviceOctoQuad.isConnected()) return;
        long seq = DeviceOctoQuad.getEncoderReadSeq();
        if (seq == lastProcessedReadSeq) return;
        processSnapshot(true);
    }

    /**
     * Blocking multi-sample seed helper for LinearOpMode utilities (e.g., calibration OpModes).
     * Returns true once seeded within {@code timeoutMs}.
     */
    public static boolean seedBlocking(long timeoutMs) {
        if (!DeviceOctoQuad.isConnected()) return false;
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

    /** Exact seconds elapsed between the two most recent processed reads (0.0 on first read). */
    public static double getDt() {
        return dt;
    }

    /** {@code System.nanoTime()} captured immediately after the latest processed I2C read. */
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

    /** Delegates to {@link DeviceOctoQuad#isConnected()}. */
    public static boolean isConnected() {
        return DeviceOctoQuad.isConnected();
    }

    /** True if the OctoQuad is connected, seeded, CRC-valid, glitch-free, and Quad agrees with ABS (when valid). */
    public static boolean isHealthy() {
        return DeviceOctoQuad.isConnected() && seeded && dataValid && !spikeDetected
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
        seededBootGeneration = -1;
        hasPrevPosition = false;
        lastValidPositionNs = 0L;
        spikeDetected = false;
        resetSeedAccumulator();
        seedEncoder();
    }

    private static void resetSeedAccumulator() {
        seedCount = 0;
        seedMinPulseUs = Integer.MAX_VALUE;
        seedMaxPulseUs = Integer.MIN_VALUE;
        seedPulseSumUs = 0.0;
        seedStartQuadTicks = 0;
    }

    private static void seedEncoder() {
        if (!DeviceOctoQuad.isConnected()) return;
        DeviceOctoQuad.forceReadEncoderData();
        processSnapshot(false);
    }

    private static void processSnapshot(boolean trackTiming) {
        lastProcessedReadSeq = DeviceOctoQuad.getEncoderReadSeq();
        long readNs = DeviceOctoQuad.getEncoderReadTimestampNs();

        if (trackTiming) {
            dt = (lastReadNs == 0L || readNs <= lastReadNs) ? 0.0 : (readNs - lastReadNs) * 1e-9;
            lastReadNs = readNs;
        }

        if (!DeviceOctoQuad.isEncoderDataValid()) {
            dataValid = false;
            syncErrorDeg = Double.NaN;
            return;
        }

        dataValid = true;
        if (!seeded) {
            trySeedFromOctoQuad();
        }
        updateFromOctoQuad(readNs);
    }

    private static void trySeedFromOctoQuad() {
        int pulseUs = DeviceOctoQuad.getEncoderPosition(ABS_CHANNEL);
        if (pulseUs < MIN_VALID_PULSE_US || pulseUs > MAX_VALID_PULSE_US) return;

        int quadTicks = DeviceOctoQuad.getEncoderPosition(QUAD_CHANNEL);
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
            seededBootGeneration = DeviceOctoQuad.getBootGeneration();
            seeded = true;
        }
    }

    private static void updateFromOctoQuad(long readNs) {
        rawQuadTicks = DeviceOctoQuad.getEncoderPosition(QUAD_CHANNEL);
        rawAbsPulseUs = DeviceOctoQuad.getEncoderPosition(ABS_CHANNEL);
        velocityDegPerSec = DeviceOctoQuad.getEncoderVelocity(QUAD_CHANNEL) * TURRET_VEL_SCALE;

        absValid = (rawAbsPulseUs >= MIN_VALID_PULSE_US && rawAbsPulseUs <= MAX_VALID_PULSE_US);

        if (!seeded) {
            syncErrorDeg = Double.NaN;
            return;
        }

        double candidatePosDeg = seedTurretDeg + (rawQuadTicks - seedQuadTicks) * TURRET_DEG_PER_TICK;

        // Reject physically impossible single-tick I2C corruption jumps (triggers clean motor failover)
        double posDt = (lastValidPositionNs == 0L || readNs <= lastValidPositionNs)
                ? dt
                : (readNs - lastValidPositionNs) * 1e-9;
        if (hasPrevPosition && dt > 0.0 && posDt > 0.0 && posDt < 0.25) {
            double maxPlausibleJump = MAX_PLAUSIBLE_SPEED_DEG_S * posDt + MAX_STEP_JUMP_MARGIN_DEG;
            if (Math.abs(candidatePosDeg - positionDeg) > maxPlausibleJump) {
                spikeDetected = true;
                syncErrorDeg = Double.NaN;
                return;
            }
        }
        spikeDetected = false;
        positionDeg = candidatePosDeg;
        hasPrevPosition = true;
        lastValidPositionNs = readNs;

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

    static void resetStaticStateForTest() {
        seeded = false;
        seededBootGeneration = -1;
        seedQuadTicks = 0;
        seedTurretDeg = 0.0;
        resetSeedAccumulator();
        positionDeg = 0.0;
        velocityDegPerSec = 0.0;
        syncErrorDeg = Double.NaN;
        absValid = false;
        dataValid = false;
        hasPrevPosition = false;
        spikeDetected = false;
        rawQuadTicks = 0;
        rawAbsPulseUs = 0;
        lastReadNs = 0L;
        lastValidPositionNs = 0L;
        dt = 0.0;
        lastProcessedReadSeq = -1L;
    }
}
