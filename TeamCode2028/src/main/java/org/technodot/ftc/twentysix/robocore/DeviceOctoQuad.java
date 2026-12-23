package org.technodot.ftc.twentysix.robocore;

import com.qualcomm.hardware.digitalchickenlabs.OctoQuad;

import java.util.function.LongSupplier;

/**
 * Shared hardware owner and bulk-read coordinator for the DigitalChickenLabs OctoQuad
 * ({@code "octoquad"}) following the on-demand {@code read*()} pattern.
 *
 * <p>Owns hardware binding, chip-ID verification, cross-OpMode power-cycle/ESD reboot detection
 * ({@link #getBootGeneration()}), board-level and flash-deduplicated channel configuration, and
 * zero-allocation CRC-validated bulk I2C reads for both encoder channels and the onboard localizer
 * (including single-transaction combined reads via {@link #readAll()}).
 *
 * <p>Must be initialized before dependent OctoQuad devices (such as {@link DeviceEncoder} and
 * {@code DeviceLocalizer}). {@link #loop()} is intentionally empty; consumers trigger reads on
 * demand or share a single per-cycle bulk transaction when {@link #setManualBulkCaching(boolean)}
 * is enabled.
 */
public class DeviceOctoQuad extends Device {

    public static final String HARDWARE_NAME = "octoquad";

    public static final OctoQuad.ChannelBankConfig DEFAULT_CHANNEL_BANK_CONFIG =
            OctoQuad.ChannelBankConfig.BANK1_QUADRATURE_BANK2_PULSE_WIDTH;
    public static final OctoQuad.I2cRecoveryMode DEFAULT_I2C_RECOVERY_MODE =
            OctoQuad.I2cRecoveryMode.MODE_2_M1_PLUS_SCL_IDLE_ONESHOT_TGL;

    private static OctoQuad octoquad = null;
    private static LongSupplier nanoClock = System::nanoTime;

    // Pre-allocated scratch and committed data blocks (zero per-cycle allocations)
    private static final OctoQuad.EncoderDataBlock scratchEncoderData = new OctoQuad.EncoderDataBlock();
    private static final OctoQuad.EncoderDataBlock encoderData = new OctoQuad.EncoderDataBlock();
    private static final OctoQuad.LocalizerDataBlock scratchLocalizerData = new OctoQuad.LocalizerDataBlock();
    private static final OctoQuad.LocalizerDataBlock localizerData = new OctoQuad.LocalizerDataBlock();

    // Lifecycle, connection & cross-OpMode reboot tracking
    private static boolean initialized = false;
    private static boolean connected = false;
    private static boolean wasConnected = false;
    private static int lastUptimeMs = -1;
    private static int bootGeneration = 0;
    private static boolean rebootDetectedOnInit = false;
    private static OctoQuad.FirmwareVersion firmwareVersion = null;
    private static boolean paramsDirty = false;

    // Per-OpMode bulk read & cache state
    private static boolean manualBulkCaching = false;
    private static boolean encoderCacheValid = false;
    private static boolean localizerCacheValid = false;
    private static boolean hasEncoderData = false;
    private static boolean hasLocalizerData = false;
    private static boolean lastEncoderCrcOk = false;
    private static boolean lastLocalizerCrcOk = false;
    private static long encoderReadSeq = 0L;
    private static long localizerReadSeq = 0L;
    private static long encoderReadTimestampNs = 0L;
    private static long localizerReadTimestampNs = 0L;
    private static int encoderCrcErrorCount = 0;
    private static int localizerCrcErrorCount = 0;

    @Override
    public void init() {
        initWithHardware(h.get(OctoQuad.class, HARDWARE_NAME));
    }

    @Override
    public void init_loop() {
        // Intentionally empty; consumers poll during init_loop() as needed
    }

    @Override
    public void start() {
        clearBulkCache();
    }

    @Override
    public void loop() {
        // Intentionally empty; callers invoke read*() on demand
    }

    @Override
    public void stop() {
        initialized = false;
        clearBulkCache();
    }

    static void initWithHardware(OctoQuad hardware) {
        octoquad = hardware;
        initialized = true;
        connected = (octoquad != null && octoquad.getChipId() == OctoQuad.OCTOQUAD_CHIP_ID);
        rebootDetectedOnInit = false;
        firmwareVersion = null;
        paramsDirty = false;

        manualBulkCaching = false;
        encoderCacheValid = false;
        localizerCacheValid = false;
        hasEncoderData = false;
        hasLocalizerData = false;
        lastEncoderCrcOk = false;
        lastLocalizerCrcOk = false;
        encoderReadTimestampNs = 0L;
        localizerReadTimestampNs = 0L;
        encoderCrcErrorCount = 0;
        localizerCrcErrorCount = 0;

        if (!connected) {
            wasConnected = false;
            lastUptimeMs = -1;
            return;
        }

        // Detect OctoQuad power-cycle / ESD reset between OpModes so stale offsets/state are never trusted
        int uptimeMs = octoquad.getUptimeMs();
        if (!wasConnected) {
            boolean hadPriorSession = (bootGeneration > 0);
            bootGeneration++;
            rebootDetectedOnInit = hadPriorSession;
        } else if (lastUptimeMs >= 0 && uptimeMs < lastUptimeMs) {
            bootGeneration++;
            rebootDetectedOnInit = true;
        }
        lastUptimeMs = uptimeMs;
        wasConnected = true;

        firmwareVersion = octoquad.getFirmwareVersion();

        // Board-level OctoQuad settings shared across all channels and consumers
        configureChannelBankIfNeeded(DEFAULT_CHANNEL_BANK_CONFIG);
        configureI2cRecoveryModeIfNeeded(DEFAULT_I2C_RECOVERY_MODE);
        saveParametersToFlashIfNeeded();
    }

    // =========================================================================
    // Connection, Lifecycle & Diagnostics
    // =========================================================================

    /** True if {@link #init()} has been called in the active OpMode session. */
    public static boolean isInitialized() {
        return initialized;
    }

    /** True if the OctoQuad responded with the expected chip ID during {@link #init()}. */
    public static boolean isConnected() {
        return connected;
    }

    /**
     * Monotonic session/boot counter incremented on first connection and whenever a power-cycle,
     * ESD reboot, or disconnect/reconnect is detected during {@link #init()}. Dependent devices
     * compare their latched generation against this value to invalidate stale hardware state.
     */
    public static int getBootGeneration() {
        return bootGeneration;
    }

    /** True if the most recent {@link #init()} detected an OctoQuad reboot or reconnect. */
    public static boolean wasRebootDetectedOnInit() {
        return rebootDetectedOnInit;
    }

    /** OctoQuad uptime in milliseconds sampled during the most recent {@link #init()} (-1 if disconnected). */
    public static int getLastUptimeMs() {
        return lastUptimeMs;
    }

    /** Cached OctoQuad firmware version read during {@link #init()} (null if disconnected). */
    public static OctoQuad.FirmwareVersion getFirmwareVersion() {
        return firmwareVersion;
    }

    /** Cached OctoQuad firmware version string read during {@link #init()} ("unknown" if disconnected). */
    public static String getFirmwareVersionString() {
        return firmwareVersion != null ? firmwareVersion.toString() : "unknown";
    }

    /** Underlying FTC SDK {@link OctoQuad} handle for consumer-specific configuration/commands. */
    public static OctoQuad getHardware() {
        return octoquad;
    }

    // =========================================================================
    // Flash-Safe Board & Channel Configuration Helpers
    // =========================================================================

    /** Updates channel bank configuration only if it differs from the current OctoQuad setting. */
    public static boolean configureChannelBankIfNeeded(OctoQuad.ChannelBankConfig config) {
        if (!connected || config == null) return false;
        if (octoquad.getChannelBankConfig() != config) {
            octoquad.setChannelBankConfig(config);
            paramsDirty = true;
            return true;
        }
        return false;
    }

    /** Updates I2C bus recovery mode only if it differs from the current OctoQuad setting. */
    public static boolean configureI2cRecoveryModeIfNeeded(OctoQuad.I2cRecoveryMode mode) {
        if (!connected || mode == null) return false;
        if (octoquad.getI2cRecoveryMode() != mode) {
            octoquad.setI2cRecoveryMode(mode);
            paramsDirty = true;
            return true;
        }
        return false;
    }

    /** Updates a single encoder channel's direction only if it differs from the current setting. */
    public static boolean configureEncoderDirectionIfNeeded(int channel, OctoQuad.EncoderDirection direction) {
        validateChannel(channel);
        if (!connected || direction == null) return false;
        if (octoquad.getSingleEncoderDirection(channel) != direction) {
            octoquad.setSingleEncoderDirection(channel, direction);
            paramsDirty = true;
            return true;
        }
        return false;
    }

    /** Updates a single channel's velocity sample interval only if it differs from the current setting. */
    public static boolean configureVelocitySampleIntervalIfNeeded(int channel, int velocityIntervalMs) {
        validateChannel(channel);
        if (!connected) return false;
        if (octoquad.getSingleVelocitySampleInterval(channel) != velocityIntervalMs) {
            octoquad.setSingleVelocitySampleInterval(channel, velocityIntervalMs);
            paramsDirty = true;
            return true;
        }
        return false;
    }

    /**
     * Configures a quadrature channel's direction and velocity interval, writing to the OctoQuad
     * only for fields that differ from current hardware settings.
     */
    public static boolean configureQuadratureChannel(
            int channel, OctoQuad.EncoderDirection direction, int velocityIntervalMs) {
        validateChannel(channel);
        if (!connected) return false;
        boolean changed = configureEncoderDirectionIfNeeded(channel, direction);
        changed |= configureVelocitySampleIntervalIfNeeded(channel, velocityIntervalMs);
        return changed;
    }

    /**
     * Configures a pulse-width channel's min/max pulse bounds, wrap tracking, and velocity
     * interval, writing to the OctoQuad only for fields that differ from current hardware settings.
     */
    public static boolean configurePulseWidthChannel(
            int channel, int minPulseUs, int maxPulseUs, boolean tracksWrap, int velocityIntervalMs) {
        validateChannel(channel);
        if (!connected) return false;
        boolean changed = false;

        OctoQuad.ChannelPulseWidthParams pw = octoquad.getSingleChannelPulseWidthParams(channel);
        if (pw == null || pw.min_length_us != minPulseUs || pw.max_length_us != maxPulseUs) {
            octoquad.setSingleChannelPulseWidthParams(channel, minPulseUs, maxPulseUs);
            changed = true;
        }
        if (octoquad.getSingleChannelPulseWidthTracksWrap(channel) != tracksWrap) {
            octoquad.setSingleChannelPulseWidthTracksWrap(channel, tracksWrap);
            changed = true;
        }
        if (octoquad.getSingleVelocitySampleInterval(channel) != velocityIntervalMs) {
            octoquad.setSingleVelocitySampleInterval(channel, velocityIntervalMs);
            changed = true;
        }

        if (changed) {
            paramsDirty = true;
        }
        return changed;
    }

    /** Commits modified OctoQuad parameters to non-volatile flash only if any parameter changed. */
    public static void saveParametersToFlashIfNeeded() {
        if (connected && paramsDirty) {
            octoquad.saveParametersToFlash();
            paramsDirty = false;
        }
    }

    /** True if parameter changes are pending a flash commit via {@link #saveParametersToFlashIfNeeded()}. */
    public static boolean hasUnsavedParameters() {
        return paramsDirty;
    }

    // =========================================================================
    // Bulk I2C Reads & Per-Cycle Cache Control
    // =========================================================================

    /**
     * Enables or disables manual per-cycle bulk caching (analogous to {@code LynxModule.BulkCachingMode.MANUAL}).
     *
     * <p>When {@code false} (default), every {@link #readEncoderData()}, {@link #readLocalizerData()},
     * and {@link #readAll()} performs an immediate I2C read. When {@code true}, reads reuse the
     * cached snapshot until {@link #clearBulkCache()} is called, letting {@link #readAll()} serve
     * both encoder and localizer consumers from a single combined I2C transaction per cycle.
     */
    public static void setManualBulkCaching(boolean enabled) {
        manualBulkCaching = enabled;
        clearBulkCache();
    }

    public static boolean isManualBulkCaching() {
        return manualBulkCaching;
    }

    /** Marks per-cycle bulk caches stale so the next {@code read*()} call fetches fresh I2C data. */
    public static void clearBulkCache() {
        encoderCacheValid = false;
        localizerCacheValid = false;
    }

    /**
     * Performs a bulk I2C read of all 8 encoder channels (positions + velocities) unless manual
     * bulk caching already populated encoder data this cycle.
     *
     * @return true if the resulting encoder data passed CRC validation.
     */
    public static boolean readEncoderData() {
        if (!connected) return false;
        if (manualBulkCaching && encoderCacheValid) {
            return lastEncoderCrcOk;
        }
        return forceReadEncoderData();
    }

    /** Unconditionally performs a fresh bulk I2C read of all 8 encoder channels. */
    public static boolean forceReadEncoderData() {
        if (!connected) return false;
        octoquad.readAllEncoderData(scratchEncoderData);
        applyEncoderRead(nanoClock.getAsLong());
        return lastEncoderCrcOk;
    }

    /**
     * Performs a bulk I2C read of the onboard localizer block unless manual bulk caching already
     * populated localizer data this cycle.
     *
     * @return true if the resulting localizer data passed CRC validation.
     */
    public static boolean readLocalizerData() {
        if (!connected) return false;
        if (manualBulkCaching && localizerCacheValid) {
            return lastLocalizerCrcOk;
        }
        return forceReadLocalizerData();
    }

    /** Unconditionally performs a fresh bulk I2C read of the onboard localizer block. */
    public static boolean forceReadLocalizerData() {
        if (!connected) return false;
        octoquad.readLocalizerData(scratchLocalizerData);
        applyLocalizerRead(nanoClock.getAsLong());
        return lastLocalizerCrcOk;
    }

    /**
     * Performs a single contiguous I2C read of both localizer data and all 8 encoder channels
     * unless manual bulk caching already populated both blocks this cycle.
     *
     * @return true if both blocks passed CRC validation.
     */
    public static boolean readAll() {
        if (!connected) return false;
        if (manualBulkCaching && encoderCacheValid && localizerCacheValid) {
            return lastEncoderCrcOk && lastLocalizerCrcOk;
        }
        return forceReadAll();
    }

    /** Unconditionally performs a single combined I2C read of localizer and all encoder channels. */
    public static boolean forceReadAll() {
        if (!connected) return false;
        octoquad.readLocalizerDataAndAllEncoderData(scratchLocalizerData, scratchEncoderData);
        long nowNs = nanoClock.getAsLong();
        applyLocalizerRead(nowNs);
        applyEncoderRead(nowNs);
        return lastLocalizerCrcOk && lastEncoderCrcOk;
    }

    // =========================================================================
    // Encoder Data Accessors (Zero Allocation)
    // =========================================================================

    /** Latest CRC-verified 32-bit position (quad ticks or PWM pulse us) for {@code channel} [0..7]. */
    public static int getEncoderPosition(int channel) {
        validateChannel(channel);
        return encoderData.positions[channel];
    }

    /** Latest CRC-verified 16-bit velocity (counts per sample interval) for {@code channel} [0..7]. */
    public static short getEncoderVelocity(int channel) {
        validateChannel(channel);
        return encoderData.velocities[channel];
    }

    /** True if connected, at least one valid encoder packet was received, and the latest read passed CRC. */
    public static boolean isEncoderDataValid() {
        return connected && hasEncoderData && lastEncoderCrcOk;
    }

    /** True if the most recent encoder bulk read passed CRC validation. */
    public static boolean isEncoderCrcOk() {
        return lastEncoderCrcOk;
    }

    /** Monotonic counter incremented on every encoder I2C bulk read attempt (valid or CRC-failed). */
    public static long getEncoderReadSeq() {
        return encoderReadSeq;
    }

    /** {@code System.nanoTime()} captured immediately after the latest encoder I2C read. */
    public static long getEncoderReadTimestampNs() {
        return encoderReadTimestampNs;
    }

    /** Count of encoder bulk reads that failed CRC during the current OpMode. */
    public static int getEncoderCrcErrorCount() {
        return encoderCrcErrorCount;
    }

    // =========================================================================
    // Localizer Data Accessors (Zero Allocation)
    // =========================================================================

    /** Latest CRC-verified localizer data block (retained across CRC faults; inspect validity separately). */
    public static OctoQuad.LocalizerDataBlock getLocalizerData() {
        return localizerData;
    }

    /** Copies the latest CRC-verified localizer data block into {@code out}. */
    public static void copyLocalizerData(OctoQuad.LocalizerDataBlock out) {
        copyLocalizerBlock(localizerData, out);
    }

    /** True if connected, at least one valid localizer packet was received, and the latest read passed CRC. */
    public static boolean isLocalizerCrcOk() {
        return connected && hasLocalizerData && lastLocalizerCrcOk;
    }

    /** True if the latest localizer read passed CRC and reports {@link OctoQuad.LocalizerStatus#RUNNING}. */
    public static boolean isLocalizerDataValid() {
        return isLocalizerCrcOk()
                && localizerData.localizerStatus == OctoQuad.LocalizerStatus.RUNNING;
    }

    /** Monotonic counter incremented on every localizer I2C bulk read attempt (valid or CRC-failed). */
    public static long getLocalizerReadSeq() {
        return localizerReadSeq;
    }

    /** {@code System.nanoTime()} captured immediately after the latest localizer I2C read. */
    public static long getLocalizerReadTimestampNs() {
        return localizerReadTimestampNs;
    }

    /** Count of localizer bulk reads that failed CRC during the current OpMode. */
    public static int getLocalizerCrcErrorCount() {
        return localizerCrcErrorCount;
    }

    // =========================================================================
    // Internal Helpers & Test Hooks
    // =========================================================================

    private static void applyEncoderRead(long nowNs) {
        encoderReadTimestampNs = nowNs;
        encoderReadSeq++;
        encoderCacheValid = true;

        if (scratchEncoderData.crcOk) {
            scratchEncoderData.copyTo(encoderData);
            hasEncoderData = true;
            lastEncoderCrcOk = true;
        } else {
            lastEncoderCrcOk = false;
            encoderCrcErrorCount++;
        }
    }

    private static void applyLocalizerRead(long nowNs) {
        localizerReadTimestampNs = nowNs;
        localizerReadSeq++;
        localizerCacheValid = true;

        if (scratchLocalizerData.crcOk) {
            copyLocalizerBlock(scratchLocalizerData, localizerData);
            hasLocalizerData = true;
            lastLocalizerCrcOk = true;
        } else {
            lastLocalizerCrcOk = false;
            localizerCrcErrorCount++;
        }
    }

    private static void copyLocalizerBlock(
            OctoQuad.LocalizerDataBlock src, OctoQuad.LocalizerDataBlock dst) {
        dst.localizerStatus = src.localizerStatus;
        dst.crcOk = src.crcOk;
        dst.heading_rad = src.heading_rad;
        dst.posX_mm = src.posX_mm;
        dst.posY_mm = src.posY_mm;
        dst.velX_mmS = src.velX_mmS;
        dst.velY_mmS = src.velY_mmS;
        dst.velHeading_radS = src.velHeading_radS;
    }

    private static void validateChannel(int channel) {
        if (channel < OctoQuad.ENCODER_FIRST || channel > OctoQuad.ENCODER_LAST) {
            throw new IllegalArgumentException(
                    "OctoQuad channel out of range [0..7]: " + channel);
        }
    }

    static void setNanoClockForTest(LongSupplier clock) {
        nanoClock = (clock != null) ? clock : System::nanoTime;
    }

    static void resetStaticStateForTest() {
        octoquad = null;
        nanoClock = System::nanoTime;
        initialized = false;
        connected = false;
        wasConnected = false;
        lastUptimeMs = -1;
        bootGeneration = 0;
        rebootDetectedOnInit = false;
        firmwareVersion = null;
        paramsDirty = false;
        manualBulkCaching = false;
        encoderCacheValid = false;
        localizerCacheValid = false;
        hasEncoderData = false;
        hasLocalizerData = false;
        lastEncoderCrcOk = false;
        lastLocalizerCrcOk = false;
        encoderReadSeq = 0L;
        localizerReadSeq = 0L;
        encoderReadTimestampNs = 0L;
        localizerReadTimestampNs = 0L;
        encoderCrcErrorCount = 0;
        localizerCrcErrorCount = 0;
        for (int i = 0; i < OctoQuad.NUM_ENCODERS; i++) {
            scratchEncoderData.positions[i] = 0;
            scratchEncoderData.velocities[i] = 0;
            encoderData.positions[i] = 0;
            encoderData.velocities[i] = 0;
        }
        scratchEncoderData.crcOk = false;
        encoderData.crcOk = false;
        clearLocalizerBlock(scratchLocalizerData);
        clearLocalizerBlock(localizerData);
    }

    private static void clearLocalizerBlock(OctoQuad.LocalizerDataBlock block) {
        block.localizerStatus = null;
        block.crcOk = false;
        block.heading_rad = 0f;
        block.posX_mm = 0;
        block.posY_mm = 0;
        block.velX_mmS = 0;
        block.velY_mmS = 0;
        block.velHeading_radS = 0f;
    }
}
