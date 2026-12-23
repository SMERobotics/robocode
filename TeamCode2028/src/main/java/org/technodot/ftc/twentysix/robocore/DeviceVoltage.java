package org.technodot.ftc.twentysix.robocore;

import com.qualcomm.robotcore.hardware.VoltageSensor;

/**
 * Shared 25 Hz cached battery voltage sensor device following the {@link DeviceEncoder}
 * on-demand {@code read()} pattern.
 *
 * <p>{@code LynxVoltageSensor.getVoltage()} executes a blocking non-bulk {@code LynxGetADCCommand}
 * (~2-3 ms per call). {@link #loop()} is intentionally empty so callers ({@link DeviceExtake},
 * {@link DeviceTurret}) call {@link #read()} on demand; hardware refreshes are automatically
 * rate-limited to {@link #REFRESH_INTERVAL_NS} (40 ms / 25 Hz) across all callers.
 */
public class DeviceVoltage extends Device {

    /** 25 Hz hardware ADC refresh interval (40 ms). */
    public static final long REFRESH_INTERVAL_NS = 40_000_000L;
    private static final double DEFAULT_VOLTAGE = 12.0;
    private static final double MIN_VALID_VOLTAGE = 4.0;

    private static VoltageSensor voltageSensor = null;
    private static double cachedVoltage = DEFAULT_VOLTAGE;
    private static long lastReadNs = 0L;

    @Override
    public void init() {
        voltageSensor = null;
        for (VoltageSensor vs : h.voltageSensor) {
            if (vs != null) {
                voltageSensor = vs;
                break;
            }
        }
        cachedVoltage = DEFAULT_VOLTAGE;
        lastReadNs = 0L;
        forceRead();
    }

    @Override
    public void init_loop() {
    }

    @Override
    public void start() {
        forceRead();
    }

    @Override
    public void loop() {
        // Intentionally empty; callers invoke read() on demand
    }

    @Override
    public void stop() {
    }

    /**
     * Refreshes cached battery voltage from the REV Hub ADC at most once per
     * {@link #REFRESH_INTERVAL_NS} (40 ms / 25 Hz).
     */
    public static void read() {
        long nowNs = System.nanoTime();
        if (voltageSensor != null && (lastReadNs == 0L || (nowNs - lastReadNs) >= REFRESH_INTERVAL_NS)) {
            double v = voltageSensor.getVoltage();
            if (Double.isFinite(v) && v > MIN_VALID_VOLTAGE) {
                cachedVoltage = v;
                lastReadNs = nowNs;
            }
        }
    }

    /** Forces an immediate live ADC sample (called on init/start or explicit transitions). */
    public static void forceRead() {
        if (voltageSensor != null) {
            double v = voltageSensor.getVoltage();
            if (Double.isFinite(v) && v > MIN_VALID_VOLTAGE) {
                cachedVoltage = v;
                lastReadNs = System.nanoTime();
            }
        }
    }

    /** Latest cached battery voltage in Volts (does not trigger an ADC transaction). */
    public static double getVoltage() {
        return cachedVoltage;
    }

    /** Elapsed seconds since the most recent live ADC measurement (0.0 immediately after refresh). */
    public static double getAgeSec() {
        if (lastReadNs == 0L) return Double.POSITIVE_INFINITY;
        return Math.max(0.0, (System.nanoTime() - lastReadNs) * 1e-9);
    }

    /** System.nanoTime() timestamp of the most recent live ADC measurement. */
    public static long getReadTimestampNs() {
        return lastReadNs;
    }

    /** True if a valid {@link VoltageSensor} was bound during {@link #init()}. */
    public static boolean isConnected() {
        return voltageSensor != null;
    }
}
