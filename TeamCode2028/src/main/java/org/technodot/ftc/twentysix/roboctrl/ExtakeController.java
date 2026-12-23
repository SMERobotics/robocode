package org.technodot.ftc.twentysix.roboctrl;

/**
 * Pure-Java, zero-allocation optimal shooter ("extake") velocity controller for a
 * goBILDA 5203 Series 6000 RPM motor (28 CPR built-in Hall encoder) driven by a REV Control Hub
 * in {@code RUN_WITHOUT_ENCODER} + {@code ZeroPowerBehavior.FLOAT} mode.
 *
 * <p>Architecture:
 * <ul>
 *   <li>Exact {@code C^0}-continuous, volt-second-balanced VNH5050 CCM/DCM forward &amp; inverse
 *       actuator model (slow-decay, fast-decay, or linear CCM), exact {@code FLOAT} coast boundary
 *       ({@code V_eff = E_b + V_brush} at {@code u = 0}), and current-limited reverse plugging
 *       ({@code u < 0}) for Pontryagin minimum-time active step-downs.</li>
 *   <li>Variable-dt exact-ZOH 3-state position-fed EKF ({@code [theta, omega, d]}) with Joseph-form
 *       covariance update, delay-aligned post-saturation input, speed-dependent measurement noise
 *       {@code R_theta(omega) = dTheta^2/12 + omega^2 * sigma_t^2 + sigma_Hall^2}, and
 *       impulse-vs-drift Adaptive-{@code Q_omega} (freezes {@code d} updates during ball contact
 *       to eliminate post-shot overshoot).</li>
 *   <li>Multi-segment exact-ZOH Smith Predictor over {@code transportDelaySec}.</li>
 *   <li>Predictive bus-voltage sag model ({@code V_oc - R_batt * I_total}) between 25 Hz ADC reads.</li>
 *   <li>Hysteretic, bumpless dual-regime law: clamped 1-tick damped-deadbeat slew/brake (attaining
 *       the Pontryagin minimum-time bound) handing off to exact closed-form Scalar-DARE LQR hold
 *       with exact nonlinear equilibrium feedforward ({@code c0 + c1*w + c2*w^2}).</li>
 * </ul>
 */
public class ExtakeController {

    /** Active operating mode reported for telemetry and automated verification. */
    public enum Mode {
        UNINITIALIZED,
        IDLE_COAST,
        SLEW_UP,
        COAST_DOWN,
        BRAKE_DOWN,
        DEADBEAT_LAND,
        HOLD_LQG,
        BALL_RECOVERY,
        FAULT_STOP
    }

    /** Complete extake plant, CCM/DCM actuator, noise, and optimal control parameter set. */
    public static final class Params {
        // Encoder geometry (goBILDA 5203 1:1 6000 RPM = 28 countable events/rev)
        public double ticksPerRev = 28.0;

        // Stage 1: Electrical-free FLOAT coast-down drag ratios:
        //   omegaDot_coast = -(coastC0 + coastC1 * omega + coastC2 * omega^2)
        public double coastC0RadS2 = 6.5;
        public double coastC1PerSec = 0.085;
        public double coastC2PerRad = 0.00018;

        // Stage 2A: Pure-CCM electrical & inertial parameters (SI: V, rad, s, Ohm)
        public double kAVoltsPerRadS2 = 0.0165;
        public double kEVoltsPerRadS = 0.01858;
        public double vBrushVolts = 0.55;
        public double armatureResistanceOhms = 1.304;
        public double batteryResistanceOhms = 0.14;

        // Stage 2B & 3A: VNH5050 CCM/DCM actuator & reverse active-braking model
        //   dcmGamma = R_eff * T_pwm / (2 * L_a); set <= 0.0 to disable DCM (pure linear CCM)
        public double dcmGamma = 0.12;
        public double diodeDropVolts = 0.70;
        public boolean dcmFastDecay = false;
        public double reverseBrakeDiodeDropVolts = 0.90;

        // Timing, nominal voltage & electrical current limits
        //   maxBrakeCurrentAmps <= 0.0 enforces strictly unidirectional belt-safe u >= 0
        //   (gentle FLOAT coast on deceleration — zero reverse plugging or belt skip!).
        public double transportDelaySec = 0.0068;
        public double nominalVoltage = 12.0;
        public double maxAccelCurrentAmps = 14.0;
        public double maxBrakeCurrentAmps = 0.0;

        // Stage 3A: Empirical sensor noise decomposition
        public double bulkTimestampJitterSec = 0.00045;
        public double hallNoiseRad = 0.035;

        // Stage 4: Adaptive-Q 3-state EKF covariances
        public double qVelQuietRadS2PerS = 70.0;
        public double qDistQuietRadS4PerS = 450.0;
        public double qVelImpactRadS2PerS = 4_000.0;
        public double impactNisThreshold = 9.0;
        public double impactHoldDurationSec = 0.045;
        public double maxDisturbanceVoltsFraction = 0.55;

        // Stage 4: Scalar-DARE LQR & hysteretic dual-regime switching
        public double lqrQe = 1.0;
        public double lqrRu = 350.0;
        public double landingPole = 0.18;
        public double overshootGuardRadS = 1.5;
        public double holdEnterTolRadS = 3.0;
        public double holdExitTolRadS = 14.0;
        public double brakeEngageTolRadS = 14.0;
        public double brakeReleaseTolRadS = 4.0;

        // Stage 3B & 5: Optional turret gyroscopic drag & transfer shot-feed preview
        public double turretDeltaDragPerRadS = 0.0; // extra accel drag (rad/s^2) per |rad/s| turret yaw
        public double shotFeedBoostVolts = 0.0;
        public double shotFeedPulseSec = 0.030;
        public double shotFeedDelaySec = 0.0;       // mechanical travel delay from transfer open to wheel contact

        // Physics-based fire-readiness gate
        public double readyVelTolRadS = 4.5;        // ~43 RPM (~20 ticks/s)
        public double readyAccelTolRadS2 = 160.0;
        public double readyDwellSec = 0.020;

        public Params copy() {
            Params p = new Params();
            p.ticksPerRev = this.ticksPerRev;
            p.coastC0RadS2 = this.coastC0RadS2;
            p.coastC1PerSec = this.coastC1PerSec;
            p.coastC2PerRad = this.coastC2PerRad;
            p.kAVoltsPerRadS2 = this.kAVoltsPerRadS2;
            p.kEVoltsPerRadS = this.kEVoltsPerRadS;
            p.vBrushVolts = this.vBrushVolts;
            p.armatureResistanceOhms = this.armatureResistanceOhms;
            p.batteryResistanceOhms = this.batteryResistanceOhms;
            p.dcmGamma = this.dcmGamma;
            p.diodeDropVolts = this.diodeDropVolts;
            p.dcmFastDecay = this.dcmFastDecay;
            p.reverseBrakeDiodeDropVolts = this.reverseBrakeDiodeDropVolts;
            p.transportDelaySec = this.transportDelaySec;
            p.nominalVoltage = this.nominalVoltage;
            p.maxAccelCurrentAmps = this.maxAccelCurrentAmps;
            p.maxBrakeCurrentAmps = this.maxBrakeCurrentAmps;
            p.bulkTimestampJitterSec = this.bulkTimestampJitterSec;
            p.hallNoiseRad = this.hallNoiseRad;
            p.qVelQuietRadS2PerS = this.qVelQuietRadS2PerS;
            p.qDistQuietRadS4PerS = this.qDistQuietRadS4PerS;
            p.qVelImpactRadS2PerS = this.qVelImpactRadS2PerS;
            p.impactNisThreshold = this.impactNisThreshold;
            p.impactHoldDurationSec = this.impactHoldDurationSec;
            p.maxDisturbanceVoltsFraction = this.maxDisturbanceVoltsFraction;
            p.lqrQe = this.lqrQe;
            p.lqrRu = this.lqrRu;
            p.landingPole = this.landingPole;
            p.overshootGuardRadS = this.overshootGuardRadS;
            p.holdEnterTolRadS = this.holdEnterTolRadS;
            p.holdExitTolRadS = this.holdExitTolRadS;
            p.brakeEngageTolRadS = this.brakeEngageTolRadS;
            p.brakeReleaseTolRadS = this.brakeReleaseTolRadS;
            p.turretDeltaDragPerRadS = this.turretDeltaDragPerRadS;
            p.shotFeedBoostVolts = this.shotFeedBoostVolts;
            p.shotFeedPulseSec = this.shotFeedPulseSec;
            p.shotFeedDelaySec = this.shotFeedDelaySec;
            p.readyVelTolRadS = this.readyVelTolRadS;
            p.readyAccelTolRadS2 = this.readyAccelTolRadS2;
            p.readyDwellSec = this.readyDwellSec;
            return p;
        }
    }

    private static final double TWO_PI = 2.0 * Math.PI;
    private static final double RAD_S_TO_RPM = 60.0 / TWO_PI;
    private static final double MIN_DT_SEC = 0.0005;
    private static final double MAX_DT_SEC = 0.05;
    private static final double MIN_BUS_VOLTAGE = 7.5;
    private static final double MAX_BUS_VOLTAGE = 14.8;
    private static final double IDLE_TARGET_EPS_RAD_S = 1.0;
    private static final double MIN_REV_BRAKE_POWER = 0.005;

    private final Params params;
    private final double radPerTick;
    private final double quantVarRad2;

    // Target state
    private double targetVelRadS = 0.0;
    private double prevTargetVelRadS = 0.0;

    // Unwrapped encoder angle state (immune to 32-bit int wrap)
    private boolean initialized = false;
    private int prevEncoderTicks = 0;
    private double unwrappedPosRad = 0.0;

    // 3-state EKF state: [thetaHat, velHat, distAccelHat] (V_d = kA * distAccelHat)
    private double thetaHatRad = 0.0;
    private double velHatRadS = 0.0;
    private double distAccelHatRadS2 = 0.0;

    // Symmetric 3x3 covariance P stored as 6 primitives (zero allocation)
    private double p00 = 0.05;
    private double p01 = 0.0;
    private double p02 = 0.0;
    private double p11 = 400.0;
    private double p12 = 0.0;
    private double p22 = 4000.0;

    // Zero-allocation delay ring buffer storing actual post-saturation effective voltage
    private static final int DELAY_BUF_CAP = 16;
    private final double[] delayVeff = new double[DELAY_BUF_CAP];
    private final double[] delayDts = new double[DELAY_BUF_CAP];
    private final boolean[] delayCoasting = new boolean[DELAY_BUF_CAP];
    private int delayHead = 0;
    private int delayCount = 0;

    // Predictive bus voltage sag state
    private double vocHatVolts;
    private double lastAdcAgeSec = Double.POSITIVE_INFINITY;
    private double lastPredictedBusVoltage;
    private double lastEstCurrentAmps = 0.0;

    // Adaptive-Q ball-impact (CUSUM + consecutive lag), transient gating & shot-feed pulse state
    private double impactTimerSec = 0.0;
    private double impactCusum = 0.0;
    private int negInnovStreak = 0;
    private int transientGateTicks = 0;
    private double lastDelayedVeff = 0.0;
    private boolean prevTransferOpen = false;
    private double shotBoostDelayTimerSec = 0.0;
    private double shotBoostTimerSec = 0.0;

    // Hysteretic mode machine & readiness gate
    private boolean inHoldMode = false;
    private boolean inBrakeMode = false;
    private double holdEntryBlankTimerSec = 0.0;
    private double readyDwellAccumSec = 0.0;
    private double prevVelHatRadS = 0.0;
    private double estAccelRadS2 = 0.0;

    // Diagnostics
    private Mode mode = Mode.UNINITIALIZED;
    private double lastLeadVelRadS = 0.0;
    private double lastCommandedVoltage = 0.0;
    private double lastAppliedVeff = 0.0;
    private double lastOutputPower = 0.0;
    private double lastNis = 0.0;
    private double lastLqrGain = 0.0;

    public ExtakeController(Params params) {
        this.params = params.copy();
        double tpr = Math.max(1.0, this.params.ticksPerRev);
        this.radPerTick = TWO_PI / tpr;
        this.quantVarRad2 = (radPerTick * radPerTick) / 12.0;
        this.vocHatVolts = this.params.nominalVoltage;
        this.lastPredictedBusVoltage = this.params.nominalVoltage;
    }

    public Params getParams() {
        return params;
    }

    /** Sets desired flywheel angular velocity in encoder ticks/s (0 or negative coasts to stop). */
    public void setTargetVelocityTicksPerSec(double ticksPerSec) {
        setTargetVelocityRadPerSec(ticksPerSec * radPerTick);
    }

    /** Sets desired flywheel angular velocity in RPM (0 or negative coasts to stop). */
    public void setTargetRpm(double rpm) {
        setTargetVelocityRadPerSec(rpm / RAD_S_TO_RPM);
    }

    /** Sets desired flywheel angular velocity in rad/s (<= 1.0 rad/s enters gentle FLOAT coast). */
    public void setTargetVelocityRadPerSec(double velRadPerSec) {
        double sanitized = Double.isFinite(velRadPerSec) ? Math.max(0.0, velRadPerSec) : 0.0;
        if (Math.abs(sanitized - targetVelRadS) > params.holdExitTolRadS) {
            inHoldMode = false;
            readyDwellAccumSec = 0.0;
        }
        prevTargetVelRadS = targetVelRadS;
        targetVelRadS = sanitized;
    }

    /** Resets EKF, delay history, sag estimator, and mode latches (call on OpMode start). */
    public void reset() {
        initialized = false;
        prevEncoderTicks = 0;
        unwrappedPosRad = 0.0;
        thetaHatRad = 0.0;
        velHatRadS = 0.0;
        prevVelHatRadS = 0.0;
        estAccelRadS2 = 0.0;
        distAccelHatRadS2 = 0.0;

        p00 = Math.max(0.02, 4.0 * quantVarRad2);
        p01 = 0.0;
        p02 = 0.0;
        p11 = 400.0;
        p12 = 0.0;
        p22 = 4000.0;

        delayHead = 0;
        delayCount = 0;

        vocHatVolts = params.nominalVoltage;
        lastAdcAgeSec = Double.POSITIVE_INFINITY;
        lastPredictedBusVoltage = params.nominalVoltage;
        lastEstCurrentAmps = 0.0;

        impactTimerSec = 0.0;
        impactCusum = 0.0;
        negInnovStreak = 0;
        transientGateTicks = 0;
        lastDelayedVeff = 0.0;
        prevTransferOpen = false;
        shotBoostDelayTimerSec = 0.0;
        shotBoostTimerSec = 0.0;

        inHoldMode = false;
        inBrakeMode = false;
        holdEntryBlankTimerSec = 0.0;
        readyDwellAccumSec = 0.0;

        mode = Mode.UNINITIALIZED;
        lastLeadVelRadS = 0.0;
        lastCommandedVoltage = 0.0;
        lastAppliedVeff = 0.0;
        lastOutputPower = 0.0;
        lastNis = 0.0;
        lastLqrGain = 0.0;
    }

    /** Convenience overload when auxiliary load current, turret rate, and transfer preview are unused. */
    public double update(int encoderTicks, double busVoltage, double dtSec) {
        return update(encoderTicks, busVoltage, 0.0, 0.0, 0.0, false, dtSec);
    }

    /**
     * Executes one zero-allocation control step and returns motor PWM power {@code u in [-1, +1]}.
     *
     * @param encoderTicks         Raw bulk-cached 32-bit encoder count from {@code motorExtake}.
     * @param busVoltage           Measured/cached Control Hub battery voltage (V).
     * @param adcAgeSec            Seconds since {@code busVoltage} was freshly sampled (0 if fresh).
     * @param otherLoadCurrentAmps Estimated current draw of other subsystems (e.g., turret) in Amps.
     * @param turretVelRadPerSec   Current turret yaw angular velocity (rad/s) for gyro drag FF.
     * @param transferOpen         True if transfer servo is currently feeding a game piece.
     * @param dtSec                Elapsed time since previous update (seconds).
     */
    public double update(
            int encoderTicks,
            double busVoltage,
            double adcAgeSec,
            double otherLoadCurrentAmps,
            double turretVelRadPerSec,
            boolean transferOpen,
            double dtSec
    ) {
        double dt = clamp(dtSec, MIN_DT_SEC, MAX_DT_SEC);
        double otherAmps = (Double.isFinite(otherLoadCurrentAmps) && otherLoadCurrentAmps > 0.0)
                ? otherLoadCurrentAmps : 0.0;
        double absTurretRate = Double.isFinite(turretVelRadPerSec) ? Math.abs(turretVelRadPerSec) : 0.0;

        // --- 1. Unwrap 32-bit encoder ticks & update predictive bus-voltage sag model ---
        if (!initialized) {
            prevEncoderTicks = encoderTicks;
            unwrappedPosRad = encoderTicks * radPerTick;
            thetaHatRad = unwrappedPosRad;
            velHatRadS = 0.0;
            prevVelHatRadS = 0.0;
            estAccelRadS2 = 0.0;
            distAccelHatRadS2 = 0.0;
            vocHatVolts = sanitizeVoltage(busVoltage);
            lastPredictedBusVoltage = vocHatVolts;
            lastAdcAgeSec = adcAgeSec;
            prevTransferOpen = transferOpen;
            initialized = true;
        } else {
            int deltaTicks = encoderTicks - prevEncoderTicks;
            prevEncoderTicks = encoderTicks;
            unwrappedPosRad += deltaTicks * radPerTick;

            updatePredictiveBusVoltage(busVoltage, adcAgeSec, otherAmps);

            // Detect rising edge of transferOpen for delay-aligned shot-impact arming & boost pulse
            boolean transferRising = transferOpen && !prevTransferOpen;
            prevTransferOpen = transferOpen;
            boolean nearTargetForFeed = inHoldMode
                    || Math.abs(targetVelRadS - velHatRadS) <= Math.max(25.0, params.holdExitTolRadS * 1.5);
            boolean fireShotArmNow = false;
            if (transferRising && targetVelRadS > IDLE_TARGET_EPS_RAD_S && nearTargetForFeed) {
                double feedDelay = Math.max(0.0, params.shotFeedDelaySec);
                if (feedDelay <= 1e-4) {
                    fireShotArmNow = true;
                    shotBoostDelayTimerSec = 0.0;
                } else {
                    shotBoostDelayTimerSec = feedDelay;
                }
            } else if (shotBoostDelayTimerSec > 0.0) {
                if (!transferOpen) {
                    // Gate closed before ball reached flywheel -> cancel pending feed boost
                    shotBoostDelayTimerSec = 0.0;
                } else {
                    shotBoostDelayTimerSec -= dt;
                    if (shotBoostDelayTimerSec <= 0.0) {
                        shotBoostDelayTimerSec = 0.0;
                        fireShotArmNow = true;
                    }
                }
            }

            if (fireShotArmNow) {
                impactTimerSec = Math.max(impactTimerSec, params.impactHoldDurationSec);
                if (params.shotFeedBoostVolts > 0.0 && params.shotFeedPulseSec > 0.0) {
                    shotBoostTimerSec = params.shotFeedPulseSec;
                }
            }

            // --- 2. Variable-dt 3-state Position-Fed Adaptive-Q EKF ---
            stepEkf(unwrappedPosRad, dt, absTurretRate, fireShotArmNow);
        }

        // --- 3. Multi-segment Exact-ZOH Smith Predictor over transportDelaySec ---
        double leadVelRadS = predictLeadVelocity(velHatRadS, distAccelHatRadS2, absTurretRate);
        lastLeadVelRadS = leadVelRadS;

        // --- 4. Idle / Stop Gentle FLOAT Coast ---
        double vBus = lastPredictedBusVoltage;
        if (targetVelRadS <= IDLE_TARGET_EPS_RAD_S) {
            inHoldMode = false;
            inBrakeMode = false;
            holdEntryBlankTimerSec = 0.0;
            readyDwellAccumSec = 0.0;
            shotBoostDelayTimerSec = 0.0;
            shotBoostTimerSec = 0.0;
            mode = Mode.IDLE_COAST;

            double vCoast = coastEffectiveVoltage(Math.max(0.0, velHatRadS), params);
            double coastDecel = (velHatRadS > 0.5)
                    ? -(params.coastC0RadS2 + params.coastC1PerSec * velHatRadS
                    + params.coastC2PerRad * velHatRadS * velHatRadS)
                    : 0.0;
            estAccelRadS2 = coastDecel;
            lastCommandedVoltage = vCoast;
            lastOutputPower = 0.0;
            lastAppliedVeff = vCoast;
            lastEstCurrentAmps = 0.0;
            pushDelayHistory(vCoast, true, dt);
            return 0.0;
        }

        // --- 5. Nonlinear Equilibrium Feedforward + Current-Safe Envelope ---
        double kA = Math.max(1e-5, params.kAVoltsPerRadS2);
        double kE = Math.max(1e-5, params.kEVoltsPerRadS);
        double rEff = Math.max(0.1, params.armatureResistanceOhms);

        double turretDragAccel = params.turretDeltaDragPerRadS * absTurretRate;
        double vShotBoost = 0.0;
        if (shotBoostTimerSec > 0.0) {
            vShotBoost = params.shotFeedBoostVolts;
            shotBoostTimerSec = Math.max(0.0, shotBoostTimerSec - dt);
        }

        double vDistHat = kA * distAccelHatRadS2;
        double vEqTarget = steadyStateVoltage(targetVelRadS, params)
                + vDistHat
                + kA * turretDragAccel
                + vShotBoost;

        // Shift effective DCM back-EMF floor downward if persistent negative V_d indicates
        // reduced magnet flux (hot motor) so forward DCM control never hits a false u=0 cliff.
        double vCoastLeadNom = coastEffectiveVoltage(Math.max(0.0, leadVelRadS), params);
        double eShiftLead = clamp(vDistHat, -0.35 * vCoastLeadNom, 0.0);
        double vCoastLead = Math.max(0.0, vCoastLeadNom + eShiftLead);

        double vMaxCurrent = (params.maxAccelCurrentAmps > 0.0)
                ? (vCoastLead + params.maxAccelCurrentAmps * rEff)
                : Double.POSITIVE_INFINITY;
        boolean reverseBrakingEnabled = params.maxBrakeCurrentAmps > 0.0;
        double vMinCurrent = reverseBrakingEnabled
                ? (vCoastLead - params.maxBrakeCurrentAmps * rEff)
                : vCoastLead;

        double vMax = Math.min(vBus, vMaxCurrent);
        double vMin = reverseBrakingEnabled ? Math.max(-vBus, vMinCurrent) : vCoastLead;

        // Local linearized discrete dynamics at leadVelRadS (for deadbeat landing & scalar DARE)
        double omegaLoc = Math.max(0.0, 0.5 * (leadVelRadS + targetVelRadS));
        double alphaLoc = (kE / kA) + params.coastC1PerSec + 2.0 * params.coastC2PerRad * omegaLoc;
        double aK = Math.exp(-alphaLoc * dt);
        double bK = computeQ1(dt, alphaLoc) / kA;

        // --- 6. Hysteretic Dual-Regime Control Law ---
        double errLead = targetVelRadS - leadVelRadS;
        double holdEnter = Math.max(0.5, params.holdEnterTolRadS);
        double holdExit = Math.max(holdEnter * 1.4, params.holdExitTolRadS);
        double brakeEngage = Math.max(holdExit * 0.85, params.brakeEngageTolRadS);
        double brakeRelease = clamp(params.brakeReleaseTolRadS, 0.5, brakeEngage * 0.75);

        // Update active braking latch (only when reverse braking is explicitly enabled on rigid shafts)
        if (!reverseBrakingEnabled) {
            inBrakeMode = false;
        } else if (inBrakeMode) {
            if (-errLead <= brakeRelease) {
                inBrakeMode = false;
            }
        } else if (-errLead > brakeEngage) {
            inBrakeMode = true;
            inHoldMode = false;
        }

        // Update hold latch: during a confirmed/armed ball impact, drop out of soft LQR hold
        // as soon as speed dips > ~25 ticks/s so even light/pre-boosted balls get full u=1.0
        // Pontryagin recovery instead of crawling back on kLqr.
        double ballRecoveryExit = Math.max(holdEnter * 1.6, 5.5);
        if (!inBrakeMode) {
            if (inHoldMode) {
                if (Math.abs(errLead) > holdExit
                        || (impactTimerSec > 0.0 && errLead > ballRecoveryExit)) {
                    inHoldMode = false;
                }
            } else if (Math.abs(errLead) <= holdEnter) {
                inHoldMode = true;
                holdEntryBlankTimerSec = 0.14;
            }
        }

        double kLqr = computeScalarDareGain(aK, bK, params.lqrQe, params.lqrRu);
        lastLqrGain = kLqr;
        double pLand = clamp(params.landingPole, 0.0, 0.45);
        double kDeadbeat = Math.max(0.0, (aK - pLand) / Math.max(1e-9, bK));
        // Belt-safe landing gain: pins u=1.0 for ~98% of transit (Pontryagin speed!) then glides
        // over ~35 ms into HOLD_LQG without a discontinuous torque cliff that excites belt torsion.
        double kLand = Math.min(kDeadbeat, Math.max(4.0 * kLqr, kA / 0.032));

        double vCmd;
        boolean allowActiveBraking = inBrakeMode && reverseBrakingEnabled;

        if (inBrakeMode && reverseBrakingEnabled) {
            // Current-limited Pontryagin active braking with damped 1-tick ZOH landing
            double vRaw = vEqTarget + kDeadbeat * errLead;
            vCmd = clamp(vRaw, vMin, vCoastLead);

            // Prevent VNH5050 minimum reverse-brake step from undershooting target on the final tick
            if (vCmd < vCoastLead && vCmd > params.reverseBrakeDiodeDropVolts) {
                double minReverseVeff = Math.min(vCoastLead, params.reverseBrakeDiodeDropVolts);
                double oneTickDrop = Math.max(0.0, (vCoastLead - minReverseVeff) * bK);
                if (oneTickDrop > (-errLead + brakeRelease)) {
                    // Better to coast this tick and let LQG catch cleanly than slam below target
                    vCmd = vCoastLead;
                    allowActiveBraking = false;
                }
            }
            mode = Mode.BRAKE_DOWN;
        } else if (!inHoldMode && errLead < 0.0) {
            // Unidirectional belt-safe FLOAT coast-down: coast at u=0 until approaching target,
            // then catch smoothly using LQR/soft landing (zero belt shock, zero undershoot!).
            double coastDecel = params.coastC0RadS2
                    + params.coastC1PerSec * Math.max(0.0, leadVelRadS)
                    + params.coastC2PerRad * leadVelRadS * leadVelRadS;
            double oneTickCoastDrop = coastDecel * dt;
            if (-errLead > oneTickCoastDrop + 0.8 * holdEnter) {
                vCmd = vCoastLead; // exact u = 0.0 FLOAT coast
                mode = Mode.COAST_DOWN;
            } else {
                // Smooth catch into HOLD_LQG (bumpless positive feedforward + LQR)
                vCmd = clamp(vEqTarget + kLqr * errLead, vCoastLead, vMax);
                mode = Mode.DEADBEAT_LAND;
            }
        } else if (!inHoldMode && errLead > 0.0) {
            // Time-optimal slew / ball recovery: pinned at V_max until final smooth landing glide
            double guard = Math.max(0.0, params.overshootGuardRadS);
            double landErr = Math.max(0.0, errLead - guard);
            double vRaw = vEqTarget + kLand * landErr;
            vCmd = clamp(vRaw, vCoastLead, vMax);

            if (impactTimerSec > 0.0) {
                mode = Mode.BALL_RECOVERY;
            } else if (vCmd >= vMax - 0.05) {
                mode = Mode.SLEW_UP;
            } else {
                mode = Mode.DEADBEAT_LAND;
            }
        } else {
            // Steady-state LQG hold (exact closed-form Scalar-DARE gain, strictly u >= 0)
            double vRaw = vEqTarget + kLqr * errLead;
            vCmd = clamp(vRaw, vCoastLead, vMax);
            mode = (impactTimerSec > 0.0 && errLead > holdEnter) ? Mode.BALL_RECOVERY : Mode.HOLD_LQG;
        }

        // --- 7. Exact CCM/DCM Actuator Inversion & Post-Saturation Delay Logging ---
        double power = voltageToPowerWithShift(
                vCmd, Math.max(0.0, leadVelRadS), vBus, eShiftLead, allowActiveBraking, params);
        boolean isCoasting = Math.abs(power) < 1e-6;
        double vCoastNowNom = coastEffectiveVoltage(Math.max(0.0, velHatRadS), params);
        double eShiftNow = clamp(vDistHat, -0.35 * vCoastNowNom, 0.0);
        // Nominal-model effective voltage for observer (keeping EKF residual convention consistent
        // while matching true physical power delivery under shifted hot back-EMF)
        double vAppliedShifted = powerToEffectiveVoltageWithShift(
                power, Math.max(0.0, velHatRadS), vBus, eShiftNow, params);
        double vAppliedEff = isCoasting ? vCoastNowNom : vAppliedShifted;

        // Estimate instantaneous armature & battery current for predictive bus-sag tracking
        double vCoastNowEff = Math.max(0.0, vCoastNowNom + eShiftNow);
        double iMotor = isCoasting ? 0.0 : (vAppliedShifted - vCoastNowEff) / rEff;
        lastEstCurrentAmps = Math.abs(power * iMotor);

        // Model-based physical acceleration estimate (immune to 28-CPR finite-difference noise)
        double modelAccel = isCoasting
                ? -(params.coastC0RadS2 + params.coastC1PerSec * Math.max(0.0, velHatRadS)
                + params.coastC2PerRad * velHatRadS * velHatRadS) - distAccelHatRadS2
                : (vAppliedEff - steadyStateVoltage(Math.max(0.0, velHatRadS), params)) / kA
                - distAccelHatRadS2 - turretDragAccel;
        double accelAlpha = clamp(1.0 - Math.exp(-dt / 0.015), 0.15, 0.85);
        estAccelRadS2 += accelAlpha * (modelAccel - estAccelRadS2);

        lastCommandedVoltage = vCmd;
        lastAppliedVeff = vAppliedEff;
        lastOutputPower = power;
        pushDelayHistory(vAppliedEff, isCoasting, dt);

        // --- 8. Update Physics-Based Fire-Readiness Gate ---
        boolean withinReady = Math.abs(targetVelRadS - velHatRadS) <= params.readyVelTolRadS
                && Math.abs(estAccelRadS2) <= params.readyAccelTolRadS2
                && impactTimerSec <= 0.0;
        if (withinReady) {
            readyDwellAccumSec = Math.min(1.0, readyDwellAccumSec + dt);
        } else {
            readyDwellAccumSec = 0.0;
        }

        return power;
    }

    /**
     * Tracks battery open-circuit voltage {@code V_oc} whenever a fresh ADC read arrives, then
     * predicts real-time loaded bus voltage {@code V_bus = V_oc - R_batt * I_total} between reads.
     */
    private void updatePredictiveBusVoltage(double busVoltage, double adcAgeSec, double otherAmps) {
        double vMeas = sanitizeVoltage(busVoltage);
        double rBatt = Math.max(0.0, params.batteryResistanceOhms);
        double totalCurrent = lastEstCurrentAmps + otherAmps;

        boolean freshSample = !Double.isFinite(adcAgeSec)
                || adcAgeSec <= 1e-4
                || adcAgeSec < lastAdcAgeSec;
        if (freshSample) {
            double impliedVoc = clamp(vMeas + rBatt * totalCurrent, MIN_BUS_VOLTAGE, MAX_BUS_VOLTAGE);
            vocHatVolts += 0.35 * (impliedVoc - vocHatVolts);
        }
        lastAdcAgeSec = adcAgeSec;

        if (rBatt > 1e-4 && Double.isFinite(adcAgeSec) && adcAgeSec > 1e-4) {
            lastPredictedBusVoltage = clamp(vocHatVolts - rBatt * totalCurrent, MIN_BUS_VOLTAGE, MAX_BUS_VOLTAGE);
        } else {
            lastPredictedBusVoltage = vMeas;
        }
    }

    /**
     * Exact variable-dt ZOH 3-state EKF prediction & Joseph-form measurement update for:
     *   d(theta)/dt = omega
     *   d(omega)/dt = (V_eff(t - tau) - phi(omega)) / kA - d - turretDrag
     *   d(d)/dt     = w_d
     */
    private void stepEkf(double measPosRad, double dt, double absTurretRate, boolean transferRising) {
        double kA = Math.max(1e-5, params.kAVoltsPerRadS2);
        double kE = Math.max(1e-5, params.kEVoltsPerRadS);

        // Query average delayed effective voltage & coast fraction over [t - tau - dt, t - tau]
        double delay = clamp(params.transportDelaySec, 0.0, 0.025);
        double vDelayed = queryDelayedVeff(dt, delay);
        boolean delayedCoast = isDelayedSegmentCoasting(delay);

        if (Math.abs(vDelayed - lastDelayedVeff) > 2.5) {
            transientGateTicks = 2;
        }
        lastDelayedVeff = vDelayed;

        double wHat = velHatRadS;
        double absW = Math.abs(wHat);
        double turretDragAccel = params.turretDeltaDragPerRadS * absTurretRate;

        // Tangent linearization of dynamics around wHat:
        //   omegaDot = -alpha * omega - d + uAccel
        double alpha;
        double uAccel;
        if (delayedCoast) {
            // Pure FLOAT coast (I == 0): omegaDot = -(c0 + c1*w + c2*w|w|) - d - turretDrag
            // Tangent line: c0 + c1*w + c2*w^2 ~= (c0 - c2*wHat^2) + (c1 + 2*c2*wHat)*w
            double sgnW = (wHat >= 0.0) ? 1.0 : -1.0;
            alpha = params.coastC1PerSec + 2.0 * params.coastC2PerRad * absW;
            double c0Eff = (absW > 0.5)
                    ? (params.coastC0RadS2 * sgnW - params.coastC2PerRad * wHat * absW)
                    : 0.0;
            uAccel = -c0Eff - turretDragAccel;
        } else {
            // Powered CCM/DCM/reverse-plugging:
            //   phi(w) = vBrush*sgn(w) + kE*w + kA*(c0*sgn(w) + c1*w + c2*w|w|)
            double sgnW = (wHat > 0.25) ? 1.0 : ((wHat < -0.25) ? -1.0 : Math.signum(vDelayed));
            alpha = (kE / kA) + params.coastC1PerSec + 2.0 * params.coastC2PerRad * absW;
            double phi0Volts = (params.vBrushVolts + kA * params.coastC0RadS2) * sgnW
                    - kA * params.coastC2PerRad * wHat * absW;
            uAccel = (vDelayed - phi0Volts) / kA - turretDragAccel;
        }

        double e = Math.exp(-alpha * dt);
        double q1 = computeQ1(dt, alpha);
        double q2 = computeQ2(dt, alpha);

        // State prediction: x^- = Phi * x + Gamma * uAccel
        double thetaPred = thetaHatRad + q1 * wHat - q2 * distAccelHatRadS2 + q2 * uAccel;
        double velPred = e * wHat - q1 * distAccelHatRadS2 + q1 * uAccel;
        double distPred = distAccelHatRadS2;

        // If coasting at rest, prevent Coulomb friction tangent from reversing stopped rotor
        if (delayedCoast && wHat >= 0.0 && velPred < 0.0 && Math.abs(wHat) < 5.0) {
            velPred = 0.0;
        }

        // Covariance prediction: P^- = Phi * P * Phi^T + Q(dt)
        boolean inImpact = impactTimerSec > 0.0;
        double impDur = Math.max(0.015, params.impactHoldDurationSec);
        double impFrac = inImpact ? clamp(impactTimerSec / impDur, 0.0, 1.0) : 0.0;
        double qVelRate = params.qVelQuietRadS2PerS
                + impFrac * Math.max(0.0, params.qVelImpactRadS2PerS - params.qVelQuietRadS2PerS);
        double qDistRate = inImpact ? 0.0 : params.qDistQuietRadS4PerS;

        // Compute T = Phi * P
        double t00 = p00 + q1 * p01 - q2 * p02;
        double t01 = p01 + q1 * p11 - q2 * p12;
        double t02 = p02 + q1 * p12 - q2 * p22;

        double t10 = e * p01 - q1 * p02;
        double t11 = e * p11 - q1 * p12;
        double t12 = e * p12 - q1 * p22;

        double t20 = p02;
        double t21 = p12;
        double t22 = p22;

        // Compute P^- = T * Phi^T + Q_discrete
        double qDt = qVelRate * dt;
        double q00 = (qDt * dt * dt) / 3.0;
        double q01 = 0.5 * qDt * dt;
        double q11 = qDt;
        double q22 = qDistRate * dt;

        double pm00 = t00 + q1 * t01 - q2 * t02 + q00;
        double pm01 = e * t01 - q1 * t02 + q01;
        double pm02 = t02;
        double pm11 = e * t11 - q1 * t12 + q11;
        double pm12 = t12;
        double pm22 = t22 + q22;

        // Speed-dependent measurement variance: quantization + bulk-read timestamp jitter + Hall error
        double jitterStd = Math.abs(velPred) * Math.max(0.0, params.bulkTimestampJitterSec);
        double rTheta = quantVarRad2
                + jitterStd * jitterStd
                + params.hallNoiseRad * params.hallNoiseRad;

        double innov = measPosRad - thetaPred;
        double sVar = Math.max(1e-12, pm00 + rTheta);
        double nis = (innov * innov) / sVar;
        lastNis = nis;

        // Unexpected ball-impact detection via one-sided Page CUSUM + consecutive lag streak.
        // Unlike a single-sample chi-square test (which false-triggers every ~2 s on pure 3-sigma
        // Gaussian quantization/USB jitter), requiring >= 2 consecutive negative position lags AND
        // cumulative excess lag (after a 140 ms post-landing settle blanking window) eliminates
        // false triggers on SLEW_UP -> HOLD_LQG DCM transitions while catching real balls in ~15-25 ms!
        if (holdEntryBlankTimerSec > 0.0) {
            holdEntryBlankTimerSec = Math.max(0.0, holdEntryBlankTimerSec - dt);
        }
        double zNorm = innov / Math.sqrt(sVar);
        boolean canDetectImpact = (inHoldMode || mode == Mode.BALL_RECOVERY)
                && !delayedCoast
                && (holdEntryBlankTimerSec <= 0.0)
                && (targetVelRadS > IDLE_TARGET_EPS_RAD_S)
                && (velPred > 50.0)
                && (transientGateTicks == 0);
        if (canDetectImpact) {
            if (innov < -0.35 * radPerTick) {
                negInnovStreak++;
            } else {
                negInnovStreak = 0;
            }
            impactCusum = Math.max(0.0, impactCusum + (-zNorm - 1.35));
        } else {
            negInnovStreak = 0;
            impactCusum = 0.0;
        }

        double cusumThreshold = Math.max(5.0, 0.56 * params.impactNisThreshold);
        boolean negativeImpact = canDetectImpact
                && (negInnovStreak >= 2)
                && (impactCusum >= cusumThreshold);
        if (negativeImpact || transferRising) {
            if (!inImpact) {
                double extraQ = Math.max(0.0, params.qVelImpactRadS2PerS - params.qVelQuietRadS2PerS) * dt;
                pm00 += (extraQ * dt * dt) / 3.0;
                pm01 += 0.5 * extraQ * dt;
                pm11 += extraQ;
                sVar = Math.max(1e-12, pm00 + rTheta);
            }
            impactTimerSec = Math.max(impactTimerSec, impDur);
            impactCusum = 0.0;
            negInnovStreak = 0;
            inImpact = true;
        } else if (impactTimerSec > 0.0) {
            impactTimerSec = Math.max(0.0, impactTimerSec - dt);
        }

        // Kalman gains: freeze disturbance gain K2 during ball impact, hard voltage step transients,
        // coasting, or while slewing outside HOLD_LQG so thermal kA(T) inertia mismatch during
        // spin-up never leaks into persistent steady-state bias d_hat (invariant to kA scale!).
        double expectedAccel = Math.abs(-alpha * wHat + uAccel - distAccelHatRadS2);
        boolean highSlewAccel = !inHoldMode || expectedAccel > 120.0;
        double k0 = pm00 / sVar;
        double k1 = pm01 / sVar;
        double k2 = (inImpact || transientGateTicks > 0 || delayedCoast || highSlewAccel)
                ? 0.0 : (pm02 / sVar);
        if (transientGateTicks > 0) transientGateTicks--;

        // State update
        thetaHatRad = thetaPred + k0 * innov;
        velHatRadS = velPred + k1 * innov;
        distAccelHatRadS2 = distPred + k2 * innov;

        // Bound disturbance estimate to prevent runaway on sensor faults
        double maxDistAccel = (params.maxDisturbanceVoltsFraction * lastPredictedBusVoltage) / kA;
        distAccelHatRadS2 = clamp(distAccelHatRadS2, -maxDistAccel, maxDistAccel);

        // Joseph-form covariance update: P^+ = (I - K*H)*P^-*(I - K*H)^T + K*R*K^T
        // Guaranteed symmetric & PSD even when K2 is explicitly gated to 0.
        double m0 = 1.0 - k0;
        double a00 = m0 * pm00;
        double a01 = m0 * pm01;
        double a02 = m0 * pm02;

        double a10 = pm01 - k1 * pm00;
        double a11 = pm11 - k1 * pm01;
        double a12 = pm12 - k1 * pm02;

        double a20 = pm02 - k2 * pm00;
        double a22 = pm22 - k2 * pm02;

        p00 = Math.max(1e-10, a00 * m0 + rTheta * k0 * k0);
        p01 = -a00 * k1 + a01 + rTheta * k0 * k1;
        p02 = -a00 * k2 + a02 + rTheta * k0 * k2;
        p11 = Math.max(1e-6, -a10 * k1 + a11 + rTheta * k1 * k1);
        p12 = -a10 * k2 + a12 + rTheta * k1 * k2;
        p22 = Math.max(1e-4, -a20 * k2 + a22 + rTheta * k2 * k2);
    }

    /** Multi-segment exact-ZOH Smith Predictor propagating omegaHat across pending delay buffer. */
    private double predictLeadVelocity(double startVelRadS, double distAccel, double absTurretRate) {
        double leadDelay = clamp(params.transportDelaySec, 0.0, 0.025);
        if (leadDelay <= 1e-4 || delayCount == 0) {
            return startVelRadS;
        }

        double kA = Math.max(1e-5, params.kAVoltsPerRadS2);
        double kE = Math.max(1e-5, params.kEVoltsPerRadS);
        double turretDragAccel = params.turretDeltaDragPerRadS * absTurretRate;

        // Determine how many newest buffer segments cover leadDelay
        int countToApply = 0;
        double accum = 0.0;
        for (int k = 0; k < delayCount && accum < leadDelay; k++) {
            int idx = (delayHead - 1 - k + DELAY_BUF_CAP) % DELAY_BUF_CAP;
            accum += delayDts[idx];
            countToApply++;
        }
        double excess = Math.max(0.0, accum - leadDelay);
        double rem = leadDelay;
        double w = startVelRadS;

        for (int k = countToApply - 1; k >= 0 && rem > 1e-6; k--) {
            int idx = (delayHead - 1 - k + DELAY_BUF_CAP) % DELAY_BUF_CAP;
            double segDt = delayDts[idx];
            if (k == countToApply - 1) {
                segDt = Math.max(0.0, segDt - excess);
            }
            segDt = Math.min(segDt, rem);
            if (segDt <= 1e-6) continue;

            double absW = Math.abs(w);
            double segV = delayVeff[idx];
            boolean segCoast = delayCoasting[idx];

            double alpha;
            double uAccel;
            if (segCoast) {
                double sgnW = (w >= 0.0) ? 1.0 : -1.0;
                alpha = params.coastC1PerSec + 2.0 * params.coastC2PerRad * absW;
                double c0Eff = (absW > 0.5)
                        ? (params.coastC0RadS2 * sgnW - params.coastC2PerRad * w * absW)
                        : 0.0;
                uAccel = -c0Eff - turretDragAccel;
            } else {
                double sgnW = (w > 0.25) ? 1.0 : ((w < -0.25) ? -1.0 : Math.signum(segV));
                alpha = (kE / kA) + params.coastC1PerSec + 2.0 * params.coastC2PerRad * absW;
                double phi0 = (params.vBrushVolts + kA * params.coastC0RadS2) * sgnW
                        - kA * params.coastC2PerRad * w * absW;
                uAccel = (segV - phi0) / kA - turretDragAccel;
            }

            double eSeg = Math.exp(-alpha * segDt);
            double q1Seg = computeQ1(segDt, alpha);
            w = eSeg * w + q1Seg * (uAccel - distAccel);
            if (segCoast && w < 0.0 && startVelRadS >= 0.0) {
                w = 0.0;
            }
            rem -= segDt;
        }
        return w;
    }

    private void pushDelayHistory(double vEff, boolean coasting, double dt) {
        delayVeff[delayHead] = vEff;
        delayCoasting[delayHead] = coasting;
        delayDts[delayHead] = dt;
        delayHead = (delayHead + 1) % DELAY_BUF_CAP;
        if (delayCount < DELAY_BUF_CAP) delayCount++;
    }

    private double queryDelayedVeff(double dt, double delay) {
        if (delayCount == 0) return coastEffectiveVoltage(Math.max(0.0, velHatRadS), params);
        if (delay <= 1e-5) {
            int latest = (delayHead - 1 + DELAY_BUF_CAP) % DELAY_BUF_CAP;
            return delayVeff[latest];
        }

        double ageLo = delay;
        double ageHi = delay + dt;
        double ageCursor = 0.0;
        double vIntegral = 0.0;
        double covered = 0.0;

        for (int k = 0; k < delayCount; k++) {
            int idx = (delayHead - 1 - k + DELAY_BUF_CAP) % DELAY_BUF_CAP;
            double segDt = delayDts[idx];
            double segStart = ageCursor;
            double segEnd = ageCursor + segDt;
            double overlap = Math.min(segEnd, ageHi) - Math.max(segStart, ageLo);
            if (overlap > 0.0) {
                vIntegral += delayVeff[idx] * overlap;
                covered += overlap;
            }
            ageCursor = segEnd;
            if (ageCursor >= ageHi) break;
        }
        if (covered < dt) {
            vIntegral += coastEffectiveVoltage(Math.max(0.0, velHatRadS), params) * (dt - covered);
        }
        return (dt > 1e-9) ? (vIntegral / dt) : 0.0;
    }

    private boolean isDelayedSegmentCoasting(double delay) {
        if (delayCount == 0) return true;
        double ageCursor = 0.0;
        for (int k = 0; k < delayCount; k++) {
            int idx = (delayHead - 1 - k + DELAY_BUF_CAP) % DELAY_BUF_CAP;
            ageCursor += delayDts[idx];
            if (ageCursor >= delay) {
                return delayCoasting[idx];
            }
        }
        return true;
    }

    // =========================================================================
    // Static Physics, CCM/DCM Actuator & Optimal Control Math (Unit-Testable)
    // =========================================================================

    /** Effective electrical opposing voltage at pure FLOAT coast (I == 0): E_b + V_brush. */
    public static double coastEffectiveVoltage(double omegaRadS, Params p) {
        if (omegaRadS <= 0.0) return 0.0;
        return p.kEVoltsPerRadS * omegaRadS + p.vBrushVolts;
    }

    /** Exact steady-state CCM-equivalent voltage needed to hold {@code omegaRadS > 0}. */
    public static double steadyStateVoltage(double omegaRadS, Params p) {
        if (omegaRadS <= 0.0) return 0.0;
        double dragAccel = p.coastC0RadS2
                + p.coastC1PerSec * omegaRadS
                + p.coastC2PerRad * omegaRadS * omegaRadS;
        return p.vBrushVolts + p.kEVoltsPerRadS * omegaRadS + p.kAVoltsPerRadS2 * dragAccel;
    }

    /**
     * Exact {@code C^0}-continuous volt-second-balanced forward actuator map {@code u -> V_eff}.
     *
     * <ul>
     *   <li>{@code u == 0}: exact FLOAT coast ({@code I == 0 -> V_eff = E_b + V_brush}).</li>
     *   <li>{@code u > 0}: exact slow-decay or fast-decay CCM/DCM transition (or linear CCM when
     *       {@code dcmGamma <= 0}).</li>
     *   <li>{@code u < 0} while {@code omegaRadS > 0}: reverse plugging CCM law
     *       {@code V_eff = u * V_bus + (1 + u) * V_D_rev}.</li>
     * </ul>
     */
    public static double powerToEffectiveVoltage(double power, double omegaRadS, double vBus, Params p) {
        return powerToEffectiveVoltageWithShift(power, omegaRadS, vBus, 0.0, p);
    }

    private static double powerToEffectiveVoltageWithShift(
            double power, double omegaRadS, double vBus, double eShiftVolts, Params p
    ) {
        double u = clamp(power, -1.0, 1.0);
        double w = Math.max(0.0, omegaRadS);
        double vB = Math.max(MIN_BUS_VOLTAGE, vBus);
        double eElec = Math.max(0.0, coastEffectiveVoltage(w, p) + eShiftVolts);

        if (Math.abs(u) < 1e-9) {
            return eElec;
        }

        if (u > 0.0) {
            // Pure linear CCM mode when dcmGamma <= 0
            if (p.dcmGamma <= 0.0 || p.dcmGamma >= 1e4) {
                return u * vB;
            }
            if (vB <= eElec + 1e-6) {
                // Bus voltage below back-EMF: asynchronous diode blocks reverse flow -> coast
                return eElec;
            }

            double vD = Math.max(0.0, p.diodeDropVolts);
            double vOff = p.dcmFastDecay ? (vB + eElec + 2.0 * vD) : (eElec + vD);
            double vSum = p.dcmFastDecay ? (2.0 * (vB + vD)) : (vB + vD);

            double gammaU = p.dcmGamma * u;
            double icRa = (gammaU / (1.0 + gammaU)) * (vB - eElec);
            double dCond = u * vSum / Math.max(1e-6, vOff + icRa);

            if (dCond >= 1.0) {
                // Continuous Conduction Mode (CCM)
                return eElec + u * vSum - vOff;
            }
            // Discontinuous Conduction Mode (DCM)
            return eElec + dCond * icRa;
        }

        // Reverse plugging (u < 0 while w >= 0): continuous conduction aided by back-EMF
        if (p.dcmGamma <= 0.0 || p.dcmGamma >= 1e4) {
            return u * vB;
        }
        double vDRev = Math.max(0.0, p.reverseBrakeDiodeDropVolts);
        double vRev = u * vB + (1.0 + u) * vDRev;
        return Math.min(eElec, vRev);
    }

    /**
     * Exact closed-form inverse actuator map {@code V_cmd -> u in [-1, +1]}.
     * Uses one {@code Math.sqrt} in DCM and guarantees exact inverse consistency with
     * {@link #powerToEffectiveVoltage}.
     */
    public static double voltageToPower(
            double vCmd, double omegaRadS, double vBus, boolean allowReverseBrake, Params p
    ) {
        return voltageToPowerWithShift(vCmd, omegaRadS, vBus, 0.0, allowReverseBrake, p);
    }

    private static double voltageToPowerWithShift(
            double vCmd, double omegaRadS, double vBus, double eShiftVolts,
            boolean allowReverseBrake, Params p
    ) {
        double w = Math.max(0.0, omegaRadS);
        double vB = Math.max(MIN_BUS_VOLTAGE, vBus);
        double eElec = Math.max(0.0, coastEffectiveVoltage(w, p) + eShiftVolts);

        if (p.dcmGamma <= 0.0 || p.dcmGamma >= 1e4) {
            if (!allowReverseBrake && vCmd <= eElec) {
                return 0.0;
            }
            return clamp(vCmd / vB, -1.0, 1.0);
        }

        // Coast or braking region (vCmd <= eElec)
        if (vCmd <= eElec + 1e-6) {
            if (!allowReverseBrake || w <= 1.0) {
                return 0.0;
            }
            double vDRev = Math.max(0.0, p.reverseBrakeDiodeDropVolts);
            if (vCmd >= vDRev) {
                // Inside forbidden band (vDRev, eElec): minimum reverse brake duty
                return -MIN_REV_BRAKE_POWER;
            }
            double uRev = (vCmd - vDRev) / Math.max(1e-6, vB + vDRev);
            return clamp(uRev, -1.0, -MIN_REV_BRAKE_POWER);
        }

        // Forward drive region (vCmd > eElec)
        if (vCmd >= vB - 1e-6 || vB <= eElec + 1e-6) {
            return 1.0;
        }

        double vD = Math.max(0.0, p.diodeDropVolts);
        double vOff = p.dcmFastDecay ? (vB + eElec + 2.0 * vD) : (eElec + vD);
        double vSum = p.dcmFastDecay ? (2.0 * (vB + vD)) : (vB + vD);
        double deltaV = vCmd - eElec;

        // Test CCM boundary first
        double uCcm = clamp((deltaV + vOff) / Math.max(1e-6, vSum), 0.0, 1.0);
        double gammaUCcm = p.dcmGamma * uCcm;
        double icRaBoundary = (gammaUCcm / (1.0 + gammaUCcm)) * (vB - eElec);
        if (deltaV >= icRaBoundary - 1e-9) {
            return uCcm;
        }

        // Exact closed-form positive root of the volt-second-balanced DCM quadratic
        double vDiff = Math.max(1e-6, vB - eElec);
        double disc = deltaV * deltaV + (4.0 * deltaV / p.dcmGamma) * (vDiff * vOff / vSum);
        double uDcm = (deltaV + Math.sqrt(Math.max(0.0, disc))) / (2.0 * vDiff);
        return clamp(uDcm, 0.0, 1.0);
    }

    /**
     * Exact closed-form solution of the scalar Discrete Algebraic Riccati Equation for
     * {@code e_{k+1} = a * e_k - b * dV_k} minimizing {@code sum(qE * e_k^2 + rU * dV_k^2)}.
     */
    public static double computeScalarDareGain(double a, double b, double qE, double rU) {
        if (b <= 1e-12 || qE <= 0.0) return 0.0;
        if (rU <= 1e-12) return a / b;

        double b2 = b * b;
        double term = qE * b2 - rU * (1.0 - a * a);
        double disc = term * term + 4.0 * qE * rU * b2;
        double p = (term + Math.sqrt(Math.max(0.0, disc))) / (2.0 * b2);
        return (a * b * p) / (rU + b2 * p);
    }

    /**
     * Exact Pontryagin minimum spin-up time {@code T*(omega0 -> omegaTarget)} via Simpson
     * quadrature of {@code kA / (V_max(omega) - V_ss(omega))}, including {@code transportDelaySec}.
     */
    public static double computePontryaginMinSpinUpSec(
            double omega0RadS, double omegaTargetRadS, double vBus, Params p
    ) {
        if (omegaTargetRadS <= omega0RadS + 1e-6) return 0.0;
        double kA = Math.max(1e-5, p.kAVoltsPerRadS2);
        double rEff = Math.max(0.1, p.armatureResistanceOhms);
        int steps = 64; // even for Simpson's rule
        double h = (omegaTargetRadS - omega0RadS) / steps;
        double sum = 0.0;

        for (int i = 0; i <= steps; i++) {
            double w = omega0RadS + i * h;
            double vCoast = coastEffectiveVoltage(Math.max(0.0, w), p);
            double vMax = (p.maxAccelCurrentAmps > 0.0)
                    ? Math.min(vBus, vCoast + p.maxAccelCurrentAmps * rEff)
                    : vBus;
            double netV = vMax - steadyStateVoltage(w, p);
            if (netV <= 0.05) {
                return Double.POSITIVE_INFINITY; // target unreachable at this vBus
            }
            double weight = (i == 0 || i == steps) ? 1.0 : ((i % 2 == 1) ? 4.0 : 2.0);
            sum += weight * (kA / netV);
        }
        return Math.max(0.0, p.transportDelaySec) + (h / 3.0) * sum;
    }

    /**
     * Exact physical minimum step-down time {@code T*(omega0 -> omegaTarget)}: returns exact
     * {@code FLOAT} coast-down time when {@code maxBrakeCurrentAmps <= 0.0}, or current-capped
     * active-braking time otherwise.
     */
    public static double computePontryaginMinStepDownSec(
            double omega0RadS, double omegaTargetRadS, double vBus, Params p
    ) {
        if (omegaTargetRadS >= omega0RadS - 1e-6) return 0.0;
        if (p.maxBrakeCurrentAmps <= 0.0) {
            return computeCoastDownSec(omega0RadS, omegaTargetRadS, p);
        }
        double kA = Math.max(1e-5, p.kAVoltsPerRadS2);
        double rEff = Math.max(0.1, p.armatureResistanceOhms);
        int steps = 64;
        double h = (omega0RadS - omegaTargetRadS) / steps;
        double sum = 0.0;

        for (int i = 0; i <= steps; i++) {
            double w = omegaTargetRadS + i * h;
            double vCoast = coastEffectiveVoltage(Math.max(0.0, w), p);
            double vMin = Math.max(-vBus, vCoast - p.maxBrakeCurrentAmps * rEff);
            double netBrakeV = steadyStateVoltage(w, p) - vMin;
            if (netBrakeV <= 0.05) {
                return Double.POSITIVE_INFINITY;
            }
            double weight = (i == 0 || i == steps) ? 1.0 : ((i % 2 == 1) ? 4.0 : 2.0);
            sum += weight * (kA / netBrakeV);
        }
        return Math.max(0.0, p.transportDelaySec) + (h / 3.0) * sum;
    }

    /** Exact electrical-free FLOAT coast-down time {@code int(dw / (c0 + c1*w + c2*w^2))}. */
    public static double computeCoastDownSec(double omega0RadS, double omegaTargetRadS, Params p) {
        if (omegaTargetRadS >= omega0RadS - 1e-6) return 0.0;
        int steps = 64;
        double h = (omega0RadS - omegaTargetRadS) / steps;
        double sum = 0.0;
        for (int i = 0; i <= steps; i++) {
            double w = Math.max(0.0, omegaTargetRadS + i * h);
            double drag = p.coastC0RadS2 + p.coastC1PerSec * w + p.coastC2PerRad * w * w;
            if (drag <= 1e-3) return Double.POSITIVE_INFINITY;
            double weight = (i == 0 || i == steps) ? 1.0 : ((i % 2 == 1) ? 4.0 : 2.0);
            sum += weight * (1.0 / drag);
        }
        return Math.max(0.0, p.transportDelaySec) + (h / 3.0) * sum;
    }

    /**
     * Exact maximum physically reachable angular velocity (rad/s) at full duty {@code u = 1.0}
     * and bus voltage {@code vBus}, solving {@code steadyStateVoltage(w) == vBus}.
     */
    public static double estimateMaxSpeedRadPerSec(double vBus, Params p) {
        double vAvail = vBus - p.vBrushVolts - p.kAVoltsPerRadS2 * p.coastC0RadS2;
        if (vAvail <= 0.0) return 0.0;
        double b = p.kEVoltsPerRadS + p.kAVoltsPerRadS2 * p.coastC1PerSec;
        double a = p.kAVoltsPerRadS2 * p.coastC2PerRad;
        if (a <= 1e-10) {
            return vAvail / Math.max(1e-6, b);
        }
        return (-b + Math.sqrt(b * b + 4.0 * a * vAvail)) / (2.0 * a);
    }

    /** Numerically accurate {@code q1 = (1 - exp(-alpha * dt)) / alpha} for all {@code alpha >= 0}. */
    public static double computeQ1(double dt, double alpha) {
        double ah = alpha * dt;
        if (ah > 1e-3) {
            return -Math.expm1(-ah) / alpha;
        }
        return dt * (1.0 - 0.5 * ah + (ah * ah) / 6.0 - (ah * ah * ah) / 24.0);
    }

    /** Numerically accurate {@code q2 = (alpha * dt - 1 + exp(-alpha * dt)) / alpha^2}. */
    public static double computeQ2(double dt, double alpha) {
        double ah = alpha * dt;
        if (ah > 1e-2) {
            return (ah + Math.expm1(-ah)) / (alpha * alpha);
        }
        return 0.5 * dt * dt * (1.0 - ah / 3.0 + (ah * ah) / 12.0 - (ah * ah * ah) / 60.0);
    }

    private double sanitizeVoltage(double v) {
        if (!Double.isFinite(v) || v < 4.0) return params.nominalVoltage;
        return clamp(v, MIN_BUS_VOLTAGE, MAX_BUS_VOLTAGE);
    }

    private static double clamp(double val, double min, double max) {
        return Math.max(min, Math.min(max, val));
    }

    // =========================================================================
    // Diagnostics & Telemetry Getters
    // =========================================================================

    public double getTargetVelocityRadPerSec() {
        return targetVelRadS;
    }

    public double getTargetVelocityTicksPerSec() {
        return targetVelRadS / radPerTick;
    }

    public double getTargetRpm() {
        return targetVelRadS * RAD_S_TO_RPM;
    }

    public double getEstimatedVelocityRadPerSec() {
        return velHatRadS;
    }

    public double getEstimatedVelocityTicksPerSec() {
        return velHatRadS / radPerTick;
    }

    public double getEstimatedRpm() {
        return velHatRadS * RAD_S_TO_RPM;
    }

    public double getLeadVelocityRadPerSec() {
        return lastLeadVelRadS;
    }

    public double getEstimatedAccelRadPerSec2() {
        return estAccelRadS2;
    }

    public double getErrorRadPerSec() {
        return targetVelRadS - velHatRadS;
    }

    public double getErrorTicksPerSec() {
        return (targetVelRadS - velHatRadS) / radPerTick;
    }

    public double getEstimatedDisturbanceVolts() {
        return params.kAVoltsPerRadS2 * distAccelHatRadS2;
    }

    public double getEstimatedVelocityStdRadPerSec() {
        return Math.sqrt(Math.max(0.0, p11));
    }

    public double getEstimatedCurrentAmps() {
        return lastEstCurrentAmps;
    }

    public double getPredictedBusVoltage() {
        return lastPredictedBusVoltage;
    }

    public double getLastCommandedVoltage() {
        return lastCommandedVoltage;
    }

    public double getLastAppliedEffectiveVoltage() {
        return lastAppliedVeff;
    }

    public double getLastOutputPower() {
        return lastOutputPower;
    }

    public double getLastNis() {
        return lastNis;
    }

    public double getLastLqrGain() {
        return lastLqrGain;
    }

    public Mode getMode() {
        return mode;
    }

    public boolean isBallImpactActive() {
        return impactTimerSec > 0.0;
    }

    public boolean isAtTarget() {
        return initialized
                && targetVelRadS > IDLE_TARGET_EPS_RAD_S
                && readyDwellAccumSec >= params.readyDwellSec;
    }

    public boolean isAtTarget(double tolTicksPerSec) {
        return initialized
                && targetVelRadS > IDLE_TARGET_EPS_RAD_S
                && Math.abs(getErrorTicksPerSec()) <= tolTicksPerSec
                && Math.abs(estAccelRadS2) <= params.readyAccelTolRadS2
                && impactTimerSec <= 0.0;
    }
}
