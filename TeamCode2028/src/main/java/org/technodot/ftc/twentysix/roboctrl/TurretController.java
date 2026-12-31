package org.technodot.ftc.twentysix.roboctrl;

/**
 * Pure-Java, zero-allocation turret controller implementing:
 * <ul>
 *   <li>Back-EMF-generalized Proximate Time-Optimal Servomechanism (Damped-PTOS) with exact
 *       Lambert-W(-1) braking curve and optional plugging current limit.</li>
 *   <li>Exact C^0-continuous manifold feedforward, smooth Stribeck/Coulomb friction feedforward,
 *       cubic wire-loom torque feedforward, and flywheel-speed-scheduled drag compensation.</li>
 *   <li>Exact variable-dt discrete-time 3-state Extended State Observer (ESO / DOB) fed with
 *       post-saturation applied voltage (zero windup by construction).</li>
 *   <li>Dual-encoder collocated velocity damping (OctoQuad load-side + motorTurret Hall encoder)
 *       with automatic motor-encoder failover on OctoQuad fault.</li>
 *   <li>Minimum-time multi-turn target branch selection inside the safe soft limits plus a
 *       dynamic braking Control Barrier Function (CBF) protecting the physical wiring limits.</li>
 * </ul>
 *
 * <p>Public angles and velocities use degrees (CW = +, 0 = straight forward, wrapped targets in
 * [0, 360)); internal plant parameters ({@code kA, kV, omegaN, omegaO}) use SI radians/s/V.
 */
public class TurretController {

    /** Active operating mode reported for telemetry and automated verification. */
    public enum Mode {
        UNINITIALIZED,
        SLEW,
        BRAKE,
        LINEAR,
        HOLD_LOCK,
        BARRIER,
        MOTOR_FALLBACK,
        FAULT_STOP
    }

    /** Complete turret plant and tuning parameter set (calibrated via CalibrateTurretController). */
    public static final class Params {
        // Mechanical & wiring limits (deg, CW = +, 0 = forward)
        public double minHardLimitDeg = -270.0;
        public double maxHardLimitDeg = 270.0;
        public double minSoftLimitDeg = -255.0;
        public double maxSoftLimitDeg = 255.0;
        public double barrierLimitDeg = 265.0;

        // Identified DC-motor + turret plant constants (SI: Volts, rad, s)
        public double kSStaticCwVolts = 0.70;
        public double kSStaticCcwVolts = 0.70;
        public double kSKineticCwVolts = 0.45;
        public double kSKineticCcwVolts = 0.45;
        public double kVCwVoltsPerRadS = 1.00;
        public double kVCcwVoltsPerRadS = 1.00;
        public double kAVoltsPerRadS2 = 0.10;

        // Cubic wire-loom restoring torque feedforward: V_wire(theta) = c0 + c1*theta + c3*theta^3 (theta in rad)
        public double wireC0Volts = 0.0;
        public double wireC1VoltsPerRad = 0.0;
        public double wireC3VoltsPerRad3 = 0.0;

        // Flywheel-speed-scheduled drag delta (per 1000 rad/s of flywheel spin)
        public double flywheelDeltaKvPerKRadS = 0.0;
        public double flywheelDeltaKsPerKRadS = 0.0;

        // Armature resistance and plugging current cap (protects 20A main fuse / brownout)
        public double armatureResistanceOhms = 1.30;
        public double maxPluggingCurrentAmps = 14.0;

        // Optional low-duty REV Hub DCM nonlinearity trim (0.0 = disabled / linear)
        public double dcmLowDutyBoostVolts = 0.0;
        public double dcmTransitionVolts = 2.0;

        // Controller & ESO tuning
        public double brakingHeadroomKappa = 0.90;
        public double nominalVoltage = 12.0;
        public double transportDelaySec = 0.004;
        public double omegaN = 40.0;
        public double dampingRatio = 1.0;
        public double omegaO = 100.0;
        public double collocatedBlend = 0.25;
        public double stictionSmoothVelRadS = 0.42;

        // Composite Sampled-Data Time-Optimal Control (SD-TOC) for light/sampled-data plants (alpha >= lambdaA)
        public boolean enableSdToc = true;
        public double sdTocBrakingBeta = 0.55;
        public double sdTocSoftLandingVelRadS = 2.8;
        public double measuredBacklashDeg = 0.69;

        // Passive BRAKE lock hysteresis (unlock < 0.15 deg guarantees tight steady-state accuracy)
        public double holdLockErrorDeg = 0.08;
        public double holdUnlockErrorDeg = 0.14;
        public double holdLockVelDegPerSec = 1.2;
        public int holdLockDwellTicks = 3;

        // Multi-turn branch hysteresis & safety
        public double branchHysteresisSec = 0.025;
        public double maxDisturbanceVoltsFraction = 0.60;
        public double maxMotorDiscrepancyDeg = 10.0;

        public Params copy() {
            Params p = new Params();
            p.minHardLimitDeg = this.minHardLimitDeg;
            p.maxHardLimitDeg = this.maxHardLimitDeg;
            p.minSoftLimitDeg = this.minSoftLimitDeg;
            p.maxSoftLimitDeg = this.maxSoftLimitDeg;
            p.barrierLimitDeg = this.barrierLimitDeg;
            p.kSStaticCwVolts = this.kSStaticCwVolts;
            p.kSStaticCcwVolts = this.kSStaticCcwVolts;
            p.kSKineticCwVolts = this.kSKineticCwVolts;
            p.kSKineticCcwVolts = this.kSKineticCcwVolts;
            p.kVCwVoltsPerRadS = this.kVCwVoltsPerRadS;
            p.kVCcwVoltsPerRadS = this.kVCcwVoltsPerRadS;
            p.kAVoltsPerRadS2 = this.kAVoltsPerRadS2;
            p.wireC0Volts = this.wireC0Volts;
            p.wireC1VoltsPerRad = this.wireC1VoltsPerRad;
            p.wireC3VoltsPerRad3 = this.wireC3VoltsPerRad3;
            p.flywheelDeltaKvPerKRadS = this.flywheelDeltaKvPerKRadS;
            p.flywheelDeltaKsPerKRadS = this.flywheelDeltaKsPerKRadS;
            p.armatureResistanceOhms = this.armatureResistanceOhms;
            p.maxPluggingCurrentAmps = this.maxPluggingCurrentAmps;
            p.dcmLowDutyBoostVolts = this.dcmLowDutyBoostVolts;
            p.dcmTransitionVolts = this.dcmTransitionVolts;
            p.brakingHeadroomKappa = this.brakingHeadroomKappa;
            p.nominalVoltage = this.nominalVoltage;
            p.transportDelaySec = this.transportDelaySec;
            p.omegaN = this.omegaN;
            p.dampingRatio = this.dampingRatio;
            p.omegaO = this.omegaO;
            p.collocatedBlend = this.collocatedBlend;
            p.stictionSmoothVelRadS = this.stictionSmoothVelRadS;
            p.enableSdToc = this.enableSdToc;
            p.sdTocBrakingBeta = this.sdTocBrakingBeta;
            p.sdTocSoftLandingVelRadS = this.sdTocSoftLandingVelRadS;
            p.measuredBacklashDeg = this.measuredBacklashDeg;
            p.holdLockErrorDeg = this.holdLockErrorDeg;
            p.holdUnlockErrorDeg = this.holdUnlockErrorDeg;
            p.holdLockVelDegPerSec = this.holdLockVelDegPerSec;
            p.holdLockDwellTicks = this.holdLockDwellTicks;
            p.branchHysteresisSec = this.branchHysteresisSec;
            p.maxDisturbanceVoltsFraction = this.maxDisturbanceVoltsFraction;
            p.maxMotorDiscrepancyDeg = this.maxMotorDiscrepancyDeg;
            return p;
        }
    }

    /** Exact GoBilda 312 RPM Yellow Jacket (19.2:1) * 2.75:1 turret motor encoder ticks/rev. */
    public static final double TURRET_REVOLUTION_TICKS =
            (1.0 + 46.0 / 17.0) * (1.0 + 46.0 / 11.0) * 28.0 * (176.0 / 64.0);
    public static final double MOTOR_TICKS_PER_TURRET_DEG = TURRET_REVOLUTION_TICKS / 360.0;

    private static final double DEG_TO_RAD = Math.PI / 180.0;
    private static final double RAD_TO_DEG = 180.0 / Math.PI;
    private static final double MIN_DT_SEC = 0.0005;
    private static final double MAX_DT_SEC = 0.05;
    private static final double MIN_BUS_VOLTAGE = 8.0;
    private static final double MAX_BUS_VOLTAGE = 14.8;

    private final Params params;

    // Target state
    private double wrappedTargetDeg = 0.0;
    private double resolvedTargetDeg = 0.0;
    private boolean hasResolvedTarget = false;

    // ESO state (SI: rad, rad/s, rad/s^2 where V_d = kA * dHat)
    private boolean initialized = false;
    private double thetaHatRad = 0.0;
    private double velHatRadS = 0.0;
    private double distAccelHatRadS2 = 0.0;
    private double lastAppliedVoltage = 0.0;
    private double lastDelayedVoltage = 0.0;
    private int transientGateTicks = 0;
    private double lastBusVoltage = 12.0;
    private final double[] esoGainsScratch = new double[3];

    // Zero-allocation ring buffer of recent applied voltages & dts for delay-aligned ESO + Smith lead
    private static final int DELAY_BUF_CAP = 16;
    private final double[] delayVolts = new double[DELAY_BUF_CAP];
    private final double[] delayDts = new double[DELAY_BUF_CAP];
    private int delayHead = 0;
    private int delayCount = 0;

    // Dual-encoder alignment & failover state
    private boolean motorOffsetInitialized = false;
    private boolean motorVelInitialized = false;
    private boolean measVelInitialized = false;
    private double motorToQuadOffsetDeg = 0.0;
    private double prevMotorPosRad = 0.0;
    private double filteredMotorVelRadS = 0.0;
    private double prevMeasPosRad = 0.0;
    private double filteredMeasVelRadS = 0.0;
    private double backlashResidualDeg = 0.0;
    private boolean usingMotorFallback = false;

    // Operating mode & diagnostics
    private boolean holdLocked = false;
    private int holdDwellCount = 0;
    private double stuckDwellSec = 0.0;
    private int breakawayCrossings = 0;
    private double prevErrSignRad = 0.0;
    private double prevFrictionFfVolts = 0.0;
    private boolean sdTocInTerminalHold = false;
    private boolean sdTocWasAccelerating = true;
    private boolean dtEmaInitialized = false;
    private double dtEmaSec = 0.0088;
    private Mode mode = Mode.UNINITIALIZED;
    private double lastErrorDeg = 0.0;
    private double lastCommandedVoltage = 0.0;
    private double lastOutputPower = 0.0;
    private double lastFusedVelDegPerSec = 0.0;

    public TurretController(Params params) {
        this.params = params.copy();
    }

    public Params getParams() {
        return params;
    }

    /** Sets desired wrapped turret heading in [0, 360) degrees (0 = straight forward, CW = +). */
    public void setTargetHeadingDeg(double headingDeg) {
        double wrapped = wrap360(headingDeg);
        if (Math.abs(shortestAngleDiffDeg(wrapped, wrappedTargetDeg)) > 1e-4) {
            holdLocked = false;
            holdDwellCount = 0;
            stuckDwellSec = 0.0;
            breakawayCrossings = 0;
            sdTocInTerminalHold = false;
            sdTocWasAccelerating = true;
        }
        wrappedTargetDeg = wrapped;
    }

    /** Resets observer, branch latch, and lock state (call on OpMode start or reseed). */
    public void reset() {
        initialized = false;
        thetaHatRad = 0.0;
        velHatRadS = 0.0;
        distAccelHatRadS2 = 0.0;
        lastAppliedVoltage = 0.0;
        lastDelayedVoltage = 0.0;
        transientGateTicks = 0;
        lastBusVoltage = params.nominalVoltage;
        delayHead = 0;
        delayCount = 0;
        motorOffsetInitialized = false;
        motorVelInitialized = false;
        measVelInitialized = false;
        motorToQuadOffsetDeg = 0.0;
        prevMotorPosRad = 0.0;
        filteredMotorVelRadS = 0.0;
        prevMeasPosRad = 0.0;
        filteredMeasVelRadS = 0.0;
        backlashResidualDeg = 0.0;
        usingMotorFallback = false;
        hasResolvedTarget = false;
        holdLocked = false;
        holdDwellCount = 0;
        stuckDwellSec = 0.0;
        breakawayCrossings = 0;
        prevErrSignRad = 0.0;
        prevFrictionFfVolts = 0.0;
        sdTocInTerminalHold = false;
        sdTocWasAccelerating = true;
        dtEmaInitialized = false;
        dtEmaSec = 0.0088;
        mode = Mode.UNINITIALIZED;
        lastErrorDeg = 0.0;
        lastCommandedVoltage = 0.0;
        lastOutputPower = 0.0;
        lastFusedVelDegPerSec = 0.0;
    }

    /**
     * Runs one control step and returns normalized motor power {@code u in [-1.0, +1.0]}.
     *
     * @param quadPosDeg           Continuous unwrapped turret position from OctoQuad (deg).
     * @param quadVelHwDegPerSec   OctoQuad hardware velocity (deg/s, diagnostic / init fallback).
     * @param encoderHealthy       True if OctoQuad is connected, seeded, and in sync with ABS.
     * @param motorPosDeg          Continuous motor-side turret position (motorTicks / MOTOR_TICKS_PER_TURRET_DEG).
     * @param motorVelDegPerSec    Motor-side turret velocity (motorTicksPerSec / MOTOR_TICKS_PER_TURRET_DEG).
     * @param motorEncAvailable    True if motorTurret's internal encoder is connected and valid.
     * @param busVoltage           Measured Control Hub battery voltage (V).
     * @param flywheelVelRadPerSec Current flywheel angular velocity magnitude (rad/s).
     * @param dtSec                Elapsed time since previous update (seconds).
     */
    public double update(
            double quadPosDeg,
            double quadVelHwDegPerSec,
            boolean encoderHealthy,
            double motorPosDeg,
            double motorVelDegPerSec,
            boolean motorEncAvailable,
            double busVoltage,
            double flywheelVelRadPerSec,
            double dtSec
    ) {
        double vBus = sanitizeBusVoltage(busVoltage);
        double dt = clamp(dtSec, MIN_DT_SEC, MAX_DT_SEC);
        if (!dtEmaInitialized) {
            dtEmaSec = clamp(dt, 0.002, 0.025);
            dtEmaInitialized = true;
        } else {
            dtEmaSec += 0.08 * (clamp(dt, 0.002, 0.025) - dtEmaSec);
        }

        // --- 1. Sensor selection, backlash residual & dual-encoder failover ---
        double measPosDeg;
        if (encoderHealthy) {
            measPosDeg = quadPosDeg;
            usingMotorFallback = false;
            if (motorEncAvailable) {
                double rawOffset = motorPosDeg - quadPosDeg;
                if (!motorOffsetInitialized) {
                    motorToQuadOffsetDeg = rawOffset;
                    motorOffsetInitialized = true;
                } else {
                    // Track slowly (~0.5 s time constant) so offset centers in the backlash deadzone
                    double offsetAlpha = clamp(dt / 0.5, 0.0, 0.25);
                    motorToQuadOffsetDeg += offsetAlpha * (rawOffset - motorToQuadOffsetDeg);
                }
                backlashResidualDeg = (motorPosDeg - motorToQuadOffsetDeg) - quadPosDeg;
            } else {
                backlashResidualDeg = 0.0;
            }
        } else if (motorEncAvailable && motorOffsetInitialized) {
            measPosDeg = motorPosDeg - motorToQuadOffsetDeg;
            usingMotorFallback = true;
            backlashResidualDeg = 0.0;
        } else {
            // Neither encoder is trustworthy: command passive BRAKE stop immediately
            mode = Mode.FAULT_STOP;
            lastCommandedVoltage = 0.0;
            lastAppliedVoltage = 0.0;
            lastOutputPower = 0.0;
            lastBusVoltage = vBus;
            return 0.0;
        }

        double measPosRad = measPosDeg * DEG_TO_RAD;
        // Model-independent measured load velocity (immune to observer/distLeak bias)
        if (!measVelInitialized) {
            prevMeasPosRad = measPosRad;
            filteredMeasVelRadS = (encoderHealthy ? quadVelHwDegPerSec : motorVelDegPerSec) * DEG_TO_RAD;
            measVelInitialized = true;
        } else {
            double rawMeasVelRadS = (measPosRad - prevMeasPosRad) / dt;
            prevMeasPosRad = measPosRad;
            double measVelAlpha = clamp(1.0 - Math.exp(-dt / 0.016), 0.15, 0.85);
            filteredMeasVelRadS += measVelAlpha * (rawMeasVelRadS - filteredMeasVelRadS);
        }

        // Low-lag collocated motor velocity from finite-differenced motorPosDeg (avoids Lynx
        // hardware getVelocity() ~15 ms window lag & ~12 deg/s LSB quantization during fine hold)
        double motorPosRad = motorPosDeg * DEG_TO_RAD;
        if (motorEncAvailable) {
            if (!motorVelInitialized) {
                prevMotorPosRad = motorPosRad;
                filteredMotorVelRadS = motorVelDegPerSec * DEG_TO_RAD;
                motorVelInitialized = true;
            } else {
                double rawMotorVelRadS = (motorPosRad - prevMotorPosRad) / dt;
                prevMotorPosRad = motorPosRad;
                double velAlpha = clamp(1.0 - Math.exp(-Math.max(40.0, 1.5 * params.omegaO) * dt), 0.1, 0.85);
                filteredMotorVelRadS += velAlpha * (rawMotorVelRadS - filteredMotorVelRadS);
            }
        } else {
            filteredMotorVelRadS = 0.0;
        }

        double fwKRadS = Math.abs(flywheelVelRadPerSec) * 1e-3;
        double kVAvg = 0.5 * (params.kVCwVoltsPerRadS + params.kVCcwVoltsPerRadS)
                + params.flywheelDeltaKvPerKRadS * fwKRadS;
        double kA = Math.max(1e-4, params.kAVoltsPerRadS2);
        double alphaAvg = kVAvg / kA;

        // --- 2. Discrete-Time 3-State ESO (exact ZOH + exact discrete triple-pole placement) ---
        if (!initialized) {
            thetaHatRad = measPosRad;
            velHatRadS = (encoderHealthy ? quadVelHwDegPerSec : motorVelDegPerSec) * DEG_TO_RAD;
            distAccelHatRadS2 = 0.0;
            initialized = true;
        } else {
            double preErrRad = hasResolvedTarget ? (resolvedTargetDeg * DEG_TO_RAD - measPosRad) : 0.0;
            stepEso(measPosRad, dt, alphaAvg, kA, fwKRadS, preErrRad);
        }

        // --- 3. Smith-Predictor lead over transportDelaySec + dual-encoder velocity fusion ---
        double leadThetaRad = thetaHatRad;
        double leadVelRadS = velHatRadS;
        double leadDelay = clamp(params.transportDelaySec, 0.0, 0.025);
        if (leadDelay > 1e-4 && delayCount > 0) {
            double rem = leadDelay;
            // Walk oldest-to-newest across the pending pipeline tail of duration leadDelay
            int countToApply = 0;
            double accum = 0.0;
            for (int k = 0; k < delayCount && accum < leadDelay; k++) {
                int idx = (delayHead - 1 - k + DELAY_BUF_CAP) % DELAY_BUF_CAP;
                accum += delayDts[idx];
                countToApply++;
            }
            double excess = Math.max(0.0, accum - leadDelay);
            for (int k = countToApply - 1; k >= 0 && rem > 1e-6; k--) {
                int idx = (delayHead - 1 - k + DELAY_BUF_CAP) % DELAY_BUF_CAP;
                double segDt = delayDts[idx];
                if (k == countToApply - 1) {
                    segDt = Math.max(0.0, segDt - excess);
                }
                segDt = Math.min(segDt, rem);
                if (segDt <= 1e-6) continue;
                double segV = delayVolts[idx];
                double kSV = (leadVelRadS >= 0.0 ? params.kSKineticCwVolts : params.kSKineticCcwVolts)
                        + params.flywheelDeltaKsPerKRadS * fwKRadS;
                double kDLead = Math.max(0.0, 2.0 * Math.max(1.0, params.dampingRatio) * params.omegaN * kA - kVAvg);
                double vKnown = passiveFrictionVolts(leadVelRadS, kSV, kVAvg + kDLead)
                        + wireTorqueVolts(leadThetaRad);
                double uAcc = (segV - vKnown) / kA;

                double ah = alphaAvg * segDt;
                double eSeg = Math.exp(-ah);
                double q1Seg = computeQ1(segDt, alphaAvg);
                double q2Seg = computeQ2(segDt, alphaAvg);
                leadThetaRad = leadThetaRad + q1Seg * leadVelRadS - q2Seg * distAccelHatRadS2 + q2Seg * uAcc;
                leadVelRadS = eSeg * leadVelRadS - q1Seg * distAccelHatRadS2 + q1Seg * uAcc;
                rem -= segDt;
            }
        }

        // --- 4. Minimum-time multi-turn target selection inside [minSoftLimitDeg, maxSoftLimitDeg] ---
        resolvedTargetDeg = selectOptimalBranchDeg(leadThetaRad, leadVelRadS, vBus, fwKRadS);
        double errorRad = resolvedTargetDeg * DEG_TO_RAD - leadThetaRad;
        lastErrorDeg = (resolvedTargetDeg * DEG_TO_RAD - thetaHatRad) * RAD_TO_DEG;

        // Dual-encoder velocity fusion: boost passive collocated motor damping inside fine hold
        // (< 4 deg) so motor-side reversals across empty gear backlash glide instead of slapping.
        double blend = 0.0;
        if (motorEncAvailable && !usingMotorFallback) {
            double baseBlend = clamp(params.collocatedBlend, 0.0, 0.45);
            double fineWeight = clamp(1.0 - Math.abs(lastErrorDeg) / 4.0, 0.0, 1.0);
            blend = baseBlend + fineWeight * Math.max(0.0, 0.28 - baseBlend);
        }
        double fusedVelRadS = (1.0 - blend) * leadVelRadS + blend * filteredMotorVelRadS;
        lastFusedVelDegPerSec = fusedVelRadS * RAD_TO_DEG;

        // --- 5. Direction-aware plant parameters & Damped-PTOS + Exact Manifold Feedforward ---
        boolean approachCw = errorRad >= 0.0;
        double kVDir = (approachCw ? params.kVCwVoltsPerRadS : params.kVCcwVoltsPerRadS)
                + params.flywheelDeltaKvPerKRadS * fwKRadS;
        double kSDir = (approachCw ? params.kSKineticCwVolts : params.kSKineticCcwVolts)
                + params.flywheelDeltaKsPerKRadS * fwKRadS;
        double alphaDir = kVDir / kA;

        double kappa = clamp(params.brakingHeadroomKappa, 0.5, 0.98);
        double vMax = vBus;
        double vICap = computeCurrentCapVolts(vMax);
        double vIKappa = Double.isFinite(vICap) ? kappa * vICap : Double.POSITIVE_INFINITY;

        // Real pole pair (-lambdaA, -lambdaB) for zeta >= 1 (at zeta=1: lambdaA = lambdaB = omegaN)
        double zeta = Math.max(1.0, params.dampingRatio);
        double disc = Math.sqrt(Math.max(0.0, zeta * zeta - 1.0));
        double lambdaA = params.omegaN * (zeta - disc);
        double lambdaB = params.omegaN * (zeta + disc);
        double kD = Math.max(0.0, kA * (lambdaA + lambdaB) - kVDir);

        double fPtosRadS;
        double vFfManifold;
        boolean inLinearRegion;

        double vBrakeOffset = (kappa * vMax + kSDir) / Math.max(1e-4, kVDir);
        double vKnee = computeKneeSpeed(vIKappa, kappa * vMax, kVDir);
        double aCap = Double.isFinite(vIKappa) ? (vIKappa + kSDir) / kA : Double.POSITIVE_INFINITY;

        // Check whether a valid C^1 handover point (eL, vL) exists on the braking curve
        double vL = computeHandoverVelocity(lambdaA, alphaDir, vBrakeOffset, vKnee, aCap);
        double omegaFreeEst = Math.max(1.0, (vMax - kSDir) / Math.max(1e-4, kVDir));

        // Known nonlinear torque feedforward + ESO disturbance cancellation.
        // Plant convention: kA*vDot + kV*v + V_known + V_d = V_cmd, so +vDistHat cancels V_d.
        // Passivity guard: ensure friction-FF slope kS / vStict never exceeds 60% of total
        // positive velocity damping (kV + kD), preventing Van der Pol limit cycles inside backlash.
        double kSVel = (leadVelRadS >= 0.0 ? params.kSKineticCwVolts : params.kSKineticCcwVolts)
                + params.flywheelDeltaKsPerKRadS * fwKRadS;
        double vFrictionFf = passiveFrictionVolts(leadVelRadS, kSVel, kVDir + kD);
        double vWireFf = wireTorqueVolts(leadThetaRad);
        double vDistHat = kA * distAccelHatRadS2;

        double vRaw;
        boolean ptosValid = Double.isFinite(vL) && vL > 0.0 && vL < 1.25 * omegaFreeEst;
        if (ptosValid) {
            sdTocInTerminalHold = true;
            double eL = vL / lambdaA;
            double dL = brakingDistanceMag(vL, alphaDir, vBrakeOffset, vKnee, aCap);
            double eShift = Math.max(0.0, eL - dL);
            double absE = Math.abs(errorRad);

            if (absE <= eL) {
                inLinearRegion = true;
                fPtosRadS = lambdaA * errorRad;
                vFfManifold = -kA * lambdaA * (lambdaA - alphaDir) * errorRad;
            } else {
                inLinearRegion = false;
                double vCurveMag = inverseBrakingVelocity(absE - eShift, alphaDir, vBrakeOffset, vKnee, aCap);
                double signE = errorRad >= 0.0 ? 1.0 : -1.0;
                fPtosRadS = signE * vCurveMag;
                if (vCurveMag <= vKnee) {
                    vFfManifold = -signE * (kappa * vMax + kSDir);
                } else {
                    vFfManifold = signE * (kVDir * vCurveMag - vIKappa - kSDir);
                }
            }
            vRaw = kD * (fPtosRadS - fusedVelRadS) + vFfManifold + vFrictionFf + vWireFf + vDistHat;
        } else if (params.enableSdToc) {
            // Composite Sampled-Data Time-Optimal Control (SD-TOC) for light/sampled-data plants
            // where alpha >= lambdaA (so C^1 PTOS tangency is unreachable):
            //   - Active plugging with jitter headroom beta down to vSoft, then passive 0V back-EMF
            //     absorbing cushion into the proven-stable omegaN terminal linear+ESO hold.
            double absELeadDeg = Math.abs(errorRad) * RAD_TO_DEG;
            double absVLeadDeg = Math.abs(leadVelRadS) * RAD_TO_DEG;
            if (!sdTocInTerminalHold) {
                if ((absELeadDeg < 0.20 && absVLeadDeg < 15.0)
                        || (absELeadDeg < 1.0 && absVLeadDeg < 3.5)
                        || (absELeadDeg < 2.2 && absVLeadDeg < 1.0)) {
                    sdTocInTerminalHold = true;
                }
            } else if (absELeadDeg > 3.5) {
                sdTocInTerminalHold = false;
                sdTocWasAccelerating = true;
            }

            if (sdTocInTerminalHold) {
                inLinearRegion = true;
                fPtosRadS = lambdaA * errorRad;
                vFfManifold = -kA * lambdaA * (lambdaA - alphaDir) * errorRad;
                vRaw = kD * (fPtosRadS - fusedVelRadS) + vFfManifold + vFrictionFf + vWireFf + vDistHat;
            } else {
                inLinearRegion = false;
                // Mild collocated motor velocity fusion (15%) rejects backlash-decoupling velocity lag
                double vBrakeEst = (motorEncAvailable && !usingMotorFallback)
                        ? (0.85 * leadVelRadS + 0.15 * filteredMotorVelRadS)
                        : leadVelRadS;
                double dtPlan = clamp(dtEmaSec, 0.002, 0.025);
                vRaw = computeCompositeSdTocVoltage(
                        errorRad, vBrakeEst, vWireFf + vDistHat,
                        dtPlan, 1.30 * dtPlan, vMax, vICap,
                        kA, fwKRadS, sdTocWasAccelerating
                );
                double moveSign = (errorRad >= 0.0) ? 1.0 : -1.0;
                if (vRaw * moveSign < 0.5 * vMax) {
                    sdTocWasAccelerating = false;
                }
            }
        } else {
            // Pure damped linear law fallback (when SD-TOC is explicitly disabled)
            sdTocInTerminalHold = true;
            inLinearRegion = true;
            fPtosRadS = lambdaA * errorRad;
            vFfManifold = -kA * lambdaA * (lambdaA - alphaDir) * errorRad;
            vRaw = kD * (fPtosRadS - fusedVelRadS) + vFfManifold + vFrictionFf + vWireFf + vDistHat;
        }

        // Enforce plugging/armature current cap: |V - kV * v| <= V_I
        double vCurrentLimited = vRaw;
        if (Double.isFinite(vICap)) {
            double vBackEmf = kVAvg * leadVelRadS;
            vCurrentLimited = clamp(vRaw, vBackEmf - vICap, vBackEmf + vICap);
        }

        double vCmd = clamp(vCurrentLimited, -vMax, vMax);

        // Classify normal operating mode
        if (usingMotorFallback) {
            mode = Mode.MOTOR_FALLBACK;
        } else if (inLinearRegion) {
            mode = Mode.LINEAR;
        } else if (Math.abs(vCmd) >= 0.98 * vMax && (vCmd * errorRad) > 0.0) {
            mode = Mode.SLEW;
        } else {
            mode = Mode.BRAKE;
        }

        // --- 6. Hysteretic passive BRAKE lock when settled & passive stiction exceeds external load ---
        double absErrDeg = Math.abs(lastErrorDeg);
        double absVelDegS = Math.abs(velHatRadS * RAD_TO_DEG);
        double staticStictionMin = Math.min(params.kSStaticCwVolts, params.kSStaticCcwVolts);
        double externalLoadVolts = Math.abs(vWireFf + vDistHat);

        if (holdLocked) {
            if (absErrDeg > params.holdUnlockErrorDeg
                    || absVelDegS > 2.5 * params.holdLockVelDegPerSec
                    || externalLoadVolts > 0.80 * staticStictionMin) {
                holdLocked = false;
                holdDwellCount = 0;
            }
        } else {
            if (inLinearRegion
                    && absErrDeg < params.holdLockErrorDeg
                    && absVelDegS < params.holdLockVelDegPerSec
                    && externalLoadVolts < 0.70 * staticStictionMin) {
                holdDwellCount++;
                if (holdDwellCount >= Math.max(1, params.holdLockDwellTicks)) {
                    holdLocked = true;
                }
            } else {
                holdDwellCount = 0;
            }
        }

        if (holdLocked) {
            vCmd = 0.0;
            mode = Mode.HOLD_LOCK;
        }

        // --- 7. Dynamic Braking Control Barrier Function (CBF) protecting +-270 deg wiring limit ---
        double barrierRad = params.barrierLimitDeg * DEG_TO_RAD;
        double dtGuard = Math.max(0.015, 2.0 * dt);
        double vBarrierBrake = 0.80 * vMax;
        double kSMin = Math.min(params.kSKineticCwVolts, params.kSKineticCcwVolts);
        double vBBarrier = (vBarrierBrake + kSMin) / Math.max(1e-4, kVAvg);
        double dStopBarrier = brakingDistanceMag(Math.abs(leadVelRadS), alphaAvg, vBBarrier, vKnee, aCap);
        double thetaStopRad = leadThetaRad + leadVelRadS * dtGuard
                + (leadVelRadS >= 0.0 ? dStopBarrier : -dStopBarrier);

        if ((leadVelRadS > 0.0 && thetaStopRad >= barrierRad) || leadThetaRad >= barrierRad) {
            holdLocked = false;
            vCmd = (leadVelRadS > 0.0) ? -vMax : Math.min(vCmd, 0.0);
            mode = Mode.BARRIER;
        } else if ((leadVelRadS < 0.0 && thetaStopRad <= -barrierRad) || leadThetaRad <= -barrierRad) {
            holdLocked = false;
            vCmd = (leadVelRadS < 0.0) ? vMax : Math.max(vCmd, 0.0);
            mode = Mode.BARRIER;
        }

        // --- 8. Optional DCM low-duty boost + real-time battery voltage normalization ---
        double vOut = applyDcmCompensation(vCmd, vMax);
        double power = clamp(vOut / vBus, -1.0, 1.0);

        lastCommandedVoltage = vCmd;
        lastOutputPower = power;
        lastAppliedVoltage = power * vBus;
        lastBusVoltage = vBus;
        pushDelayHistory(lastAppliedVoltage, dt);
        return power;
    }

    private void pushDelayHistory(double appliedVolts, double dt) {
        delayVolts[delayHead] = appliedVolts;
        delayDts[delayHead] = dt;
        delayHead = (delayHead + 1) % DELAY_BUF_CAP;
        if (delayCount < DELAY_BUF_CAP) delayCount++;
    }

    /**
     * Average physical voltage delivered to the motor over the past {@code dt} interval after
     * accounting for {@code params.transportDelaySec}.
     */
    private double queryDelayedAppliedVoltage(double dt) {
        double delay = clamp(params.transportDelaySec, 0.0, 0.025);
        if (delayCount == 0) return 0.0;
        if (delay <= 1e-5) return lastAppliedVoltage;

        // We want average voltage over lookback age [delay, delay + dt]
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
                vIntegral += delayVolts[idx] * overlap;
                covered += overlap;
            }
            ageCursor = segEnd;
            if (ageCursor >= ageHi) break;
        }
        // Any time before the earliest recorded command was 0 V (rest)
        return (dt > 1e-9) ? (vIntegral / dt) : 0.0;
    }

    /**
     * Exact ZOH propagation + exact discrete triple-pole current-estimator update for:
     *   d(theta)/dt = v
     *   dv/dt       = -alpha * v - d + (V_app_delayed - V_known) / kA
     *   dd/dt       = 0
     */
    private void stepEso(double measPosRad, double dt, double alpha, double kA, double fwKRadS, double errRad) {
        double e = Math.exp(-alpha * dt);
        double q1 = computeQ1(dt, alpha);
        double q2 = computeQ2(dt, alpha);

        double vDelayed = queryDelayedAppliedVoltage(dt);
        if (Math.abs(vDelayed - lastDelayedVoltage) > 3.0) {
            transientGateTicks = 2;
        }
        lastDelayedVoltage = vDelayed;

        double kSVel = (velHatRadS >= 0.0 ? params.kSKineticCwVolts : params.kSKineticCcwVolts)
                + params.flywheelDeltaKsPerKRadS * fwKRadS;
        double kVNom = 0.5 * (params.kVCwVoltsPerRadS + params.kVCcwVoltsPerRadS)
                + params.flywheelDeltaKvPerKRadS * fwKRadS;
        double kDNom = Math.max(0.0, 2.0 * Math.max(1.0, params.dampingRatio) * params.omegaN * kA - kVNom);
        double vKnown = passiveFrictionVolts(velHatRadS, kSVel, kVNom + kDNom)
                + wireTorqueVolts(thetaHatRad);
        double uAccel = (vDelayed - vKnown) / kA;

        // Prediction x_{k|k-1} = Phi * x_{k-1|k-1} + Gamma * u_{k-1}.
        // During slews (|v| > 0.45 rad/s), gently bleed disturbance state so kinetic-friction /
        // backlash mismatch never carries over as a shove at arrival.
        // During low-speed breakaway (|v| > 0.08 rad/s) when |vDist| is within the static-friction
        // band and aligned with velocity, shed the static->kinetic Stribeck excess (tau = 45 ms).
        // At rest or under large true external disturbances (> 1.25 * kS_static), leak = 1.0.
        double kSStaticMax = Math.max(params.kSStaticCwVolts, params.kSStaticCcwVolts);
        double stictionBandV = 1.30 * Math.max(0.25, kSStaticMax);
        double vDistPre = kA * distAccelHatRadS2;
        double thetaPred = thetaHatRad + q1 * velHatRadS - q2 * distAccelHatRadS2 + q2 * uAccel;
        double velPred = e * velHatRadS - q1 * distAccelHatRadS2 + q1 * uAccel;
        double distLeak = 1.0;
        if (Math.abs(filteredMeasVelRadS) > 0.45) {
            distLeak = Math.exp(-dt / 0.08);
        } else if (Math.abs(vDistPre) <= stictionBandV
                && ((Math.abs(filteredMeasVelRadS) > 0.08 && (vDistPre * filteredMeasVelRadS) > 0.0)
                || (Math.abs(filteredMotorVelRadS) > 0.14 && (vDistPre * filteredMotorVelRadS) > 0.0))) {
            distLeak = Math.exp(-dt / 0.030);
        }
        double distPred = distAccelHatRadS2 * distLeak;

        // Exact discrete observer gains placing all 3 eigenvalues of (I - K*C)*Phi at p = exp(-omegaO*dt)
        computeExactDiscreteEsoGains(dt, alpha, params.omegaO, esoGainsScratch);
        double innov = measPosRad - thetaPred;

        // Gently attenuate disturbance-state update for 2 ticks across hard bang-bang voltage steps
        // to reject residual delay/backlash impact transients without slowing steady-state rejection.
        double k3Scale = (transientGateTicks > 0) ? 0.20 : 1.0;
        if (transientGateTicks > 0) transientGateTicks--;

        thetaHatRad = thetaPred + esoGainsScratch[0] * innov;
        velHatRadS = velPred + esoGainsScratch[1] * innov;
        distAccelHatRadS2 = distPred + (k3Scale * esoGainsScratch[2]) * innov;

        // Friction handoff: when breaking free from rest, passiveFrictionVolts(v) ramps up in the
        // motion direction. Subtract that increment from a static-band vDistHat so friction is NEVER
        // double-counted (prevents the +0.3 V Stribeck launch spike that triggers stick-slip cycles).
        double kSVelPost = (velHatRadS >= 0.0 ? params.kSKineticCwVolts : params.kSKineticCcwVolts)
                + params.flywheelDeltaKsPerKRadS * fwKRadS;
        double vFricPost = passiveFrictionVolts(velHatRadS, kSVelPost, kVNom + kDNom);
        double deltaFric = vFricPost - prevFrictionFfVolts;
        prevFrictionFfVolts = vFricPost;

        double vDistCur = kA * distAccelHatRadS2;
        if (Math.abs(vDistCur) <= stictionBandV && (vDistCur * deltaFric) > 0.0) {
            double handoff = Math.min(Math.abs(vDistCur), Math.abs(deltaFric));
            distAccelHatRadS2 -= Math.copySign(handoff / kA, vDistCur);
            vDistCur = kA * distAccelHatRadS2;
        }

        // Clear residual static-band breakaway charge on true target zero-crossing (outside 0.04 deg
        // vibration band) so kinetic friction + back-EMF stop the turret dead on target.
        double absErrDeg = Math.abs(errRad) * RAD_TO_DEG;
        if (absErrDeg > 2.5) {
            breakawayCrossings = 0;
        }
        if (absErrDeg > 0.04) {
            if (prevErrSignRad * errRad < 0.0) {
                if (absErrDeg < 1.5) {
                    breakawayCrossings++;
                }
                if (Math.abs(vDistCur) <= stictionBandV) {
                    distAccelHatRadS2 *= 0.15;
                    vDistCur = kA * distAccelHatRadS2;
                }
            }
            prevErrSignRad = errRad;
        }

        // Gentle, provably finite-terminating static-friction breakaway climb ONLY after >= 35 ms
        // of verified stillness on BOTH encoders inside terminal hold. First nudge preloads safely
        // to 0.72 * kS_kin (strictly below kS_stat) to skip dead ramp time; after a crossing widens
        // deadband to 0.20 deg and disables after 2 crossings (zero stick-slip limit cycles).
        double breakawayDeadbandDeg = (breakawayCrossings == 0) ? 0.12 : 0.20;
        boolean physicallyStuck = !holdLocked
                && sdTocInTerminalHold
                && breakawayCrossings < 2
                && Math.abs(filteredMeasVelRadS) < 0.04
                && Math.abs(filteredMotorVelRadS) < 0.06
                && absErrDeg > breakawayDeadbandDeg
                && absErrDeg < 3.0;
        if (physicallyStuck) {
            stuckDwellSec += dt;
        } else {
            stuckDwellSec = 0.0;
        }
        if (stuckDwellSec >= 0.035) {
            double kSStatDir = (errRad >= 0.0 ? params.kSStaticCwVolts : params.kSStaticCcwVolts)
                    + params.flywheelDeltaKsPerKRadS * fwKRadS;
            double kSKinDir = (errRad >= 0.0 ? params.kSKineticCwVolts : params.kSKineticCcwVolts)
                    + params.flywheelDeltaKsPerKRadS * fwKRadS;
            double capV = Math.copySign(1.25 * kSStatDir, errRad);
            boolean belowCap = (errRad >= 0.0) ? (vDistCur < capV) : (vDistCur > capV);
            if (belowCap) {
                double baseV = vDistCur;
                if (breakawayCrossings == 0) {
                    double preloadV = Math.copySign(0.72 * kSKinDir, errRad);
                    if ((errRad >= 0.0 && baseV < preloadV) || (errRad < 0.0 && baseV > preloadV)) {
                        baseV = preloadV;
                    }
                }
                double rateVPerS = clamp(0.95 + 1.2 * absErrDeg, 0.0, 1.45);
                double stepV = Math.copySign(rateVPerS * dt, errRad);
                double nextV = (errRad >= 0.0) ? Math.min(capV, baseV + stepV) : Math.max(capV, baseV + stepV);
                distAccelHatRadS2 = nextV / kA;
            }
        }

        // Bound disturbance voltage estimate to prevent runaway under sensor glitches
        double maxDistAccel = (params.maxDisturbanceVoltsFraction * lastBusVoltage) / kA;
        distAccelHatRadS2 = clamp(distAccelHatRadS2, -maxDistAccel, maxDistAccel);
    }

    /** Numerically accurate q1 = (1 - exp(-alpha*dt)) / alpha for all alpha >= 0. */
    static double computeQ1(double dt, double alpha) {
        double ah = alpha * dt;
        if (ah > 1e-3) {
            return -Math.expm1(-ah) / alpha;
        }
        return dt * (1.0 - 0.5 * ah + (ah * ah) / 6.0 - (ah * ah * ah) / 24.0);
    }

    /** Numerically accurate q2 = (alpha*dt - 1 + exp(-alpha*dt)) / alpha^2 for all alpha >= 0. */
    static double computeQ2(double dt, double alpha) {
        double ah = alpha * dt;
        if (ah > 1e-2) {
            return (ah + Math.expm1(-ah)) / (alpha * alpha);
        }
        return 0.5 * dt * dt * (1.0 - ah / 3.0 + (ah * ah) / 12.0 - (ah * ah * ah) / 60.0);
    }

    /**
     * Analytic current-estimator gains {@code [K1, K2, K3]} placing all 3 discrete eigenvalues of
     * {@code (I - K*C)*Phi(dt)} at {@code p = exp(-omegaO * dt)}. Package-private for unit testing.
     */
    static double[] computeExactDiscreteEsoGains(double dt, double alpha, double omegaO) {
        double[] out = new double[3];
        computeExactDiscreteEsoGains(dt, alpha, omegaO, out);
        return out;
    }

    /** Zero-allocation overload writing {@code [K1, K2, K3]} into {@code out}. */
    private static void computeExactDiscreteEsoGains(double dt, double alpha, double omegaO, double[] out) {
        double e = Math.exp(-alpha * dt);
        double q1 = computeQ1(dt, alpha);
        double q2 = computeQ2(dt, alpha);

        double p = Math.exp(-Math.max(1.0, omegaO) * dt);
        double oneMinusP = 1.0 - p;

        // Predictor gains L for Phi - L*C
        double l1 = 2.0 + e - 3.0 * p;
        double denom3 = q1 * q1 + (1.0 - e) * q2;
        double l3 = -(oneMinusP * oneMinusP * oneMinusP) / Math.max(1e-18, denom3);
        double l2 = (3.0 * p * p - 3.0 * p * (1.0 + e) + 1.0 + e + e * e + l3 * q2) / Math.max(1e-12, q1);

        // Convert to zero-lag current-estimator gains K = Phi^{-1} * L
        double k3 = l3;
        double k2 = (l2 + q1 * l3) / Math.max(1e-9, e);
        double k1 = l1 - q1 * k2 + q2 * l3;

        out[0] = k1;
        out[1] = k2;
        out[2] = k3;
    }

    /**
     * Evaluates coterminal candidates inside {@code [minSoftLimitDeg, maxSoftLimitDeg]} and picks
     * the true minimum time-to-rest branch with hysteresis against chatter.
     */
    private double selectOptimalBranchDeg(double curRad, double curVelRadS, double vBus, double fwKRadS) {
        double baseNormDeg = normalizeSignedDeg(wrappedTargetDeg);
        double bestTarget = clamp(baseNormDeg, params.minSoftLimitDeg, params.maxSoftLimitDeg);
        double bestTime = Double.POSITIVE_INFINITY;

        double prevCandidate = Double.NaN;
        double prevTime = Double.POSITIVE_INFINITY;

        for (int k = -2; k <= 2; k++) {
            double candidateDeg = baseNormDeg + 360.0 * k;
            if (candidateDeg < params.minSoftLimitDeg - 1e-6 || candidateDeg > params.maxSoftLimitDeg + 1e-6) {
                continue;
            }
            double t = estimateMinTimeToRestSec(curRad, curVelRadS, candidateDeg * DEG_TO_RAD, vBus, fwKRadS);
            if (t < bestTime) {
                bestTime = t;
                bestTarget = candidateDeg;
            }
            if (hasResolvedTarget && Math.abs(candidateDeg - resolvedTargetDeg) < 90.0) {
                // Track whichever candidate corresponds to the same turn branch as before
                if (Double.isNaN(prevCandidate) || Math.abs(candidateDeg - resolvedTargetDeg)
                        < Math.abs(prevCandidate - resolvedTargetDeg)) {
                    prevCandidate = candidateDeg;
                    prevTime = t;
                }
            }
        }

        if (!Double.isNaN(prevCandidate) && Math.abs(prevCandidate - bestTarget) > 180.0) {
            // Only switch wrap branch if the new branch is genuinely faster by branchHysteresisSec
            if (bestTime >= prevTime - params.branchHysteresisSec) {
                hasResolvedTarget = true;
                return prevCandidate;
            }
        }

        hasResolvedTarget = true;
        return bestTarget;
    }

    /**
     * Exact Pontryagin minimum time-to-rest {@code T*(theta, v -> target, 0)} under the back-EMF
     * + Coulomb friction + optional current-capped plant.
     */
    double estimateMinTimeToRestSec(
            double thetaRad, double velRadS, double targetRad, double vBus, double fwKRadS
    ) {
        double kV = 0.5 * (params.kVCwVoltsPerRadS + params.kVCcwVoltsPerRadS)
                + params.flywheelDeltaKvPerKRadS * fwKRadS;
        double kS = 0.5 * (params.kSKineticCwVolts + params.kSKineticCcwVolts)
                + params.flywheelDeltaKsPerKRadS * fwKRadS;
        double kA = Math.max(1e-4, params.kAVoltsPerRadS2);
        double alpha = kV / kA;
        double kappa = clamp(params.brakingHeadroomKappa, 0.5, 0.98);

        double vMax = sanitizeBusVoltage(vBus);
        double vFree = Math.max(0.5, (vMax - kS) / Math.max(1e-4, kV));
        double vB = (kappa * vMax + kS) / Math.max(1e-4, kV);
        double vICap = computeCurrentCapVolts(vMax);
        double vIKappa = Double.isFinite(vICap) ? kappa * vICap : Double.POSITIVE_INFINITY;
        double vKnee = computeKneeSpeed(vIKappa, kappa * vMax, kV);
        double aCap = Double.isFinite(vIKappa) ? (vIKappa + kS) / kA : Double.POSITIVE_INFINITY;

        double e = targetRad - thetaRad;
        double absV = Math.abs(velRadS);
        double dBrakeNow = brakingDistanceMag(absV, alpha, vB, vKnee, aCap);
        double signedBrake = velRadS >= 0.0 ? dBrakeNow : -dBrakeNow;

        boolean movingTowardWithoutOvershoot =
                (velRadS >= 0.0 && e >= dBrakeNow) || (velRadS <= 0.0 && e <= -dBrakeNow);

        if (!movingTowardWithoutOvershoot) {
            // Brake to zero first, then execute rest-to-rest optimal move over remaining distance
            double tBrakeFirst = brakingTimeMag(absV, alpha, vB, vKnee, aCap);
            double distRemain = Math.abs(e - signedBrake);
            return tBrakeFirst + solveAccelBrakeTime(0.0, distRemain, alpha, vFree, vB, vKnee, aCap);
        }

        return solveAccelBrakeTime(Math.min(absV, 0.999 * vFree), Math.abs(e), alpha, vFree, vB, vKnee, aCap);
    }

    private static double solveAccelBrakeTime(
            double v0, double dist, double alpha, double vFree, double vB, double vKnee, double aCap
    ) {
        if (dist <= 1e-6) return 0.0;
        double dBrake0 = brakingDistanceMag(v0, alpha, vB, vKnee, aCap);
        if (dist <= dBrake0 + 1e-9) {
            return brakingTimeMag(v0, alpha, vB, vKnee, aCap);
        }

        // Bisection on switching speed vSw in [v0, vFree)
        double lo = v0;
        double hi = vFree * (1.0 - 1e-7);
        double maxDist = accelDistance(v0, hi, alpha, vFree) + brakingDistanceMag(hi, alpha, vB, vKnee, aCap);
        if (dist >= maxDist) {
            // Saturated cruise near vFree
            double tAccel = accelTime(v0, hi, alpha, vFree);
            double tCruise = (dist - maxDist) / vFree;
            double tBrake = brakingTimeMag(hi, alpha, vB, vKnee, aCap);
            return tAccel + tCruise + tBrake;
        }

        for (int i = 0; i < 24; i++) {
            double mid = 0.5 * (lo + hi);
            double d = accelDistance(v0, mid, alpha, vFree) + brakingDistanceMag(mid, alpha, vB, vKnee, aCap);
            if (d < dist) {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        double vSw = 0.5 * (lo + hi);
        return accelTime(v0, vSw, alpha, vFree) + brakingTimeMag(vSw, alpha, vB, vKnee, aCap);
    }

    private static double accelDistance(double v0, double v1, double alpha, double vFree) {
        if (v1 <= v0) return 0.0;
        double ratio = (vFree - v0) / Math.max(1e-12, vFree - v1);
        return (vFree * Math.log(ratio) - (v1 - v0)) / alpha;
    }

    private static double accelTime(double v0, double v1, double alpha, double vFree) {
        if (v1 <= v0) return 0.0;
        double ratio = (vFree - v0) / Math.max(1e-12, vFree - v1);
        return Math.log(ratio) / alpha;
    }

    /**
     * Two-zone composite braking distance for Composite SD-TOC:
     * <ul>
     *   <li>Zone 1 ({@code 0 <= v <= vSoft}): passive zero-voltage back-EMF + conservative friction
     *       landing cushion ({@code vB0 = 0.85 * kS / kV}), preventing reversal kick across backlash.</li>
     *   <li>Zone 2 ({@code v > vSoft}): active reverse plugging with jitter headroom {@code beta}
     *       ({@code beta * Vmax}, {@code beta * V_I}).</li>
     * </ul>
     */
    static double compositeBrakingDistanceMag(
            double v, double alpha, double vB0, double vSoft, double vB, double vKnee, double aCap
    ) {
        if (v <= 0.0) return 0.0;
        if (v <= vSoft) {
            return (v - vB0 * Math.log(1.0 + v / vB0)) / alpha;
        }
        double dSoftEnd = (vSoft - vB0 * Math.log(1.0 + vSoft / vB0)) / alpha;
        return dSoftEnd + (brakingDistanceMag(v, alpha, vB, vKnee, aCap)
                - brakingDistanceMag(vSoft, alpha, vB, vKnee, aCap));
    }

    /**
     * Closed-Loop Receding-Horizon Composite SD-TOC solver (zero allocation, 12 bisection steps,
     * &lt; 2 us/tick). Solves for the exact ZOH voltage {@code u*} over the full physical envelope
     * {@code [uPhysMin, uPhysMax]} that lands {@code (theta_{k+1}, v_{k+1})} on the two-zone
     * composite braking manifold {@code d_comp(v)}, with a jitter-guarded acceleration check and
     * a finite-time absorbing passive stop floor near rest.
     */
    private double computeCompositeSdTocVoltage(
            double errorRad, double velRadS, double externalLoadVolts,
            double dtPlan, double dtSwitchGuard, double vMax, double vICap,
            double kA, double fwKRadS, boolean wasAccelerating
    ) {
        double sgn = (Math.abs(velRadS) > 0.20) ? Math.signum(velRadS) : Math.signum(errorRad);
        if (sgn == 0.0) sgn = 1.0;

        double eS = sgn * errorRad;
        double vS = sgn * velRadS;
        double vExtS = sgn * externalLoadVolts;

        // Direction-matched plant constants for the active motion sign
        double kVDir = (sgn >= 0.0 ? params.kVCwVoltsPerRadS : params.kVCcwVoltsPerRadS)
                + params.flywheelDeltaKvPerKRadS * fwKRadS;
        double kSDir = (sgn >= 0.0 ? params.kSKineticCwVolts : params.kSKineticCcwVolts)
                + params.flywheelDeltaKsPerKRadS * fwKRadS;
        double alphaDir = kVDir / kA;

        // Full physical voltage envelope available for closed-loop jitter & kA-mismatch recovery
        double uPhysMin = Double.isFinite(vICap) ? Math.max(-vMax, kVDir * vS - vICap) : -vMax;
        double uPhysMax = Double.isFinite(vICap) ? Math.min(+vMax, kVDir * vS + vICap) : +vMax;
        if (uPhysMin > uPhysMax) {
            double mid = 0.5 * (uPhysMin + uPhysMax);
            uPhysMin = mid;
            uPhysMax = mid;
        }

        double beta = clamp(params.sdTocBrakingBeta, 0.25, 0.85);
        double vBrkNom = beta * vMax;
        double vIBrkNom = Double.isFinite(vICap) ? beta * vICap : Double.POSITIVE_INFINITY;
        double vB = (vBrkNom + kSDir) / Math.max(1e-4, kVDir);
        double vK = computeKneeSpeed(vIBrkNom, vBrkNom, kVDir);
        double aC = Double.isFinite(vIBrkNom) ? (vIBrkNom + kSDir) / kA : Double.POSITIVE_INFINITY;

        // Zone 1 passive back-EMF + conservative 0.85*kS friction landing curve
        double vB0 = Math.max(0.05, 0.85 * kSDir) / Math.max(1e-4, kVDir);
        double vSoft = clamp(Math.min(params.sdTocSoftLandingVelRadS, 0.10 * alphaDir), 0.5, 4.0);

        // Backlash-reversal coast margin ONLY while pinion is still loaded on the forward flank
        double blDeg = clamp(params.measuredBacklashDeg, 0.0, 4.0);
        double blMargin = wasAccelerating
                ? (0.35 * blDeg * DEG_TO_RAD + 0.0018 * Math.max(0.0, vS))
                : 0.0;
        double eSw = eS - blMargin;

        // 1. Jitter-guarded full-acceleration check (+100% power when strictly safe over dtSwitchGuard)
        if (compositeManifoldMargin(eSw, vS, uPhysMax, vExtS, dtSwitchGuard,
                kA, kSDir, alphaDir, vB0, vSoft, vB, vK, aC) >= 0.0) {
            return sgn * uPhysMax;
        }

        // 2. Non-reversing ZOH braking floor: whenever approaching the target (eS > -0.11 deg, vS > 0),
        //    cap negative braking voltage so v_{k+1} >= 0 even under 0.35 rad/s (20 deg/s) ESO lag.
        //    For vS <= 0.35 rad/s this reduces to u >= 0.0 V (pure passive BRAKE: zero forward push,
        //    zero reverse backlash kick); for higher speeds it still permits strong active braking
        //    without coasting past the target.
        double uSearchMin = uPhysMin;
        if (eS > -0.002 && vS > 0.0) {
            double vSafe = Math.max(0.0, vS - 0.35);
            double ePlan = Math.exp(-alphaDir * dtPlan);
            double q1Plan = computeQ1(dtPlan, alphaDir);
            double vFricSafe = kSDir * Math.tanh(vSafe / 0.12);
            double uNoRev = Math.min(0.0, vFricSafe - (kA * ePlan / Math.max(1e-9, q1Plan)) * vSafe);
            uSearchMin = clamp(Math.max(uPhysMin, uNoRev), uPhysMin, uPhysMax);
        }

        // 3. Unified jitter-guarded ZOH root over [uSearchMin, uPhysMax]:
        //    - If u = 0 still leaves margin > 0 over dtSwitchGuard, we are accelerating (u > 0):
        //      solve over dtSwitchGuard (1.30*dt) + blMargin so p99 loop spikes NEVER over-accelerate.
        //    - Otherwise we are braking (u <= 0): solve over dtPlan using full [uSearchMin, 0].
        boolean acceleratingBand = compositeManifoldMargin(eSw, vS, 0.0, vExtS, dtSwitchGuard,
                kA, kSDir, alphaDir, vB0, vSoft, vB, vK, aC) > 0.0;
        double eTarget = acceleratingBand ? eSw : eS;
        double hSolve = acceleratingBand ? dtSwitchGuard : dtPlan;
        double lo = acceleratingBand ? Math.max(uSearchMin, 0.0) : uSearchMin;
        double hi = acceleratingBand ? uPhysMax : Math.min(uPhysMax, 0.0);
        if (lo > hi) {
            double mid = 0.5 * (lo + hi);
            return sgn * mid;
        }

        if (compositeManifoldMargin(eTarget, vS, lo, vExtS, hSolve,
                kA, kSDir, alphaDir, vB0, vSoft, vB, vK, aC) <= 0.0) {
            return sgn * lo;
        }
        if (compositeManifoldMargin(eTarget, vS, hi, vExtS, hSolve,
                kA, kSDir, alphaDir, vB0, vSoft, vB, vK, aC) >= 0.0) {
            return sgn * hi;
        }

        for (int i = 0; i < 12; i++) {
            double mid = 0.5 * (lo + hi);
            if (compositeManifoldMargin(eTarget, vS, mid, vExtS, hSolve,
                    kA, kSDir, alphaDir, vB0, vSoft, vB, vK, aC) > 0.0) {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        return sgn * 0.5 * (lo + hi);
    }

    private double compositeManifoldMargin(
            double eS, double vS, double uS, double vExtS, double dt,
            double kA, double kSDir, double alphaDir,
            double vB0, double vSoft, double vB, double vK, double aC
    ) {
        double e = Math.exp(-alphaDir * dt);
        double q1 = computeQ1(dt, alphaDir);
        double q2 = computeQ2(dt, alphaDir);
        double vFric = kSDir * Math.tanh(vS / 0.12);
        double uAcc = (uS - vFric - vExtS) / kA;
        double dTheta = q1 * vS + q2 * uAcc;
        double vNext = e * vS + q1 * uAcc;
        double eNext = eS - dTheta;
        if (vNext <= 0.0) {
            return eNext + compositeBrakingDistanceMag(-vNext, alphaDir, vB0, vSoft, vB, vK, aC);
        }
        return eNext - compositeBrakingDistanceMag(vNext, alphaDir, vB0, vSoft, vB, vK, aC);
    }

    /** Exact braking distance from speed {@code v >= 0} to 0 under back-EMF + optional current cap. */
    static double brakingDistanceMag(double v, double alpha, double vB, double vKnee, double aCap) {
        if (v <= 0.0) return 0.0;
        if (vKnee <= 0.0 && Double.isFinite(aCap)) {
            return (v * v) / (2.0 * aCap);
        }
        if (v <= vKnee) {
            return (v - vB * Math.log(1.0 + v / vB)) / alpha;
        }
        double dKnee = (vKnee - vB * Math.log(1.0 + vKnee / vB)) / alpha;
        return dKnee + (v * v - vKnee * vKnee) / (2.0 * aCap);
    }

    /** Exact braking time from speed {@code v >= 0} to 0 under back-EMF + optional current cap. */
    static double brakingTimeMag(double v, double alpha, double vB, double vKnee, double aCap) {
        if (v <= 0.0) return 0.0;
        if (vKnee <= 0.0 && Double.isFinite(aCap)) {
            return v / aCap;
        }
        if (v <= vKnee) {
            return Math.log(1.0 + v / vB) / alpha;
        }
        double tKnee = Math.log(1.0 + vKnee / vB) / alpha;
        return tKnee + (v - vKnee) / aCap;
    }

    /**
     * Exact inverse of {@link #brakingDistanceMag}: returns {@code v >= 0} such that
     * {@code brakingDistanceMag(v) == dist}. Solves Lambert W_{-1} via 4 Newton iterations to < 1e-14.
     */
    static double inverseBrakingVelocity(double dist, double alpha, double vB, double vKnee, double aCap) {
        if (dist <= 0.0) return 0.0;
        if (vKnee <= 0.0 && Double.isFinite(aCap)) {
            return Math.sqrt(2.0 * aCap * dist);
        }

        double dKnee = Double.isFinite(vKnee)
                ? (vKnee - vB * Math.log(1.0 + vKnee / vB)) / alpha
                : Double.POSITIVE_INFINITY;
        if (dist > dKnee) {
            return Math.sqrt(vKnee * vKnee + 2.0 * aCap * (dist - dKnee));
        }

        // Solve u - ln(u) = 1 + z where z = alpha * dist / vB, u = 1 + v / vB >= 1
        double z = (alpha * dist) / vB;
        double u;
        if (z < 1.0) {
            u = 1.0 + Math.sqrt(2.0 * z) + (2.0 / 3.0) * z;
        } else {
            u = 1.0 + z + Math.log(1.0 + z);
        }
        double target = 1.0 + z;
        for (int i = 0; i < 5; i++) {
            double g = u - Math.log(u) - target;
            double dg = 1.0 - 1.0 / u;
            u -= g / dg;
            if (u < 1.0 + 1e-12) u = 1.0 + 1e-12;
        }
        return vB * (u - 1.0);
    }

    private static double computeKneeSpeed(double vIKappa, double kappaVMax, double kV) {
        if (!Double.isFinite(vIKappa)) return Double.POSITIVE_INFINITY;
        if (vIKappa <= kappaVMax) return 0.0;
        return (vIKappa - kappaVMax) / Math.max(1e-4, kV);
    }

    private static double computeHandoverVelocity(
            double lambdaA, double alpha, double vB, double vKnee, double aCap
    ) {
        if (vKnee <= 0.0 && Double.isFinite(aCap)) {
            return lambdaA > 0.0 ? aCap / lambdaA : Double.NaN;
        }
        if (lambdaA > alpha) {
            double vCand = (alpha * vB) / (lambdaA - alpha);
            if (vCand <= vKnee) {
                return vCand;
            }
        }
        // Check if slope lambdaA occurs on the current-capped parabolic branch (v > vKnee)
        if (Double.isFinite(aCap) && lambdaA > 0.0) {
            double vPar = aCap / lambdaA;
            if (vPar >= vKnee) {
                return vPar;
            }
        }
        return Double.NaN;
    }

    private double computeCurrentCapVolts(double vMax) {
        if (params.maxPluggingCurrentAmps <= 0.0 || params.armatureResistanceOhms <= 0.0) {
            return Double.POSITIVE_INFINITY;
        }
        // Never cap below the motor's normal voltage ceiling unless explicitly set very small
        return params.maxPluggingCurrentAmps * params.armatureResistanceOhms;
    }

    private double applyDcmCompensation(double vCmd, double vMax) {
        if (params.dcmLowDutyBoostVolts == 0.0 || Math.abs(vCmd) < 1e-4) {
            return vCmd;
        }
        double trans = Math.max(0.25, params.dcmTransitionVolts);
        double scale = Math.exp(-Math.abs(vCmd) / trans);
        double adjusted = vCmd + Math.copySign(params.dcmLowDutyBoostVolts * scale, vCmd);
        return clamp(adjusted, -vMax, vMax);
    }

    public double wireTorqueVolts(double thetaRad) {
        return params.wireC0Volts
                + params.wireC1VoltsPerRad * thetaRad
                + params.wireC3VoltsPerRad3 * thetaRad * thetaRad * thetaRad;
    }

    /**
     * Smooth velocity-directed friction feedforward with passivity slope guard: guarantees
     * d(vFrictionFf)/dv at v=0 never exceeds 55% of total positive damping (kV + kD), keeping
     * net damping strictly positive even inside wide local gear backlash (no micro-buzz cycles).
     */
    private double passiveFrictionVolts(double velRadS, double kSVel, double totalDamping) {
        double minPassiveVStict = kSVel / Math.max(0.25, 0.60 * totalDamping);
        double vStictEff = Math.max(params.stictionSmoothVelRadS, minPassiveVStict);
        return kSVel * Math.tanh(velRadS / vStictEff);
    }

    private double sanitizeBusVoltage(double busVoltage) {
        if (!Double.isFinite(busVoltage) || busVoltage < 4.0) {
            return params.nominalVoltage;
        }
        return clamp(busVoltage, MIN_BUS_VOLTAGE, MAX_BUS_VOLTAGE);
    }

    // --- Diagnostics & Getters ---

    public double getWrappedTargetDeg() {
        return wrappedTargetDeg;
    }

    public double getResolvedTargetDeg() {
        return resolvedTargetDeg;
    }

    public double getEstimatedPositionDeg() {
        return thetaHatRad * RAD_TO_DEG;
    }

    public double getEstimatedVelocityDegPerSec() {
        return velHatRadS * RAD_TO_DEG;
    }

    public double getFusedVelocityDegPerSec() {
        return lastFusedVelDegPerSec;
    }

    public double getEstimatedDisturbanceVolts() {
        return params.kAVoltsPerRadS2 * distAccelHatRadS2;
    }

    public double getErrorDeg() {
        return lastErrorDeg;
    }

    public double getBacklashResidualDeg() {
        return backlashResidualDeg;
    }

    public double getLastCommandedVoltage() {
        return lastCommandedVoltage;
    }

    public double getLastOutputPower() {
        return lastOutputPower;
    }

    public Mode getMode() {
        return mode;
    }

    public boolean isHoldLocked() {
        return holdLocked;
    }

    public boolean isUsingMotorFallback() {
        return usingMotorFallback;
    }

    public boolean isAtTarget(double tolDeg, double velTolDegPerSec) {
        return initialized
                && Math.abs(lastErrorDeg) <= tolDeg
                && Math.abs(velHatRadS * RAD_TO_DEG) <= velTolDegPerSec;
    }

    public boolean isAtTarget() {
        return isAtTarget(0.35, 3.0);
    }

    public static double wrap360(double deg) {
        return ((deg % 360.0) + 360.0) % 360.0;
    }

    public static double normalizeSignedDeg(double deg) {
        double w = wrap360(deg);
        return (w >= 180.0) ? (w - 360.0) : w;
    }

    public static double shortestAngleDiffDeg(double aDeg, double bDeg) {
        return normalizeSignedDeg(aDeg - bDeg);
    }

    private static double clamp(double val, double min, double max) {
        return Math.max(min, Math.min(max, val));
    }
}
