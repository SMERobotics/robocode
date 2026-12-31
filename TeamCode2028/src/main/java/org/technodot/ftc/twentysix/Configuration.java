package org.technodot.ftc.twentysix;

import org.technodot.ftc.twentysix.roboctrl.ExtakeController;
import org.technodot.ftc.twentysix.roboctrl.TurretController;

public class Configuration {

    public static double DRIVE_STRAFE_MULTIPLIER = 1.0;
    public static double DRIVE_SPEED_MULTIPLIER = 1.0;

    public static double INTAKE_TRANSFER_POSITION_OPEN = 0.35;
    public static double INTAKE_TRANSFER_POSITION_CLOSED = 0.47;

    public static double INTAKE_FLOWER_POSITION_UP = 0.28;
    public static double INTAKE_FLOWER_POSITION_DOWN = 0.0;

    // =========================================================================
    // TurretController algorithm parameters
    // Calibrated 12/22/2026
    // =========================================================================
    public static boolean TURRET_MOTOR_ENCODER_CONNECTED = true;

    // Physical wiring limits (+/-0.75 rev = +/-270 deg), soft wrap bounds, and CBF barrier
    public static double TURRET_MIN_HARD_LIMIT_DEG = -270.0;
    public static double TURRET_MAX_HARD_LIMIT_DEG = 270.0;
    public static double TURRET_MIN_SOFT_LIMIT_DEG = -255.0;
    public static double TURRET_MAX_SOFT_LIMIT_DEG = 255.0;
    public static double TURRET_BARRIER_LIMIT_DEG = 265.0;

    // Identified plant constants (SI: Volts, rad, s) — multi-run consensus (R^2 = 0.9999, Stage 5 PASS)
    public static double TURRET_KS_STATIC_CW_V = 0.5150;
    public static double TURRET_KS_STATIC_CCW_V = 0.5350;
    public static double TURRET_KS_KINETIC_CW_V = 0.3800;
    public static double TURRET_KS_KINETIC_CCW_V = 0.4000;
    public static double TURRET_KV_CW_V_PER_RAD_S = 1.0706;
    public static double TURRET_KV_CCW_V_PER_RAD_S = 1.0600;
    public static double TURRET_KA_V_PER_RAD_S2 = 0.03620;

    // Cubic wire-loom torque feedforward: V_wire(theta_rad) = c0 + c1*theta + c3*theta^3
    public static double TURRET_WIRE_C0_V = -0.0080;
    public static double TURRET_WIRE_C1_V_PER_RAD = 0.0130;
    public static double TURRET_WIRE_C3_V_PER_RAD3 = 0.00120;

    // Flywheel-speed-scheduled drag delta (per 1000 rad/s of flywheel spin)
    public static double TURRET_FW_DELTA_KV_PER_KRAD_S = 0.0;
    public static double TURRET_FW_DELTA_KS_PER_KRAD_S = 0.0;

    // Electrical / fuse protection & low-duty DCM trim
    public static double TURRET_ARMATURE_RESISTANCE_OHM = 1.30;
    public static double TURRET_MAX_PLUGGING_CURRENT_A = 14.0;
    public static double TURRET_DCM_LOW_DUTY_BOOST_V = 0.0;

    // Closed-loop bandwidth, observer bandwidth, transport lead, braking headroom & collocated damping
    public static double TURRET_TRANSPORT_DELAY_SEC = 0.0022;
    public static double TURRET_BRAKING_KAPPA = 0.835;
    public static double TURRET_OMEGA_N_RAD_S = 23.0;
    public static double TURRET_DAMPING_RATIO = 1.15;
    public static double TURRET_OMEGA_O_RAD_S = 55.2;
    public static double TURRET_COLLOCATED_BLEND = 0.135;

    // Composite Sampled-Data Time-Optimal Control (SD-TOC) parameters
    public static boolean TURRET_ENABLE_SDTOC = true;
    public static double TURRET_BACKLASH_DEG = 0.69;
    public static double TURRET_SDTOC_BETA = 0.55;
    public static double TURRET_SDTOC_VSOFT_RAD_S = 2.80;

    /** Builds a {@link TurretController.Params} instance populated from the calibrated constants above. */
    public static TurretController.Params buildTurretParams() {
        TurretController.Params p = new TurretController.Params();
        p.minHardLimitDeg = TURRET_MIN_HARD_LIMIT_DEG;
        p.maxHardLimitDeg = TURRET_MAX_HARD_LIMIT_DEG;
        p.minSoftLimitDeg = TURRET_MIN_SOFT_LIMIT_DEG;
        p.maxSoftLimitDeg = TURRET_MAX_SOFT_LIMIT_DEG;
        p.barrierLimitDeg = TURRET_BARRIER_LIMIT_DEG;

        p.kSStaticCwVolts = TURRET_KS_STATIC_CW_V;
        p.kSStaticCcwVolts = TURRET_KS_STATIC_CCW_V;
        p.kSKineticCwVolts = TURRET_KS_KINETIC_CW_V;
        p.kSKineticCcwVolts = TURRET_KS_KINETIC_CCW_V;
        p.kVCwVoltsPerRadS = TURRET_KV_CW_V_PER_RAD_S;
        p.kVCcwVoltsPerRadS = TURRET_KV_CCW_V_PER_RAD_S;
        p.kAVoltsPerRadS2 = TURRET_KA_V_PER_RAD_S2;

        p.wireC0Volts = TURRET_WIRE_C0_V;
        p.wireC1VoltsPerRad = TURRET_WIRE_C1_V_PER_RAD;
        p.wireC3VoltsPerRad3 = TURRET_WIRE_C3_V_PER_RAD3;

        p.flywheelDeltaKvPerKRadS = TURRET_FW_DELTA_KV_PER_KRAD_S;
        p.flywheelDeltaKsPerKRadS = TURRET_FW_DELTA_KS_PER_KRAD_S;

        p.armatureResistanceOhms = TURRET_ARMATURE_RESISTANCE_OHM;
        p.maxPluggingCurrentAmps = TURRET_MAX_PLUGGING_CURRENT_A;
        p.dcmLowDutyBoostVolts = TURRET_DCM_LOW_DUTY_BOOST_V;

        p.transportDelaySec = TURRET_TRANSPORT_DELAY_SEC;
        p.brakingHeadroomKappa = TURRET_BRAKING_KAPPA;
        p.omegaN = TURRET_OMEGA_N_RAD_S;
        p.dampingRatio = TURRET_DAMPING_RATIO;
        p.omegaO = TURRET_OMEGA_O_RAD_S;
        p.collocatedBlend = TURRET_COLLOCATED_BLEND;

        p.enableSdToc = TURRET_ENABLE_SDTOC;
        p.measuredBacklashDeg = TURRET_BACKLASH_DEG;
        p.sdTocBrakingBeta = TURRET_SDTOC_BETA;
        p.sdTocSoftLandingVelRadS = TURRET_SDTOC_VSOFT_RAD_S;
        return p;
    }

    // =========================================================================
    // ExtakeController parameters
    // Calibrated 12/23/2026
    // =========================================================================
    public static double EXTAKE_TICKS_PER_REV = 28.0;

    // Stage 1: Electrical-free FLOAT coast-down drag ratios (rad/s^2, 1/s, 1/rad)
    public static double EXTAKE_COAST_C0_RAD_S2 = 43.300;
    public static double EXTAKE_COAST_C1_PER_SEC = 0.0900;
    public static double EXTAKE_COAST_C2_PER_RAD = 0.0;

    // Stage 2A: Pure-CCM electrical & inertial constants (SI: V, rad, s, Ohm)
    public static double EXTAKE_KA_V_PER_RAD_S2 = 0.04725;
    public static double EXTAKE_KE_V_PER_RAD_S = 0.01902;
    public static double EXTAKE_VBRUSH_V = 0.905;
    public static double EXTAKE_ARMATURE_OHM = 1.15;
    public static double EXTAKE_BATTERY_OHM = 0.164;

    // Stage 2B & 3A: VNH5050 CCM/DCM actuator & braking model (0 A = belt-safe FLOAT coast;
    // Runs 3, 4 & 8 verified 6.0 A active plugging at Vd_rev~0.02 V with slip=false -> ~390 ms decel)
    public static double EXTAKE_DCM_GAMMA = 2.20;
    public static double EXTAKE_DIODE_DROP_V = 0.72;
    public static boolean EXTAKE_DCM_FAST_DECAY = false;
    public static double EXTAKE_REV_BRAKE_DIODE_V = 0.02;

    // Timing, current caps & empirical 28-CPR noise model
    public static double EXTAKE_TRANSPORT_DELAY_SEC = 0.0055;
    public static double EXTAKE_MAX_ACCEL_CURRENT_A = 14.0;
    public static double EXTAKE_MAX_BRAKE_CURRENT_A = 6.0;
    public static double EXTAKE_BULK_JITTER_SEC = 0.00026;
    public static double EXTAKE_HALL_NOISE_RAD = 0.020;

    // Stage 4: Adaptive-Q EKF, Scalar-DARE LQR & hysteretic switching thresholds
    public static double EXTAKE_Q_VEL_QUIET = 25.0;
    public static double EXTAKE_Q_DIST_QUIET = 120.0;
    public static double EXTAKE_Q_VEL_IMPACT = 1_500.0;
    public static double EXTAKE_LQR_QE = 1.0;
    public static double EXTAKE_LQR_RU = 22.5;
    public static double EXTAKE_LANDING_POLE = 0.18;
    public static double EXTAKE_OVERSHOOT_GUARD_RAD_S = 1.15;
    public static double EXTAKE_HOLD_ENTER_RAD_S = 3.0;
    public static double EXTAKE_HOLD_EXIT_RAD_S = 14.0;
    public static double EXTAKE_BRAKE_ENGAGE_RAD_S = 21.0;
    public static double EXTAKE_BRAKE_RELEASE_RAD_S = 7.4;

    // Stage 3B & 5: Optional turret gyroscopic drag & transfer shot-feed preview
    // Tuned from 8 real shots across 2 sessions: -38 t/s crossing at ~228 +- 8 ms -> physical touch ~208 ms,
    // leading by ~14 ms (transport + current ramp) gives 0.194 s delay; single-ball drop ~97 t/s over ~45 ms.
    public static double EXTAKE_TURRET_DELTA_DRAG_PER_RAD_S = 0.0;
    public static double EXTAKE_SHOT_FEED_BOOST_V = 3.00;
    public static double EXTAKE_SHOT_FEED_PULSE_SEC = 0.045;
    public static double EXTAKE_SHOT_FEED_DELAY_SEC = 0.194;

    /** Builds an {@link ExtakeController.Params} instance populated from the calibrated constants above. */
    public static ExtakeController.Params buildExtakeParams() {
        ExtakeController.Params p = new ExtakeController.Params();
        p.ticksPerRev = EXTAKE_TICKS_PER_REV;

        p.coastC0RadS2 = EXTAKE_COAST_C0_RAD_S2;
        p.coastC1PerSec = EXTAKE_COAST_C1_PER_SEC;
        p.coastC2PerRad = EXTAKE_COAST_C2_PER_RAD;

        p.kAVoltsPerRadS2 = EXTAKE_KA_V_PER_RAD_S2;
        p.kEVoltsPerRadS = EXTAKE_KE_V_PER_RAD_S;
        p.vBrushVolts = EXTAKE_VBRUSH_V;
        p.armatureResistanceOhms = EXTAKE_ARMATURE_OHM;
        p.batteryResistanceOhms = EXTAKE_BATTERY_OHM;

        p.dcmGamma = EXTAKE_DCM_GAMMA;
        p.diodeDropVolts = EXTAKE_DIODE_DROP_V;
        p.dcmFastDecay = EXTAKE_DCM_FAST_DECAY;
        p.reverseBrakeDiodeDropVolts = EXTAKE_REV_BRAKE_DIODE_V;

        p.transportDelaySec = EXTAKE_TRANSPORT_DELAY_SEC;
        p.maxAccelCurrentAmps = EXTAKE_MAX_ACCEL_CURRENT_A;
        p.maxBrakeCurrentAmps = EXTAKE_MAX_BRAKE_CURRENT_A;
        p.bulkTimestampJitterSec = EXTAKE_BULK_JITTER_SEC;
        p.hallNoiseRad = EXTAKE_HALL_NOISE_RAD;

        p.qVelQuietRadS2PerS = EXTAKE_Q_VEL_QUIET;
        p.qDistQuietRadS4PerS = EXTAKE_Q_DIST_QUIET;
        p.qVelImpactRadS2PerS = EXTAKE_Q_VEL_IMPACT;
        p.lqrQe = EXTAKE_LQR_QE;
        p.lqrRu = EXTAKE_LQR_RU;
        p.landingPole = EXTAKE_LANDING_POLE;
        p.overshootGuardRadS = EXTAKE_OVERSHOOT_GUARD_RAD_S;
        p.holdEnterTolRadS = EXTAKE_HOLD_ENTER_RAD_S;
        p.holdExitTolRadS = EXTAKE_HOLD_EXIT_RAD_S;
        p.brakeEngageTolRadS = EXTAKE_BRAKE_ENGAGE_RAD_S;
        p.brakeReleaseTolRadS = EXTAKE_BRAKE_RELEASE_RAD_S;

        p.turretDeltaDragPerRadS = EXTAKE_TURRET_DELTA_DRAG_PER_RAD_S;
        p.shotFeedBoostVolts = EXTAKE_SHOT_FEED_BOOST_V;
        p.shotFeedPulseSec = EXTAKE_SHOT_FEED_PULSE_SEC;
        p.shotFeedDelaySec = EXTAKE_SHOT_FEED_DELAY_SEC;
        return p;
    }
}
