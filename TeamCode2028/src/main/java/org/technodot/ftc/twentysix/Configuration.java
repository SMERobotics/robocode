package org.technodot.ftc.twentysix;

import org.technodot.ftc.twentysix.roboctrl.TurretController;

public class Configuration {

    public static double DRIVE_STRAFE_MULTIPLIER = 1.0;
    public static double DRIVE_SPEED_MULTIPLIER = 1.0;

    public static double INTAKE_TRANSFER_POSITION_OPEN = 0.32;
    public static double INTAKE_TRANSFER_POSITION_CLOSED = 0.46;

    public static double INTAKE_FLOWER_POSITION_UP = 0.28;
    public static double INTAKE_FLOWER_POSITION_DOWN = 0.0;

    // =========================================================================
    // Turret Damped-PTOS + ESO Controller Parameters
    // Replace these defaults with the output block from CalibrateTurretController.
    // =========================================================================
    public static boolean TURRET_MOTOR_ENCODER_CONNECTED = true;

    // Physical wiring limits (+/-0.75 rev = +/-270 deg), soft wrap bounds, and CBF barrier
    public static double TURRET_MIN_HARD_LIMIT_DEG = -270.0;
    public static double TURRET_MAX_HARD_LIMIT_DEG = 270.0;
    public static double TURRET_MIN_SOFT_LIMIT_DEG = -255.0;
    public static double TURRET_MAX_SOFT_LIMIT_DEG = 255.0;
    public static double TURRET_BARRIER_LIMIT_DEG = 265.0;

    // Identified plant constants (SI: Volts, rad, s) — populated from tightened-mesh calibration
    public static double TURRET_KS_STATIC_CW_V = 0.6023;
    public static double TURRET_KS_STATIC_CCW_V = 0.6234;
    public static double TURRET_KS_KINETIC_CW_V = 0.3759;
    public static double TURRET_KS_KINETIC_CCW_V = 0.4045;
    public static double TURRET_KV_CW_V_PER_RAD_S = 1.0712;
    public static double TURRET_KV_CCW_V_PER_RAD_S = 1.0569;
    public static double TURRET_KA_V_PER_RAD_S2 = 0.03512;

    // Cubic wire-loom torque feedforward: V_wire(theta_rad) = c0 + c1*theta + c3*theta^3
    public static double TURRET_WIRE_C0_V = 0.0;
    public static double TURRET_WIRE_C1_V_PER_RAD = 0.0;
    public static double TURRET_WIRE_C3_V_PER_RAD3 = 0.0;

    // Flywheel-speed-scheduled drag delta (per 1000 rad/s of flywheel spin)
    public static double TURRET_FW_DELTA_KV_PER_KRAD_S = 0.0;
    public static double TURRET_FW_DELTA_KS_PER_KRAD_S = 0.0;

    // Electrical / fuse protection & low-duty DCM trim
    public static double TURRET_ARMATURE_RESISTANCE_OHM = 1.30;
    public static double TURRET_MAX_PLUGGING_CURRENT_A = 14.0;
    public static double TURRET_DCM_LOW_DUTY_BOOST_V = 0.0;

    // Closed-loop bandwidth, observer bandwidth, transport lead, braking headroom & collocated damping
    public static double TURRET_TRANSPORT_DELAY_SEC = 0.008;
    public static double TURRET_BRAKING_KAPPA = 0.84;
    public static double TURRET_OMEGA_N_RAD_S = 21.0;
    public static double TURRET_DAMPING_RATIO = 1.08;
    public static double TURRET_OMEGA_O_RAD_S = 50.0;
    public static double TURRET_COLLOCATED_BLEND = 0.135;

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
        return p;
    }
}
