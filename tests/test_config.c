#include "ag_test.h"
#include "system/config.h"
#include "gripper/load_estimator.h"

void Test_Config(void)
{
    TEST_SUITE("config");
    ag_config_t cfg;
    uint32_t unknowns = 0u;

    Config_LoadDefaults(&cfg, AG_MOTOR_TYPE_STEPPER_BIPOLAR);
    CHECK(Config_Validate(&cfg, &unknowns) == 0u);
    CHECK((unknowns & AG_UNKNOWN_SHUNT_RATING) != 0u);
    CHECK((unknowns & AG_UNKNOWN_MOTOR_RL) != 0u);
    CHECK((unknowns & AG_UNKNOWN_MOTOR_KT) != 0u);
    CHECK(cfg.control.current_kp > 0.0f && cfg.control.current_ki > 0.0f);
    CHECK_NEAR(cfg.control.current_kp, cfg.motor.phase_inductance_h * 2.0f * 3.14159f * 500.0f, 1e-3);

    /* shunt rating drives the RMS limit: 1 W, 50 % derating, 0.1 ohm -> 2.236 A; a 5 A request is clipped */
    cfg.current_sense.shunt_power_rating_w = 1.0f;
    cfg.limits.max_rms_current_a = 5.0f;
    Config_Derive(&cfg);
    CHECK_NEAR(Config_ShuntCurrentLimitA(&cfg.current_sense), 2.2360f, 1e-3);
    CHECK_NEAR(cfg.limits.max_rms_current_a, 2.2360f, 1e-3);
    CHECK(Config_Validate(&cfg, &unknowns) == 0u);
    CHECK((unknowns & AG_UNKNOWN_SHUNT_RATING) == 0u);

    /* Kt known -> flux linkage derived; stepper: lambda = Kt / N_r */
    cfg.motor.kt_nm_per_a = 0.2f;
    cfg.motor.flux_linkage_wb = 0.0f;
    Config_Derive(&cfg);
    CHECK_NEAR(cfg.motor.flux_linkage_wb, 0.2f / 50.0f, 1e-6);

    /* BLDC: lambda = Kt / (1.5 p) */
    ag_config_t b;
    Config_LoadDefaults(&b, AG_MOTOR_TYPE_BLDC);
    b.motor.kt_nm_per_a = 0.105f;
    b.motor.pole_pairs = 7u;
    Config_Derive(&b);
    CHECK_NEAR(b.motor.flux_linkage_wb, 0.105f / 10.5f, 1e-6);
    CHECK(b.current_sense.channel_count == 3u);
    CHECK(Config_Validate(&b, &unknowns) == 0u);

    /* invalid: approach current above the limit */
    b.grip.approach_current_a = 10.0f;
    CHECK((Config_Validate(&b, &unknowns) & AG_FAULT_CONFIG) != 0u);

    /* A jaw on a screw: 1.25 mm per motor turn, 30 mm from open to closed, mapped onto the 1.2 rad finger range. */
    ag_config_t v;
    Config_LoadDefaults(&v, AG_MOTOR_TYPE_BLDC);
    v.motor.kt_nm_per_a = 0.0368f;
    float ratio_before = v.mechanics.motor_to_finger_ratio;
    Config_SetScrewJaw(&v, 0.0f, 30.0e-3f, 0.3f);            /* nonsense is ignored */
    CHECK(v.mechanics.motor_to_finger_ratio == ratio_before);
    CHECK(v.mechanics.jaw_m_per_rad == 0.0f);
    Config_SetScrewJaw(&v, 1.25e-3f, 30.0e-3f, 0.3f);
    Config_Derive(&v);
    CHECK(Config_Validate(&v, &unknowns) == 0u);
    CHECK_NEAR(v.mechanics.jaw_m_per_rad, 30.0e-3f / v.mechanics.finger_max_angle_rad, 1e-7);
    /* one motor turn moves the jaw by the lead; the whole travel is 24 turns */
    CHECK_NEAR(6.2831853f / v.mechanics.motor_to_finger_ratio * v.mechanics.jaw_m_per_rad, 1.25e-3f, 1e-7);
    CHECK_NEAR(v.mechanics.finger_max_angle_rad * v.mechanics.motor_to_finger_ratio / 6.2831853f, 24.0f, 1e-3);
    /* and the gripper's own force model gives the screw equation: torque = F * lead / (2 pi * efficiency) */
    v.motor.params_verified = true;
    v.mechanics.geometry_verified = true;
    CHECK_NEAR(LoadEstimator_TorqueForForce(&v, 10.0f), 10.0f * 1.25e-3f / (6.2831853f * 0.3f), 1e-6);

    /* A finger on a pivot behind 30:1 gears, pad 48 mm out, 69 degrees of swing (mechanism/finger). */
    ag_config_t g;
    Config_LoadDefaults(&g, AG_MOTOR_TYPE_BLDC);
    g.motor.kt_nm_per_a = 0.0368f;
    Config_SetGearedFinger(&g, 0.5f, 0.048f, 1.204f, 0.8f);      /* a ratio below 1 is nonsense: ignored */
    CHECK(g.mechanics.motor_to_finger_ratio == 1.0f);
    Config_SetGearedFinger(&g, 30.0f, 0.048f, 1.204f, 0.8f);
    Config_Derive(&g);
    CHECK(Config_Validate(&g, &unknowns) == 0u);
    CHECK_NEAR(g.mechanics.finger_max_angle_rad * g.mechanics.motor_to_finger_ratio, 36.12f, 0.01);   /* motor rad */
    CHECK(g.limits.max_finger_angle_rad > g.mechanics.finger_max_angle_rad);
    g.motor.params_verified = true;
    g.mechanics.geometry_verified = true;
    /* 5.5 N at the pad needs 5.5 * 0.048 / (30 * 0.8) = 11 mNm at the motor, i.e. 0.3 A */
    CHECK_NEAR(LoadEstimator_TorqueForForce(&g, 5.52f), 0.01104f, 1e-5);
    CHECK_NEAR(LoadEstimator_CurrentForTorque(&g, LoadEstimator_TorqueForForce(&g, 5.52f)), 0.300f, 0.001);

    /* The estimator's minimum speed follows the approach current both ways: 3 x uncertainty x R x I / flux. It
     * used to be raised only, so one high setting switched the estimator off for the rest of the session. */
    ag_config_t f;
    Config_LoadDefaults(&f, AG_MOTOR_TYPE_BLDC);
    f.motor.kt_nm_per_a = 0.0368f;
    f.motor.pole_pairs = 7u;
    f.motor.phase_resistance_ohm = 3.9f;
    f.motor.flux_linkage_wb = 0.0f;
    f.grip.approach_current_a = 0.3f;
    Config_Derive(&f);
    float floor_low = f.motor.bemf_speed_floor_rad_s;
    CHECK_NEAR(floor_low, 3.0f * 0.1f * 3.9f * 0.3f / f.motor.flux_linkage_wb, 0.5);
    f.grip.approach_current_a = 0.6f;
    Config_Derive(&f);
    CHECK_NEAR(f.motor.bemf_speed_floor_rad_s, 2.0f * floor_low, 0.5);
    f.grip.approach_current_a = 0.3f;
    Config_Derive(&f);
    CHECK_NEAR(f.motor.bemf_speed_floor_rad_s, floor_low, 0.5);
    f.motor.resistance_uncertainty = 0.05f;                 /* R known twice as well: half the floor */
    Config_Derive(&f);
    CHECK_NEAR(f.motor.bemf_speed_floor_rad_s, 0.5f * floor_low, 0.5);
    f.grip.approach_current_a = 0.0f;                       /* never below the base value */
    Config_Derive(&f);
    CHECK_NEAR(f.motor.bemf_speed_floor_rad_s, f.motor.bemf_speed_floor_base_rad_s, 1e-3);

    /* rl_measured clears the R/L unknown */
    cfg.motor.rl_measured = true;
    Config_Validate(&cfg, &unknowns);
    CHECK((unknowns & AG_UNKNOWN_MOTOR_RL) == 0u);
}
