#include "ag_test.h"
#include "system/config.h"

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

    /* rl_measured clears the R/L unknown */
    cfg.motor.rl_measured = true;
    Config_Validate(&cfg, &unknowns);
    CHECK((unknowns & AG_UNKNOWN_MOTOR_RL) == 0u);
}
