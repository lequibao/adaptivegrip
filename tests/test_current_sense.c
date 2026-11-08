#include "ag_test.h"
#include "current/current_sense.h"

void Test_CurrentSense(void)
{
    TEST_SUITE("current_sense");
    ag_config_t cfg;
    Config_LoadDefaults(&cfg, AG_MOTOR_TYPE_STEPPER_BIPOLAR);
    cfg.current_sense.amplifier_gain_v_per_v = 4.0f;
    cfg.current_sense.amplifier_offset_v     = 1.65f;
    cfg.current_sense.shunt_resistance_ohm   = 0.1f;
    cfg.current_sense.offset_cal_samples     = 16u;
    cfg.current_sense.offset_cal_tolerance_a = 0.2f;
    cfg.current_sense.max_phase_current_a    = 2.0f;

    current_sense_t cs;
    CurrentSense_Init(&cs, &cfg.current_sense, 50e-6f);

    /* 1 A -> 0.1 V shunt -> 0.4 V after gain -> 2.05 V -> 2.05/3.3*4095 = 2544 counts */
    uint16_t raw_1a = CurrentSense_AmpsToRaw(&cs, 0u, 1.0f);
    CHECK(raw_1a >= 2543 && raw_1a <= 2545);
    CHECK_NEAR(CurrentSense_RawToAmps(&cs, 0u, raw_1a), 1.0f, 0.01);
    CHECK_NEAR(CurrentSense_RawToAmps(&cs, 0u, 2048u), 0.0f, 0.02);   /* mid rail ~ zero */
    /* full scale: 1.65 V headroom / (0.4 V/A) = 4.125 A */
    CHECK_NEAR(cs.full_scale_amps, 4.125f, 0.01);

    /* offset calibration with a 20-count offset error */
    CurrentSense_StartOffsetCal(&cs);
    uint16_t raw[2] = { 2068u, 2028u };
    bool done = false;
    for (int k = 0; k < 16 && !done; k++) { done = CurrentSense_OffsetCalStep(&cs, raw, 2u); }
    CHECK(done);
    CHECK(CurrentSense_CalOk(&cs));
    CHECK_NEAR(CurrentSense_RawToAmps(&cs, 0u, 2068u), 0.0f, 1e-4);
    CHECK_NEAR(CurrentSense_RawToAmps(&cs, 1u, 2028u), 0.0f, 1e-4);

    /* calibration failure when the offset is absurd */
    CurrentSense_StartOffsetCal(&cs);
    uint16_t bad[2] = { 3500u, 2048u };
    done = false;
    for (int k = 0; k < 16 && !done; k++) { done = CurrentSense_OffsetCalStep(&cs, bad, 2u); }
    CHECK(done);
    CHECK(!CurrentSense_CalOk(&cs));

    /* polarity */
    CurrentSense_SetPolarity(&cs, 1u, -1.0f);
    CHECK(CurrentSense_RawToAmps(&cs, 1u, 3000u) < 0.0f);

    /* overcurrent */
    float amps[3] = { 0.5f, -2.5f, 0.0f };
    CHECK(CurrentSense_Overcurrent(&cs, amps, 3u));
    amps[1] = -1.9f;
    CHECK(!CurrentSense_Overcurrent(&cs, amps, 3u));

    /* power */
    CHECK_NEAR(CurrentSense_ShuntPowerW(&cs, 2.0f), 0.4f, 1e-6);
    CHECK_NEAR(CurrentSense_ShuntVoltage(&cs, 3.0f), 0.3f, 1e-6);

    /* unipolar chain (no amplifier, no offset): 0.4 V -> 4 A full scale */
    cfg.current_sense.amplifier_gain_v_per_v = 1.0f;
    cfg.current_sense.amplifier_offset_v     = 0.0f;
    CurrentSense_Init(&cs, &cfg.current_sense, 50e-6f);
    CHECK_NEAR(cs.full_scale_amps, 33.0f, 0.1);   /* 3.3 V / 0.1 ohm */
    CHECK_NEAR(CurrentSense_RawToAmps(&cs, 0u, 496u), 4.0f, 0.02);
}
