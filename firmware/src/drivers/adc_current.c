/**
 * @file adc_current.c
 * @brief See adc_current.h.
 */
#include "drivers/adc_current.h"

void AdcCurrent_Init(adc_current_t *ac, const ag_config_t *cfg, float loop_dt, float vbus_divider_ratio)
{
    ac->cfg = cfg;
    CurrentSense_Init(&ac->cs, &cfg->current_sense, loop_dt);

    /* Physical polarity per topology. Low-side shunts read negative for current flowing into the motor. */
    switch (cfg->current_sense.topology)
    {
        case AG_SENSE_LOW_SIDE_PER_LEG:
            if (cfg->motor_type == AG_MOTOR_TYPE_BLDC)
            {
                /* A bare low-side shunt reads -I. A driver-integrated amplifier has its own sign convention:
                 * AG_CFG_SENSE_POLARITY (+1 / -1) selects it at build time. */
#ifdef AG_CFG_SENSE_POLARITY
                const float polarity = (AG_CFG_SENSE_POLARITY);
#else
                const float polarity = -1.0f;
#endif
                for (uint8_t ch = 0; ch < 3u; ch++)
                {
                    CurrentSense_SetPolarity(&ac->cs, ch, polarity);
                }
            }
            else if (cfg->current_sense.channel_count >= 4u)
            {
                /* H-bridge A: ch0 = leg1 (reads -I_A), ch1 = leg2 (reads +I_A); same for B on ch2/ch3. */
                CurrentSense_SetPolarity(&ac->cs, 0u, -1.0f);
                CurrentSense_SetPolarity(&ac->cs, 1u, 1.0f);
                CurrentSense_SetPolarity(&ac->cs, 2u, -1.0f);
                CurrentSense_SetPolarity(&ac->cs, 3u, 1.0f);
            }
            else
            {
                /* One low-side shunt per bridge (leg 1 of A on ch0, leg 1 of B on ch1): both read -I. */
                CurrentSense_SetPolarity(&ac->cs, 0u, -1.0f);
                CurrentSense_SetPolarity(&ac->cs, 1u, -1.0f);
            }
            break;
        case AG_SENSE_INLINE_BIDIRECTIONAL:
        case AG_SENSE_BRIDGE_RETURN_UNSIGNED:
        default:
            break;
    }

    for (uint8_t ch = 0; ch < AG_HAL_MAX_SENSE_CHANNELS; ch++)
    {
        ac->amps[ch] = 0.0f;
    }
    ac->phase.a = ac->phase.b = ac->phase.c = 0.0f;

    float full_scale = (float) cfg->current_sense.adc_full_scale;
    ac->vbus_measured        = (vbus_divider_ratio > 0.0f);
    ac->vbus_volts_per_count = ac->vbus_measured ? (cfg->current_sense.adc_reference_v / full_scale * vbus_divider_ratio) : 0.0f;
    ac->vbus_v               = cfg->limits.vbus_nominal_v;
    AG_LPF_Init(&ac->vbus_filter, 200.0f, loop_dt);
    AG_LPF_Reset(&ac->vbus_filter, ac->vbus_v);
    ac->overcurrent   = false;
    ac->over_count    = 0u;
    ac->common_mode_a = 0.0f;
    ac->common_mode_peak_a = 0.0f;
    ac->discarded_leg = 3u;
}

static void AdcCurrent_Bldc(adc_current_t *ac, const power_stage_t *ps, uint8_t count)
{
    float ia = ac->amps[0];
    float ib = ac->amps[1];
    float ic = (count >= 3u) ? ac->amps[2] : -(ia + ib);
    ac->discarded_leg = 3u;

    if (count >= 3u)
    {
        /* The leg with the highest duty has the shortest low-side window; if it is shorter than the configured
         * minimum its sample is unreliable: rebuild it from the other two. */
        uint8_t hi = 0u;
        if (ps->duty[1] > ps->duty[hi]) { hi = 1u; }
        if (ps->duty[2] > ps->duty[hi]) { hi = 2u; }
        if (ps->duty[hi] >= ps->duty_max - 1e-4f)
        {
            ac->discarded_leg = hi;
            if (hi == 0u)      { ia = -(ib + ic); }
            else if (hi == 1u) { ib = -(ia + ic); }
            else               { ic = -(ia + ib); }
        }
        else
        {
            /* All three legs measured: whatever they have in common is not current. */
            float cm = (ia + ib + ic) * (1.0f / 3.0f);
            ac->common_mode_a = cm;
            if (AG_Abs(cm) > ac->common_mode_peak_a) { ac->common_mode_peak_a = AG_Abs(cm); }
            if (ac->cfg->current_sense.remove_common_mode)
            {
                ia -= cm;
                ib -= cm;
                ic -= cm;
            }
        }
    }
    ac->phase.a = ia;
    ac->phase.b = ib;
    ac->phase.c = ic;
}

static void AdcCurrent_Stepper(adc_current_t *ac, const power_stage_t *ps, uint8_t count)
{
    switch (ac->cfg->current_sense.topology)
    {
        case AG_SENSE_LOW_SIDE_PER_LEG:
            if (count >= 4u)
            {
                ac->phase.a = 0.5f * (ac->amps[0] + ac->amps[1]);
                ac->phase.b = 0.5f * (ac->amps[2] + ac->amps[3]);
            }
            else
            {
                ac->phase.a = ac->amps[0];
                ac->phase.b = ac->amps[1];
            }
            break;

        case AG_SENSE_BRIDGE_RETURN_UNSIGNED:
            ac->phase.a = AG_Abs(ac->amps[0]) * ps->phase_sign[0];
            ac->phase.b = AG_Abs(ac->amps[1]) * ps->phase_sign[1];
            break;

        case AG_SENSE_INLINE_BIDIRECTIONAL:
        default:
            ac->phase.a = ac->amps[0];
            ac->phase.b = ac->amps[1];
            break;
    }
    ac->phase.c = 0.0f;
}

void AdcCurrent_Process(adc_current_t *ac, const ag_hal_adc_frame_t *frame, const power_stage_t *ps)
{
    uint8_t count = frame->channel_count;
    if (count > ac->cfg->current_sense.channel_count)
    {
        count = ac->cfg->current_sense.channel_count;
    }
    CurrentSense_Convert(&ac->cs, frame->raw, count, ac->amps);

    if (ac->cfg->motor_type == AG_MOTOR_TYPE_BLDC)
    {
        AdcCurrent_Bldc(ac, ps, count);
    }
    else
    {
        AdcCurrent_Stepper(ac, ps, count);
    }

    float check[3] = { ac->phase.a, ac->phase.b, ac->phase.c };
    uint8_t need = (ac->cfg->current_sense.overcurrent_samples == 0u) ? 1u : ac->cfg->current_sense.overcurrent_samples;
    if (CurrentSense_Overcurrent(&ac->cs, check, 3u))
    {
        if (ac->over_count < 255u) { ac->over_count++; }
    }
    else
    {
        ac->over_count = 0u;
    }
    ac->overcurrent = (ac->over_count >= need) || frame->hw_overcurrent;

    if (ac->vbus_measured)
    {
        float v = (float) frame->vbus_raw * ac->vbus_volts_per_count;
        ac->vbus_v = AG_LPF_Update(&ac->vbus_filter, v);
    }
}

void AdcCurrent_StartOffsetCal(adc_current_t *ac)
{
    CurrentSense_StartOffsetCal(&ac->cs);
}

bool AdcCurrent_OffsetCalStep(adc_current_t *ac, const ag_hal_adc_frame_t *frame)
{
    uint8_t count = frame->channel_count;
    if (count > ac->cfg->current_sense.channel_count)
    {
        count = ac->cfg->current_sense.channel_count;
    }
    return CurrentSense_OffsetCalStep(&ac->cs, frame->raw, count);
}

bool AdcCurrent_CalOk(const adc_current_t *ac)
{
    return CurrentSense_CalOk(&ac->cs);
}
