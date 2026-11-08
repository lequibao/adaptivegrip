/**
 * @file current_sense.c
 * @brief See current_sense.h.
 */
#include "current/current_sense.h"
#include "math/ag_math.h"

void CurrentSense_Init(current_sense_t *cs, const ag_current_sense_cfg_t *cfg, float loop_dt)
{
    cs->cfg = cfg;

    float full_scale = (cfg->adc_full_scale == 0u) ? 4095.0f : (float) cfg->adc_full_scale;
    float gain       = (cfg->amplifier_gain_v_per_v <= 0.0f) ? 1.0f : cfg->amplifier_gain_v_per_v;
    float rshunt     = (cfg->shunt_resistance_ohm <= 0.0f) ? 0.1f : cfg->shunt_resistance_ohm;

    cs->volts_per_count = cfg->adc_reference_v / full_scale;
    cs->amps_per_count  = cs->volts_per_count / (gain * rshunt);

    float nominal_offset_counts = cfg->amplifier_offset_v / cs->volts_per_count;
    for (uint8_t ch = 0; ch < AG_HAL_MAX_SENSE_CHANNELS; ch++)
    {
        cs->offset_counts[ch] = nominal_offset_counts;
        cs->polarity[ch]      = 1.0f;
        cs->last_amps[ch]     = 0.0f;
        cs->power_w[ch]       = 0.0f;
        cs->cal_sum[ch]       = 0u;
    }

    /* Thermal time constant of a small shunt is seconds; 0.5 Hz filter on the dissipation estimate. */
    float tau = 1.0f / (AG_TWO_PI * 0.5f);
    cs->power_filter_alpha = (loop_dt > 0.0f) ? loop_dt / (tau + loop_dt) : 1.0f;

    /* Full scale: the smaller headroom of the two sides of the offset. */
    float up   = (full_scale - nominal_offset_counts) * cs->amps_per_count;
    float down = nominal_offset_counts * cs->amps_per_count;
    if (cfg->amplifier_offset_v <= 0.0f)
    {
        cs->full_scale_amps = up; /* unipolar chain */
    }
    else
    {
        cs->full_scale_amps = AG_Min(up, down);
    }

    cs->calibrated      = false;
    cs->cal_in_progress = false;
    cs->cal_failed      = false;
    cs->cal_count       = 0u;
}

void CurrentSense_SetPolarity(current_sense_t *cs, uint8_t ch, float polarity)
{
    if (ch < AG_HAL_MAX_SENSE_CHANNELS)
    {
        cs->polarity[ch] = (polarity < 0.0f) ? -1.0f : 1.0f;
    }
}

void CurrentSense_StartOffsetCal(current_sense_t *cs)
{
    for (uint8_t ch = 0; ch < AG_HAL_MAX_SENSE_CHANNELS; ch++)
    {
        cs->cal_sum[ch] = 0u;
    }
    cs->cal_count       = 0u;
    cs->cal_in_progress = true;
    cs->cal_failed      = false;
    cs->calibrated      = false;
}

bool CurrentSense_OffsetCalStep(current_sense_t *cs, const uint16_t *raw, uint8_t count)
{
    if (!cs->cal_in_progress)
    {
        return true;
    }
    uint8_t n = (count > AG_HAL_MAX_SENSE_CHANNELS) ? AG_HAL_MAX_SENSE_CHANNELS : count;
    for (uint8_t ch = 0; ch < n; ch++)
    {
        cs->cal_sum[ch] += raw[ch];
    }
    cs->cal_count++;

    uint16_t target = (cs->cfg->offset_cal_samples == 0u) ? 256u : cs->cfg->offset_cal_samples;
    if (cs->cal_count < target)
    {
        return false;
    }

    float nominal = cs->cfg->amplifier_offset_v / cs->volts_per_count;
    cs->cal_failed = false;
    for (uint8_t ch = 0; ch < n; ch++)
    {
        float mean = (float) cs->cal_sum[ch] / (float) cs->cal_count;
        float deviation_a = AG_Abs(mean - nominal) * cs->amps_per_count;
        if ((cs->cfg->offset_cal_tolerance_a > 0.0f) && (deviation_a > cs->cfg->offset_cal_tolerance_a))
        {
            cs->cal_failed = true; /* keep the nominal offset for this channel */
        }
        else
        {
            cs->offset_counts[ch] = mean;
        }
    }
    cs->cal_in_progress = false;
    cs->calibrated      = !cs->cal_failed;
    return true;
}

bool CurrentSense_CalOk(const current_sense_t *cs)
{
    return cs->calibrated && !cs->cal_failed;
}

float CurrentSense_RawToAmps(const current_sense_t *cs, uint8_t ch, uint16_t raw)
{
    if (ch >= AG_HAL_MAX_SENSE_CHANNELS)
    {
        return 0.0f;
    }
    return cs->polarity[ch] * ((float) raw - cs->offset_counts[ch]) * cs->amps_per_count;
}

void CurrentSense_Convert(current_sense_t *cs, const uint16_t *raw, uint8_t count, float *amps_out)
{
    uint8_t n = (count > AG_HAL_MAX_SENSE_CHANNELS) ? AG_HAL_MAX_SENSE_CHANNELS : count;
    for (uint8_t ch = 0; ch < n; ch++)
    {
        float a = CurrentSense_RawToAmps(cs, ch, raw[ch]);
        cs->last_amps[ch] = a;
        amps_out[ch]      = a;
        float p = a * a * cs->cfg->shunt_resistance_ohm;
        cs->power_w[ch] += cs->power_filter_alpha * (p - cs->power_w[ch]);
    }
}

bool CurrentSense_Overcurrent(const current_sense_t *cs, const float *amps, uint8_t count)
{
    float limit = cs->cfg->max_phase_current_a;
    if (limit <= 0.0f)
    {
        return false;
    }
    for (uint8_t ch = 0; ch < count; ch++)
    {
        if (AG_Abs(amps[ch]) > limit)
        {
            return true;
        }
    }
    return false;
}

float CurrentSense_ShuntCurrentLimit(const current_sense_t *cs)
{
    return Config_ShuntCurrentLimitA(cs->cfg);
}

float CurrentSense_ShuntPowerW(const current_sense_t *cs, float amps)
{
    return amps * amps * cs->cfg->shunt_resistance_ohm;
}

float CurrentSense_ShuntVoltage(const current_sense_t *cs, float amps)
{
    return amps * cs->cfg->shunt_resistance_ohm;
}

uint16_t CurrentSense_AmpsToRaw(const current_sense_t *cs, uint8_t ch, float amps)
{
    if (ch >= AG_HAL_MAX_SENSE_CHANNELS)
    {
        return 0u;
    }
    float counts = cs->offset_counts[ch] + cs->polarity[ch] * amps / cs->amps_per_count;
    float full   = (float) cs->cfg->adc_full_scale;
    counts = AG_Clamp(counts, 0.0f, full);
    return (uint16_t) (counts + 0.5f);
}
