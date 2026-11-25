/**
 * @file power_stage.c
 * @brief See power_stage.h.
 */
#include "drivers/power_stage.h"
#include "math/ag_math.h"

void PowerStage_Init(power_stage_t *ps, const ag_config_t *cfg)
{
    ps->cfg      = cfg;

    float period_ns  = 1.0e9f / (float) cfg->rates.pwm_frequency_hz;
    float min_on     = (cfg->rates.min_low_side_on_ns + cfg->rates.dead_time_ns) / period_ns;
    ps->duty_max     = AG_Min(cfg->limits.max_duty, 1.0f - min_on);
    ps->duty_min     = AG_Max(0.0f, 1.0f - ps->duty_max); /* symmetric so zero voltage sits at 0.5 */

    for (uint8_t i = 0; i < AG_HAL_MAX_PWM_OUTPUTS; i++)
    {
        ps->duty[i] = 0.0f;
    }
    ps->modulation_index = 0.0f;
    ps->enabled   = false;
    ps->saturated = false;
}

void PowerStage_Enable(power_stage_t *ps, bool enable)
{
    if (enable && !ps->enabled)
    {
        PowerStage_ApplyZero(ps);
    }
    ps->enabled = enable;
    AG_HAL_PwmEnable(enable);
}

bool PowerStage_IsEnabled(const power_stage_t *ps)
{
    return ps->enabled;
}

void PowerStage_ApplyThreePhase(power_stage_t *ps, float va, float vb, float vc, float vbus)
{
    float d[3];
    ps->modulation_index = AG_SVPWM(va, vb, vc, vbus, ps->duty_min, ps->duty_max, d);
    ps->saturated = (ps->modulation_index > 1.0f);
    ps->duty[0] = d[0];
    ps->duty[1] = d[1];
    ps->duty[2] = d[2];
    if (ps->enabled)
    {
        AG_HAL_PwmSetDuties(ps->duty, 3u);
    }
}

void PowerStage_ApplyZero(power_stage_t *ps)
{
    for (uint8_t i = 0; i < 3u; i++)
    {
        ps->duty[i] = 0.5f;
    }
    ps->saturated = false;
    ps->modulation_index = 0.0f;
    AG_HAL_PwmSetDuties(ps->duty, 3u);
}

void PowerStage_Kill(power_stage_t *ps)
{
    ps->enabled = false;
    AG_HAL_PwmKill();
}

float PowerStage_MaxPhaseVoltage(const power_stage_t *ps, float vbus)
{
    /* SVPWM linear range scaled by the usable duty span. */
    float span = ps->duty_max - ps->duty_min;
    return vbus * AG_INV_SQRT3 * span;
}
