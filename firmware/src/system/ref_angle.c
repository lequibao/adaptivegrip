/**
 * @file ref_angle.c
 * @brief See ref_angle.h.
 */
#include "system/ref_angle.h"
#include "hal/ag_hal.h"

/* Movement needed after a zero before the counting direction is trusted: one electrical turn of field and a
 * shaft movement well above the sensor noise. */
#define REF_DIR_MIN_FIELD_E_RAD  AG_TWO_PI
#define REF_DIR_MIN_ENC_RAD      0.10f

void RefAngle_Init(ref_angle_t *r, const ag_config_t *cfg)
{
    r->cfg       = cfg;
    r->present   = false;
    r->started   = false;
    r->zeroed    = false;
    r->dir_known = false;
    r->dir       = 1.0f;
    r->raw_rad   = 0.0f;
    r->enc_rad   = 0.0f;
    r->enc_vel_rad_s = 0.0f;
    r->field_e_rad   = 0.0f;
    r->last_field_wrapped = 0.0f;
    r->enc_zero_rad      = 0.0f;
    r->field_zero_e_rad  = 0.0f;
    r->delta_true_rad    = 0.0f;
    r->last_us      = 0u;
    r->reads_ok     = 0u;
    r->reads_failed = 0u;
}

static void RefAngle_UpdateDelta(ref_angle_t *r)
{
    if (!r->zeroed)
    {
        r->delta_true_rad = 0.0f;
        return;
    }
    float field_e = r->field_e_rad - r->field_zero_e_rad;
    float enc     = r->enc_rad - r->enc_zero_rad;

    if (!r->dir_known && (AG_Abs(field_e) >= REF_DIR_MIN_FIELD_E_RAD) && (AG_Abs(enc) >= REF_DIR_MIN_ENC_RAD))
    {
        r->dir       = ((field_e * enc) >= 0.0f) ? 1.0f : -1.0f;
        r->dir_known = true;
    }
    float rotor_e = r->dir * (float) r->cfg->motor.pole_pairs * enc;
    r->delta_true_rad = AG_WrapPi(field_e - rotor_e);
}

void RefAngle_Poll(ref_angle_t *r, float field_angle_e, uint32_t now_us)
{
    float raw = 0.0f;
    if (!AG_HAL_RefAngleRead(&raw))
    {
        r->present = false;
        r->reads_failed++;
        /* Keep the field angle unwrapped across a dropout so a later reading still lines up. */
        if (r->started)
        {
            r->field_e_rad += AG_WrapPi(field_angle_e - r->last_field_wrapped);
            r->last_field_wrapped = field_angle_e;
        }
        return;
    }
    r->reads_ok++;

    if (!r->started)
    {
        r->started  = true;
        r->present  = true;
        r->raw_rad  = raw;
        r->enc_rad  = 0.0f;
        r->field_e_rad = 0.0f;
        r->last_field_wrapped = field_angle_e;
        r->last_us  = now_us;
        return;
    }

    float d_enc   = AG_WrapPi(raw - r->raw_rad);
    float d_field = AG_WrapPi(field_angle_e - r->last_field_wrapped);
    r->raw_rad            = raw;
    r->enc_rad           += d_enc;
    r->field_e_rad       += d_field;
    r->last_field_wrapped = field_angle_e;

    float dt = (float) (uint32_t) (now_us - r->last_us) * 1.0e-6f;
    r->last_us = now_us;
    if (r->present && (dt > 1.0e-4f) && (dt < 0.2f))
    {
        /* First-order filter with the actual sample interval. */
        float tau   = 1.0f / (AG_TWO_PI * 20.0f);
        float alpha = dt / (tau + dt);
        r->enc_vel_rad_s += alpha * ((d_enc / dt) - r->enc_vel_rad_s);
    }
    r->present = true;

    RefAngle_UpdateDelta(r);
}

bool RefAngle_Zero(ref_angle_t *r)
{
    if (!r->started || !r->present)
    {
        return false;
    }
    r->enc_zero_rad     = r->enc_rad;
    r->field_zero_e_rad = r->field_e_rad;
    r->zeroed    = true;
    r->dir_known = false;
    r->delta_true_rad = 0.0f;
    return true;
}
