/**
 * @file ref_angle.c
 * @brief See ref_angle.h.
 */
#include "system/ref_angle.h"
#include "hal/ag_hal.h"

/* Counting direction of the encoder relative to the field. It used to be decided once, at the first moment the
 * unwrapped field angle and the shaft angle had both moved far enough from the zero, from the signs of those two
 * totals. On the bench (2026-11-22) that came out wrong once and stayed wrong for the whole run, turning the
 * true load angle into a sawtooth; the cause was not found, but a single decision taken from accumulated totals
 * is wrong whenever either total carries an offset. Now the evidence is the product of the two steps of each
 * poll, gathered only over polls that are close enough together for the field step to be unambiguous, judged
 * over one electrical turn of travel, and it keeps being judged, so a wrong start corrects itself. A rotor that
 * follows the field gives evidence x pole pairs / norm = +/-1; a stalled rotor gives 0 and decides nothing. */
#define REF_DIR_TRAVEL_E_RAD     AG_TWO_PI
#define REF_DIR_MIN_CORRELATION  0.3f
#define REF_DIR_MAX_STEP_S       0.015f
#define REF_DIR_MAX_FIELD_STEP   2.5f

void RefAngle_Init(ref_angle_t *r, const ag_config_t *cfg)
{
    r->cfg       = cfg;
    r->present   = false;
    r->started   = false;
    r->zeroed    = false;
    r->dir_known = false;
    r->dir       = 1.0f;
    r->dir_evidence = 0.0f;
    r->dir_norm     = 0.0f;
    r->dir_travel   = 0.0f;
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
    if (r->present && (dt > 1.0e-4f) && (dt < REF_DIR_MAX_STEP_S) && (AG_Abs(d_field) < REF_DIR_MAX_FIELD_STEP))
    {
        r->dir_evidence += d_field * d_enc;
        r->dir_norm     += d_field * d_field;
        r->dir_travel   += AG_Abs(d_field);
        if (r->dir_travel >= REF_DIR_TRAVEL_E_RAD)
        {
            float correlation = r->dir_evidence * (float) r->cfg->motor.pole_pairs / AG_Max(r->dir_norm, 1.0e-6f);
            if (AG_Abs(correlation) >= REF_DIR_MIN_CORRELATION)
            {
                r->dir       = (correlation >= 0.0f) ? 1.0f : -1.0f;
                r->dir_known = true;
            }
            /* Keep half as memory, so the next verdict comes after half a turn more and old evidence fades. */
            r->dir_evidence *= 0.5f;
            r->dir_norm     *= 0.5f;
            r->dir_travel   *= 0.5f;
        }
    }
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
    r->delta_true_rad = 0.0f;
    return true;
}
