/**
 * @file foc.c
 * @brief See foc.h.
 */
#include "motor/foc.h"

void FOC_Init(foc_t *f, const ag_config_t *cfg, float dt)
{
    f->cfg       = cfg;
    f->dt        = dt;
    f->two_phase = (cfg->motor_type == AG_MOTOR_TYPE_STEPPER_BIPOLAR);
    f->v_limit   = 1.0f;
    AG_PI_Init(&f->pi_d, cfg->control.current_kp, cfg->control.current_ki, -1.0f, 1.0f, dt);
    AG_PI_Init(&f->pi_q, cfg->control.current_kp, cfg->control.current_ki, -1.0f, 1.0f, dt);
    FOC_Reset(f);
}

void FOC_Reset(foc_t *f)
{
    AG_PI_Reset(&f->pi_d);
    AG_PI_Reset(&f->pi_q);
    f->i_ab.x = f->i_ab.y = 0.0f;
    f->i_dq.x = f->i_dq.y = 0.0f;
    f->v_dq.x = f->v_dq.y = 0.0f;
    f->v_ab.x = f->v_ab.y = 0.0f;
    f->sin_t = 0.0f;
    f->cos_t = 1.0f;
    f->saturated = false;
}

void FOC_SetGains(foc_t *f, float kp, float ki)
{
    f->pi_d.kp = kp;
    f->pi_d.ki = ki;
    f->pi_q.kp = kp;
    f->pi_q.ki = ki;
}

static ag_vec2_t FOC_Clarke(const foc_t *f, const ag_phase_currents_t *i)
{
    if (f->two_phase)
    {
        ag_vec2_t ab = { i->a, i->b };
        return ab;
    }
    return AG_Clarke3(i);
}

ag_vec2_t FOC_Update(foc_t *f, const ag_phase_currents_t *i, float theta, float id_ref, float iq_ref, float omega_e, float v_max)
{
    AG_SinCos(theta, &f->sin_t, &f->cos_t);
    f->i_ab = FOC_Clarke(f, i);
    f->i_dq = AG_Park(f->i_ab, f->sin_t, f->cos_t);

    f->v_limit = v_max;
    AG_PI_SetLimits(&f->pi_d, -v_max, v_max);
    AG_PI_SetLimits(&f->pi_q, -v_max, v_max);

    /* Cross-coupling feed-forward: v_d -= w L_q i_q, v_q += w L_d i_d (+ w*lambda, the back-EMF, left to the PI). */
    const ag_motor_params_t *m = &f->cfg->motor;
    float Lq = (m->phase_inductance_q_h > 0.0f) ? m->phase_inductance_q_h : m->phase_inductance_h;
    float ff = f->cfg->control.current_ff_decoupling;
    float ff_d = -ff * omega_e * Lq * f->i_dq.y;
    float ff_q =  ff * omega_e * m->phase_inductance_h * f->i_dq.x;

    ag_vec2_t v;
    v.x = AG_PI_UpdateFF(&f->pi_d, id_ref - f->i_dq.x, ff_d);
    v.y = AG_PI_UpdateFF(&f->pi_q, iq_ref - f->i_dq.y, ff_q);

    float mag2 = v.x * v.x + v.y * v.y;
    f->saturated = (mag2 > v_max * v_max);
    if (f->saturated)
    {
        /* d has priority so the field (current alignment) survives saturation. */
        float d = AG_Clamp(v.x, -v_max, v_max);
        float rem2 = v_max * v_max - d * d;
        float q = (rem2 > 0.0f) ? sqrtf(rem2) : 0.0f;
        v.x = d;
        v.y = (v.y < 0.0f) ? -q : q;
    }
    f->v_dq = v;
    f->v_ab = AG_InvPark(v, f->sin_t, f->cos_t);
    return f->v_ab;
}

ag_vec2_t FOC_OpenLoopVoltage(foc_t *f, const ag_phase_currents_t *i, float theta, float vd, float vq)
{
    AG_SinCos(theta, &f->sin_t, &f->cos_t);
    f->i_ab = FOC_Clarke(f, i);
    f->i_dq = AG_Park(f->i_ab, f->sin_t, f->cos_t);
    f->v_dq.x = vd;
    f->v_dq.y = vq;
    f->v_ab   = AG_InvPark(f->v_dq, f->sin_t, f->cos_t);
    f->saturated = false;
    return f->v_ab;
}
