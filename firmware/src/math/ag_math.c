/**
 * @file ag_math.c
 * @brief Implementation of the motor-control math primitives declared in ag_math.h.
 */
#include "ag_math.h"

/* ------------------------------------------------------------------------------------------------ angles */

float AG_WrapPi(float angle)
{
    float a = fmodf(angle + AG_PI, AG_TWO_PI);
    if (a < 0.0f)
    {
        a += AG_TWO_PI;
    }
    return a - AG_PI;
}

float AG_WrapTwoPi(float angle)
{
    float a = fmodf(angle, AG_TWO_PI);
    if (a < 0.0f)
    {
        a += AG_TWO_PI;
    }
    return a;
}

/* ------------------------------------------------------------------------------------------------ PI */

void AG_PI_Init(ag_pi_t *pi, float kp, float ki, float out_min, float out_max, float dt)
{
    pi->kp         = kp;
    pi->ki         = ki;
    pi->out_min    = out_min;
    pi->out_max    = out_max;
    pi->dt         = dt;
    pi->integrator = 0.0f;
}

void AG_PI_Reset(ag_pi_t *pi)
{
    pi->integrator = 0.0f;
}

void AG_PI_SetLimits(ag_pi_t *pi, float out_min, float out_max)
{
    pi->out_min = out_min;
    pi->out_max = out_max;
    pi->integrator = AG_Clamp(pi->integrator, out_min, out_max);
}

float AG_PI_UpdateFF(ag_pi_t *pi, float error, float feedforward)
{
    float p     = pi->kp * error;
    float unsat = p + pi->integrator + feedforward;
    float out   = AG_Clamp(unsat, pi->out_min, pi->out_max);

    /* Conditional integration: stop integrating when saturated and the error pushes further into saturation. */
    bool saturated_high = (unsat > pi->out_max) && (error > 0.0f);
    bool saturated_low  = (unsat < pi->out_min) && (error < 0.0f);
    if (!saturated_high && !saturated_low)
    {
        pi->integrator += pi->ki * error * pi->dt;
        pi->integrator  = AG_Clamp(pi->integrator, pi->out_min, pi->out_max);
    }
    return out;
}

float AG_PI_Update(ag_pi_t *pi, float error)
{
    return AG_PI_UpdateFF(pi, error, 0.0f);
}

/* ------------------------------------------------------------------------------------------------ filters */

void AG_LPF_Init(ag_lpf_t *f, float cutoff_hz, float dt)
{
    if (cutoff_hz <= 0.0f)
    {
        f->alpha = 1.0f; /* pass-through */
    }
    else
    {
        float tau = 1.0f / (AG_TWO_PI * cutoff_hz);
        f->alpha  = dt / (tau + dt);
    }
    f->state  = 0.0f;
    f->primed = false;
}

void AG_LPF_Reset(ag_lpf_t *f, float value)
{
    f->state  = value;
    f->primed = true;
}

float AG_LPF_Update(ag_lpf_t *f, float input)
{
    if (!f->primed)
    {
        f->state  = input;
        f->primed = true;
    }
    else
    {
        f->state += f->alpha * (input - f->state);
    }
    return f->state;
}

void AG_Ramp_Init(ag_ramp_t *r, float rate_per_s, float initial, float dt)
{
    r->rate_per_s = rate_per_s;
    r->state      = initial;
    r->dt         = dt;
}

float AG_Ramp_Update(ag_ramp_t *r, float target)
{
    float step = r->rate_per_s * r->dt;
    float diff = target - r->state;
    if (diff > step)
    {
        r->state += step;
    }
    else if (diff < -step)
    {
        r->state -= step;
    }
    else
    {
        r->state = target;
    }
    return r->state;
}

void AG_Ramp_Set(ag_ramp_t *r, float value)
{
    r->state = value;
}

/* ------------------------------------------------------------------------------------------------ transforms */

ag_vec2_t AG_Clarke3(const ag_phase_currents_t *i)
{
    ag_vec2_t ab;
    ab.x = AG_TWO_THIRDS * (i->a - 0.5f * i->b - 0.5f * i->c);
    ab.y = AG_INV_SQRT3 * (i->b - i->c);
    return ab;
}

ag_vec2_t AG_Clarke2(float ia, float ib)
{
    ag_vec2_t ab;
    ab.x = ia;
    ab.y = AG_INV_SQRT3 * (ia + 2.0f * ib);
    return ab;
}

ag_vec2_t AG_Park(ag_vec2_t ab, float sin_t, float cos_t)
{
    ag_vec2_t dq;
    dq.x = ab.x * cos_t + ab.y * sin_t;
    dq.y = -ab.x * sin_t + ab.y * cos_t;
    return dq;
}

ag_vec2_t AG_InvPark(ag_vec2_t dq, float sin_t, float cos_t)
{
    ag_vec2_t ab;
    ab.x = dq.x * cos_t - dq.y * sin_t;
    ab.y = dq.x * sin_t + dq.y * cos_t;
    return ab;
}

ag_phase_currents_t AG_InvClarke(ag_vec2_t ab)
{
    ag_phase_currents_t p;
    p.a = ab.x;
    p.b = -0.5f * ab.x + AG_SQRT3_2 * ab.y;
    p.c = -0.5f * ab.x - AG_SQRT3_2 * ab.y;
    return p;
}

float AG_SVPWM(float va, float vb, float vc, float vbus, float duty_min, float duty_max, float duty_out[3])
{
    if (vbus < 1.0f)
    {
        vbus = 1.0f; /* avoid divide by zero when the bus is not yet measured */
    }
    float vmax = AG_Max(va, AG_Max(vb, vc));
    float vmin = AG_Min(va, AG_Min(vb, vc));
    float vcm  = -0.5f * (vmax + vmin);

    float inv_vbus = 1.0f / vbus;
    duty_out[0] = AG_Clamp(0.5f + (va + vcm) * inv_vbus, duty_min, duty_max);
    duty_out[1] = AG_Clamp(0.5f + (vb + vcm) * inv_vbus, duty_min, duty_max);
    duty_out[2] = AG_Clamp(0.5f + (vc + vcm) * inv_vbus, duty_min, duty_max);

    /* modulation index = |v_alpha_beta| / (vbus / sqrt3) */
    ag_phase_currents_t v = { va, vb, vc };
    ag_vec2_t ab = AG_Clarke3(&v);
    float mag = sqrtf(ab.x * ab.x + ab.y * ab.y);
    return mag * AG_SQRT3 * inv_vbus;
}

ag_vec2_t AG_LimitVoltageVector(ag_vec2_t v, float vbus, float max_modulation)
{
    float vlim = vbus * AG_INV_SQRT3 * max_modulation;
    float mag2 = v.x * v.x + v.y * v.y;
    if (mag2 > vlim * vlim)
    {
        /* d axis has priority (field/current alignment), q is what remains. */
        float d = AG_Clamp(v.x, -vlim, vlim);
        float rem2 = vlim * vlim - d * d;
        float q = (rem2 > 0.0f) ? sqrtf(rem2) : 0.0f;
        v.x = d;
        v.y = (v.y < 0.0f) ? -q : q;
    }
    return v;
}

void AG_HBridgeDuties(float v_phase, float vbus, float duty_min, float duty_max, float *duty_leg1, float *duty_leg2)
{
    if (vbus < 1.0f)
    {
        vbus = 1.0f;
    }
    float x = 0.5f * v_phase / vbus;
    *duty_leg1 = AG_Clamp(0.5f + x, duty_min, duty_max);
    *duty_leg2 = AG_Clamp(0.5f - x, duty_min, duty_max);
}

/* ------------------------------------------------------------------------------------------------ motion profile */

void AG_Profile_Init(ag_profile_t *p, float pos, float vmax, float amax, float dt)
{
    p->pos  = pos;
    p->vel  = 0.0f;
    p->vmax = vmax;
    p->amax = amax;
    p->dt   = dt;
}

bool AG_Profile_Step(ag_profile_t *p, float target)
{
    float dist   = target - p->pos;
    float dv_max = p->amax * p->dt;
    float eps    = 0.5f * p->amax * p->dt * p->dt + 1e-6f;

    if ((AG_Abs(dist) <= eps) && (AG_Abs(p->vel) <= dv_max))
    {
        p->pos = target;
        p->vel = 0.0f;
        return true;
    }

    float dir      = (dist >= 0.0f) ? 1.0f : -1.0f;
    float v_allow  = sqrtf(2.0f * p->amax * AG_Abs(dist));
    float v_target = dir * AG_Min(p->vmax, v_allow);
    float dv       = AG_Clamp(v_target - p->vel, -dv_max, dv_max);
    p->vel += dv;
    p->pos += p->vel * p->dt;

    if (((dir > 0.0f) && (p->pos >= target)) || ((dir < 0.0f) && (p->pos <= target)))
    {
        p->pos = target;
        p->vel = 0.0f;
        return true;
    }
    return false;
}

void AG_Profile_Run(ag_profile_t *p, float velocity_target)
{
    float dv_max = p->amax * p->dt;
    velocity_target = AG_Clamp(velocity_target, -p->vmax, p->vmax);
    float dv = AG_Clamp(velocity_target - p->vel, -dv_max, dv_max);
    p->vel += dv;
    p->pos += p->vel * p->dt;
}
