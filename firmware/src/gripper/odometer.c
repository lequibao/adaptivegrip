/**
 * @file odometer.c
 * @brief See odometer.h.
 */
#include "gripper/odometer.h"
#include "math/ag_math.h"

odo_t Odo_Read(const motor_state_t *ms, float t_s)
{
    odo_t o;
    o.d   = ms->load.bemf_int_d_vs;
    o.q   = ms->load.bemf_int_q_vs;
    o.abs = ms->load.bemf_int_abs_vs;
    o.t_s = t_s;
    return o;
}

void Odo_Bias(const odo_t *a, const odo_t *b, float *bias_d, float *bias_q)
{
    float dt = b->t_s - a->t_s;
    if (dt <= 1e-4f)
    {
        *bias_d = 0.0f;
        *bias_q = 0.0f;
        return;
    }
    *bias_d = (b->d - a->d) / dt;
    *bias_q = (b->q - a->q) / dt;
}

float Odo_DeltaE(const odo_t *a, const odo_t *b, float bias_d, float bias_q, float lambda, bool *saturated)
{
    float dt = b->t_s - a->t_s;
    float vx = (b->d - a->d) - bias_d * dt;
    float vy = (b->q - a->q) - bias_q * dt;
    float vs = sqrtf(vx * vx + vy * vy);
    if (lambda <= 0.0f)
    {
        if (saturated) { *saturated = false; }
        return 0.0f;
    }
    float ratio = vs / (2.0f * lambda);
    if (ratio < 0.95f)
    {
        if (saturated) { *saturated = false; }
        return 2.0f * asinf(ratio);
    }
    float bias_abs = sqrtf(bias_d * bias_d + bias_q * bias_q);
    float path = AG_Max((b->abs - a->abs) - bias_abs * dt, vs);
    if (saturated) { *saturated = true; }
    return path / lambda;
}
