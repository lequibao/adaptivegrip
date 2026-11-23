/**
 * @file motor_ident.c
 * @brief See motor_ident.h.
 */
#include "motor/motor_ident.h"
#include "math/ag_math.h"

#define IDENT_RAMP_STEP_S   0.020f
#define IDENT_HOLD_S        0.200f
#define IDENT_DECAY_MAX_S   0.300f

void Ident_Init(motor_ident_t *id, const ag_config_t *cfg, float dt)
{
    id->cfg   = cfg;
    id->dt    = dt;
    id->state = IDENT_IDLE;
    id->axes_total = (cfg->motor_type == AG_MOTOR_TYPE_STEPPER_BIPOLAR) ? 2u : 1u;
    id->fail_reason = "";
    id->r_result = 0.0f;
    id->l_result = 0.0f;
}

static void Ident_BeginAxis(motor_ident_t *id)
{
    id->state = IDENT_RAMP;
    id->v_cmd = 0.0f;
    id->t     = 0.0f;
    id->sum_v = 0.0f;
    id->sum_i = 0.0f;
    id->n     = 0u;
    id->i0    = 0.0f;
    id->decay_integral = 0.0f;
    id->neg_count = 0u;
}

void Ident_Start(motor_ident_t *id, float i_test, float v_max)
{
    id->i_test = AG_Max(0.05f, i_test);
    id->v_max  = AG_Max(0.1f, v_max);
    id->v_step = id->v_max / 100.0f;
    id->axis   = 0u;
    id->r_meas[0] = id->r_meas[1] = 0.0f;
    id->l_meas[0] = id->l_meas[1] = 0.0f;
    id->fail_reason = "";
    Ident_BeginAxis(id);
}

float Ident_Step(motor_ident_t *id, float i_axis, uint8_t *axis_out)
{
    *axis_out = id->axis;
    id->t += id->dt;

    switch (id->state)
    {
        case IDENT_RAMP:
            if (i_axis > -0.5f * id->i_test)
            {
                id->neg_count = 0u;
            }
            if (i_axis >= id->i_test)
            {
                id->state = IDENT_HOLD;
                id->t     = 0.0f;
            }
            else if (i_axis <= -0.5f * id->i_test)
            {
                /* A positive voltage can only drive a positive current through a winding. A clearly negative
                 * reading means the measurement is inverted; stop before the ramp pushes real current higher.
                 * It has to last a millisecond: a single bad sample is not an inverted sensor. The DRV8316
                 * outputs glitch for one sample now and then, and that is the most likely cause of one
                 * identification failing on the bench after several had passed (not captured, so not proven). */
                id->neg_count++;
                if ((float) id->neg_count * id->dt >= 1.0e-3f)
                {
                    id->state = IDENT_FAILED;
                    id->fail_reason = "current reads negative for positive voltage (sense polarity reversed)";
                    id->v_cmd = 0.0f;
                }
            }
            else if (id->t >= IDENT_RAMP_STEP_S)
            {
                id->t = 0.0f;
                id->v_cmd += id->v_step;
                if (id->v_cmd > id->v_max)
                {
                    id->state = IDENT_FAILED;
                    id->fail_reason = "voltage ceiling reached before test current (open winding or R too high)";
                    id->v_cmd = 0.0f;
                }
            }
            return id->v_cmd;

        case IDENT_HOLD:
            id->sum_v += id->v_cmd;
            id->sum_i += i_axis;
            id->n++;
            if (id->t >= IDENT_HOLD_S)
            {
                float i_avg = id->sum_i / (float) id->n;
                if (i_avg < 0.02f)
                {
                    id->state = IDENT_FAILED;
                    id->fail_reason = "no current measured during hold (check shunt wiring / offsets)";
                    id->v_cmd = 0.0f;
                    return 0.0f;
                }
                id->r_meas[id->axis] = (id->sum_v / (float) id->n) / i_avg;
                id->i0 = i_avg;
                id->decay_integral = 0.0f;
                id->t = 0.0f;
                id->state = IDENT_DECAY;
                id->v_cmd = 0.0f;
            }
            return id->v_cmd;

        case IDENT_DECAY:
            id->decay_integral += AG_Max(i_axis, 0.0f) * id->dt;
            if ((i_axis < 0.02f * id->i0) || (id->t >= IDENT_DECAY_MAX_S))
            {
                float tau = id->decay_integral / id->i0;
                id->l_meas[id->axis] = id->r_meas[id->axis] * tau;
                id->axis++;
                if (id->axis >= id->axes_total)
                {
                    float r = 0.0f, l = 0.0f;
                    for (uint8_t k = 0; k < id->axes_total; k++)
                    {
                        r += id->r_meas[k];
                        l += id->l_meas[k];
                    }
                    id->r_result = r / (float) id->axes_total;
                    id->l_result = l / (float) id->axes_total;
                    id->state = IDENT_DONE;
                    *axis_out = 0u;
                }
                else
                {
                    *axis_out = id->axis;
                    Ident_BeginAxis(id);
                }
            }
            return 0.0f;

        case IDENT_IDLE:
        case IDENT_DONE:
        case IDENT_FAILED:
        default:
            return 0.0f;
    }
}

bool Ident_Running(const motor_ident_t *id)
{
    return (id->state == IDENT_RAMP) || (id->state == IDENT_HOLD) || (id->state == IDENT_DECAY);
}

bool Ident_Done(const motor_ident_t *id)
{
    return (id->state == IDENT_DONE) || (id->state == IDENT_FAILED);
}

bool Ident_Apply(const motor_ident_t *id, ag_config_t *cfg)
{
    if (id->state != IDENT_DONE)
    {
        return false;
    }
    if ((id->r_result <= 0.05f) || (id->r_result > 100.0f) || (id->l_result <= 1e-5f) || (id->l_result > 0.2f))
    {
        return false;
    }
    cfg->motor.phase_resistance_ohm = id->r_result;
    cfg->motor.phase_inductance_h   = id->l_result;
    if (cfg->motor.phase_inductance_q_h <= 0.0f || cfg->motor_type == AG_MOTOR_TYPE_STEPPER_BIPOLAR)
    {
        cfg->motor.phase_inductance_q_h = id->l_result;
    }
    cfg->motor.rl_measured  = true;
    cfg->control.current_kp = 0.0f; /* force re-derivation */
    cfg->control.current_ki = 0.0f;
    Config_Derive(cfg);
    return true;
}
