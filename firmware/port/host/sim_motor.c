/**
 * @file sim_motor.c
 * @brief See sim_motor.h.
 */
#include <string.h>
#include <math.h>
#include "sim_motor.h"
#include "math/ag_math.h"

static float Sim_Rand(uint32_t *rng)
{
    /* xorshift32 -> approx. Gaussian via sum of 4 uniforms (std ~ 0.577). */
    float sum = 0.0f;
    for (int k = 0; k < 4; k++)
    {
        uint32_t x = *rng;
        x ^= x << 13; x ^= x >> 17; x ^= x << 5;
        *rng = x;
        sum += (float) (x & 0xFFFFu) / 65535.0f - 0.5f;
    }
    return sum * 1.732f; /* unit variance */
}

void Sim_DefaultParams(sim_params_t *p, const ag_config_t *cfg)
{
    memset(p, 0, sizeof(*p));
    p->R          = cfg->motor.phase_resistance_ohm;
    p->L          = cfg->motor.phase_inductance_h;
    p->pole_pairs = (float) cfg->motor.pole_pairs;
    p->two_phase  = (cfg->motor_type == AG_MOTOR_TYPE_STEPPER_BIPOLAR);
    if (cfg->motor.flux_linkage_wb > 0.0f)
    {
        p->lambda = cfg->motor.flux_linkage_wb;
    }
    else
    {
        /* Typical values: NEMA17 ~0.4 Nm at 1.7 A per phase -> lambda ~ 3.3 mWb; small 7-pp BLDC ~ 6 mWb. */
        p->lambda = p->two_phase ? 3.3e-3f : 6.0e-3f;
    }
    p->vbus       = cfg->limits.vbus_nominal_v;
    p->J          = p->two_phase ? 2.0e-5f : 1.0e-5f;     /* rotor + finger/transmission reflected inertia */
    p->B          = 1.0e-4f;                                /* bearings + finger pivot + transmission */
    p->coulomb    = p->two_phase ? 0.01f : 0.004f;
    p->detent_nm  = p->two_phase ? 0.015f : 0.0f;
    p->closing_direction = cfg->mechanics.closing_direction;
    p->object_present = false;
    p->object_angle   = 1.0f;
    p->object_k       = 5.0f;
    p->object_c       = 0.02f;
    p->stop_present   = true;
    p->stop_angle     = -0.3f * cfg->mechanics.closing_direction;
    p->stop_k         = 200.0f;
    p->current_noise_a = 0.005f;
    p->offset_error_a  = 0.0f;
    p->substeps        = 20u;
}

void Sim_Init(sim_motor_t *s, const ag_config_t *cfg, const sim_params_t *p)
{
    memset(s, 0, sizeof(*s));
    s->p   = *p;
    s->cfg = cfg;
    s->rng = 0x12345678u;
    s->theta_m = 0.0f;
    s->theta_e = 0.0f;
}

static float Sim_ExternalTorque(sim_motor_t *s)
{
    const sim_params_t *p = &s->p;
    float dir = p->closing_direction;
    float t = 0.0f;

    if (p->object_present)
    {
        float x = dir * (s->theta_m - p->object_angle);     /* compression > 0 when past the object surface */
        if (x > 0.0f)
        {
            float v = dir * s->omega_m;
            float f = p->object_k * x + p->object_c * v;
            if (f < 0.0f) { f = 0.0f; }                      /* a spring cannot pull */
            t -= dir * f;
            s->object_force_proxy = p->object_k * x;
        }
        else
        {
            s->object_force_proxy = 0.0f;
        }
    }
    if (p->stop_present)
    {
        float x = dir * (s->theta_m - p->stop_angle);        /* negative when pushed into the open stop */
        if (x < 0.0f)
        {
            float v = dir * s->omega_m;
            float f = p->stop_k * (-x) - 0.5f * v;
            if (f < 0.0f) { f = 0.0f; }
            t += dir * f;
        }
    }
    return t;
}

void Sim_Step(sim_motor_t *s, const float *duty, uint8_t count, float period_s, bool outputs_enabled)
{
    const sim_params_t *p = &s->p;
    s->outputs_enabled = outputs_enabled;

    /* Average phase voltages over the period from the duties. */
    float va = 0.0f, vb = 0.0f, vc = 0.0f;
    if (outputs_enabled)
    {
        if (p->two_phase)
        {
            if (count >= 4u)
            {
                va = p->vbus * (duty[0] - duty[1]);
                vb = p->vbus * (duty[2] - duty[3]);
            }
        }
        else if (count >= 3u)
        {
            float vn = p->vbus * (duty[0] + duty[1] + duty[2]) / 3.0f;
            va = p->vbus * duty[0] - vn;
            vb = p->vbus * duty[1] - vn;
            vc = p->vbus * duty[2] - vn;
        }
    }
    s->v_a = va; s->v_b = vb; s->v_c = vc;

    uint8_t n = (p->substeps == 0u) ? 1u : p->substeps;
    float dt = period_s / (float) n;

    for (uint8_t k = 0; k < n; k++)
    {
        float we = s->omega_m * p->pole_pairs;
        float st, ct;
        st = sinf(s->theta_e);
        ct = cosf(s->theta_e);

        float torque;
        if (p->two_phase)
        {
            float ea = -p->lambda * we * st;
            float eb =  p->lambda * we * ct;
            if (!outputs_enabled)
            {
                /* Switches open: current can only decay through the body diodes; approximate by forcing a
                 * fast decay toward zero. */
                s->i_a *= 0.5f;
                s->i_b *= 0.5f;
            }
            else
            {
                s->i_a += dt * (va - p->R * s->i_a - ea) / p->L;
                s->i_b += dt * (vb - p->R * s->i_b - eb) / p->L;
            }
            s->i_c = 0.0f;
            torque = p->pole_pairs * p->lambda * (s->i_b * ct - s->i_a * st);
            if (p->detent_nm > 0.0f)
            {
                torque -= p->detent_nm * sinf(4.0f * s->theta_e);
            }
        }
        else
        {
            float ea = -p->lambda * we * st;
            float eb = -p->lambda * we * sinf(s->theta_e - 2.0943951f);
            float ec = -p->lambda * we * sinf(s->theta_e + 2.0943951f);
            if (!outputs_enabled)
            {
                s->i_a *= 0.5f; s->i_b *= 0.5f; s->i_c *= 0.5f;
            }
            else
            {
                s->i_a += dt * (va - p->R * s->i_a - ea) / p->L;
                s->i_b += dt * (vb - p->R * s->i_b - eb) / p->L;
                s->i_c += dt * (vc - p->R * s->i_c - ec) / p->L;
                /* keep the star point constraint numerically clean */
                float sum = (s->i_a + s->i_b + s->i_c) / 3.0f;
                s->i_a -= sum; s->i_b -= sum; s->i_c -= sum;
            }
            ag_phase_currents_t ip = { s->i_a, s->i_b, s->i_c };
            ag_vec2_t ab = AG_Clarke3(&ip);
            torque = 1.5f * p->pole_pairs * p->lambda * (ab.y * ct - ab.x * st);
        }

        float t_ext = Sim_ExternalTorque(s);
        float friction = p->B * s->omega_m;
        float coul = p->coulomb;
        if ((p->bump_nm > 0.0f) && (p->bump_period_rad > 0.0f))
        {
            /* Friction of the mechanism that depends on where it is: zero for half the period, a smooth
             * hump over the other half. */
            float c = cosf(6.2831853f * (s->theta_m - p->bump_phase_rad) / p->bump_period_rad);
            if (c > 0.0f) { coul += p->bump_nm * c * c; }
        }
        float net = torque + t_ext - friction;
        /* Coulomb friction with stiction: if nearly stopped and net < coulomb, stay stopped. */
        if (AG_Abs(s->omega_m) < 1e-3f && AG_Abs(net) <= coul)
        {
            s->omega_m = 0.0f;
        }
        else
        {
            net -= coul * ((s->omega_m > 0.0f) ? 1.0f : ((s->omega_m < 0.0f) ? -1.0f : AG_Sign(net)));
            s->omega_m += dt * net / p->J;
        }
        s->theta_m += dt * s->omega_m;
        s->theta_e  = AG_WrapPi(s->theta_m * p->pole_pairs);
        s->torque_e = torque;
        s->torque_load = t_ext;
        s->t += dt;
    }
}

static uint16_t Sim_AmpsToRaw(const sim_motor_t *s, float amps, float polarity)
{
    const ag_current_sense_cfg_t *cs = &s->cfg->current_sense;
    float v = cs->amplifier_offset_v + cs->amplifier_gain_v_per_v * cs->shunt_resistance_ohm * polarity *
              (amps + s->p.offset_error_a);
    float counts = v / cs->adc_reference_v * (float) cs->adc_full_scale;
    counts = AG_Clamp(counts, 0.0f, (float) cs->adc_full_scale);
    return (uint16_t) (counts + 0.5f);
}

void Sim_AdcFrame(const sim_motor_t *s, ag_hal_adc_frame_t *frame, uint32_t timestamp_us)
{
    sim_motor_t *sm = (sim_motor_t *) s; /* rng advances */
    const ag_current_sense_cfg_t *cs = &s->cfg->current_sense;
    memset(frame, 0, sizeof(*frame));
    frame->timestamp_us  = timestamp_us;
    frame->channel_count = cs->channel_count;

    float n[4];
    for (int k = 0; k < 4; k++)
    {
        n[k] = s->p.current_noise_a * Sim_Rand(&sm->rng);
    }

    if (s->cfg->motor_type == AG_MOTOR_TYPE_BLDC)
    {
        /* Low-side leg shunts read -I_phase (current into the motor flows up through the shunt). */
        float pol = (cs->topology == AG_SENSE_LOW_SIDE_PER_LEG) ? -1.0f : 1.0f;
        frame->raw[0] = Sim_AmpsToRaw(s, s->i_a + n[0], pol);
        frame->raw[1] = Sim_AmpsToRaw(s, s->i_b + n[1], pol);
        frame->raw[2] = Sim_AmpsToRaw(s, s->i_c + n[2], pol);
    }
    else
    {
        switch (cs->topology)
        {
            case AG_SENSE_LOW_SIDE_PER_LEG:
                if (cs->channel_count >= 4u)
                {
                    frame->raw[0] = Sim_AmpsToRaw(s, s->i_a + n[0], -1.0f);
                    frame->raw[1] = Sim_AmpsToRaw(s, s->i_a + n[1],  1.0f);
                    frame->raw[2] = Sim_AmpsToRaw(s, s->i_b + n[2], -1.0f);
                    frame->raw[3] = Sim_AmpsToRaw(s, s->i_b + n[3],  1.0f);
                }
                else
                {
                    frame->raw[0] = Sim_AmpsToRaw(s, s->i_a + n[0], -1.0f);
                    frame->raw[1] = Sim_AmpsToRaw(s, s->i_b + n[1], -1.0f);
                }
                break;
            case AG_SENSE_BRIDGE_RETURN_UNSIGNED:
                frame->raw[0] = Sim_AmpsToRaw(s, AG_Abs(s->i_a) + n[0], 1.0f);
                frame->raw[1] = Sim_AmpsToRaw(s, AG_Abs(s->i_b) + n[1], 1.0f);
                break;
            case AG_SENSE_INLINE_BIDIRECTIONAL:
            default:
                frame->raw[0] = Sim_AmpsToRaw(s, s->i_a + n[0], 1.0f);
                frame->raw[1] = Sim_AmpsToRaw(s, s->i_b + n[1], 1.0f);
                break;
        }
    }
    /* Bus voltage through a notional divider is reported by the HAL layer; raw left 0 here. */
    frame->vbus_raw = 0u;
}

float Sim_LoadAngle(const sim_motor_t *s, float field_angle_e)
{
    return AG_WrapPi(field_angle_e - s->theta_e);
}
