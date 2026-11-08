/**
 * @file sensorless_observer.c
 * @brief See sensorless_observer.h.
 */
#include "motor/sensorless_observer.h"

void Observer_Init(flux_observer_t *o, const ag_config_t *cfg, float dt)
{
    o->cfg    = cfg;
    o->dt     = dt;
    o->R      = cfg->motor.phase_resistance_ohm;
    o->L      = cfg->motor.phase_inductance_h;
    o->lambda = cfg->motor.flux_linkage_wb;
    o->gamma  = cfg->control.observer_gamma;
    o->enabled = (o->lambda > 0.0f) && (o->gamma > 0.0f);

    /* PLL: standard second-order design, w_n = 2 pi f, kp = 2 zeta w_n, ki = w_n^2 (zeta = 1). */
    float wn  = AG_TWO_PI * cfg->control.pll_bandwidth_hz;
    o->pll_kp = 2.0f * wn;
    o->pll_ki = wn * wn;

    AG_LPF_Init(&o->err_filter, 20.0f, dt);
    AG_LPF_Init(&o->omega_filter, 100.0f, dt);
    o->lock_count_limit = (uint16_t) AG_Max(1.0f, (cfg->control.sensorless_switch_time_ms * 1e-3f) / dt);
    Observer_Reset(o, 0.0f);
}

void Observer_Reset(flux_observer_t *o, float theta_seed)
{
    o->theta     = AG_WrapPi(theta_seed);
    o->theta_raw = o->theta;
    o->omega     = 0.0f;
    o->omega_filtered = 0.0f;
    o->x1 = o->lambda * cosf(o->theta);
    o->x2 = o->lambda * sinf(o->theta);
    AG_LPF_Reset(&o->err_filter, 1.0f);
    AG_LPF_Reset(&o->omega_filter, 0.0f);
    o->flux_err_norm = 1.0f;
    o->confidence    = 0.0f;
    o->locked        = false;
    o->lock_count    = 0u;
}

void Observer_Update(flux_observer_t *o, ag_vec2_t v_ab, ag_vec2_t i_ab)
{
    if (!o->enabled)
    {
        o->locked     = false;
        o->confidence = 0.0f;
        return;
    }

    float L_ia = o->L * i_ab.x;
    float L_ib = o->L * i_ab.y;
    float R_ia = o->R * i_ab.x;
    float R_ib = o->R * i_ab.y;

    float psi_a = o->x1 - L_ia;
    float psi_b = o->x2 - L_ib;
    float lambda2 = o->lambda * o->lambda;
    float err = lambda2 - (psi_a * psi_a + psi_b * psi_b);

    float x1_dot = -R_ia + v_ab.x + 0.5f * o->gamma * psi_a * err;
    float x2_dot = -R_ib + v_ab.y + 0.5f * o->gamma * psi_b * err;
    o->x1 += x1_dot * o->dt;
    o->x2 += x2_dot * o->dt;

    /* Keep the state bounded: the flux magnitude cannot physically exceed ~2x lambda. */
    psi_a = o->x1 - L_ia;
    psi_b = o->x2 - L_ib;
    float mag2 = psi_a * psi_a + psi_b * psi_b;
    if (mag2 > 4.0f * lambda2)
    {
        float scale = 2.0f * o->lambda / sqrtf(mag2);
        o->x1 = L_ia + psi_a * scale;
        o->x2 = L_ib + psi_b * scale;
    }

    o->theta_raw = atan2f(psi_b, psi_a);

    /* PLL */
    float e = AG_WrapPi(o->theta_raw - o->theta);
    o->omega += o->pll_ki * e * o->dt;
    o->theta  = AG_WrapPi(o->theta + (o->omega + o->pll_kp * e) * o->dt);
    o->omega_filtered = AG_LPF_Update(&o->omega_filter, o->omega);

    /* Confidence: flux magnitude consistency and speed above the back-EMF floor. */
    float err_norm = AG_Abs(err) / lambda2;
    o->flux_err_norm = AG_LPF_Update(&o->err_filter, err_norm);
    float c_flux  = AG_Clamp(1.0f - o->flux_err_norm / 0.5f, 0.0f, 1.0f);
    float w_abs   = AG_Abs(o->omega_filtered);
    float floor_w = o->cfg->motor.bemf_speed_floor_rad_s;
    float c_speed = AG_Clamp((w_abs - floor_w) / AG_Max(floor_w, 1.0f), 0.0f, 1.0f);
    o->confidence = c_flux * c_speed;

    bool good = (o->confidence > 0.5f) && (w_abs > o->cfg->control.sensorless_switch_speed_rad_s);
    if (good)
    {
        if (o->lock_count < 0xFFFFu) { o->lock_count++; }
        if (o->lock_count >= o->lock_count_limit) { o->locked = true; }
    }
    else
    {
        /* Lose lock quickly when the speed drops below the floor or the flux error explodes. */
        bool bad = (o->confidence < 0.2f) || (w_abs < floor_w);
        if (bad)
        {
            o->lock_count = 0u;
            o->locked     = false;
        }
    }
}
