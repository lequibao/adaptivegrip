/**
 * @file motor_load.c
 * @brief See motor_load.h.
 */
#include "motor/motor_load.h"

void MotorLoad_Init(motor_load_t *ml, const ag_config_t *cfg, float dt)
{
    ml->cfg = cfg;
    ml->dt  = dt;
    ml->kt     = (cfg->motor.kt_nm_per_a > 0.0f) ? cfg->motor.kt_nm_per_a : 0.0f;
    ml->lambda = (cfg->motor.flux_linkage_wb > 0.0f) ? cfg->motor.flux_linkage_wb : 0.0f;
    AG_LPF_Init(&ml->ed_filter, cfg->control.load_angle_filter_hz, dt);
    AG_LPF_Init(&ml->eq_filter, cfg->control.load_angle_filter_hz, dt);
    AG_LPF_Init(&ml->ratio_filter, cfg->control.load_angle_filter_hz * 0.5f, dt);
    AG_LPF_Init(&ml->edf_filter, 400.0f, dt);
    AG_LPF_Init(&ml->eqf_filter, 400.0f, dt);
    AG_LPF_Init(&ml->exp_filter, cfg->control.load_angle_filter_hz, dt);
    AG_LPF_Init(&ml->expf_filter, 400.0f, dt);
    AG_LPF_Init(&ml->idf_filter, 1000.0f, dt);
    AG_LPF_Init(&ml->iqf_filter, 1000.0f, dt);
    float debounce_s = cfg->contact.contact_debounce_ms * 1e-3f;
    ml->stall_count_limit = (uint16_t) AG_Max(1.0f, debounce_s / dt);
    MotorLoad_Reset(ml);
}

void MotorLoad_Reset(motor_load_t *ml)
{
    AG_LPF_Reset(&ml->ed_filter, 0.0f);
    AG_LPF_Reset(&ml->eq_filter, 0.0f);
    AG_LPF_Reset(&ml->ratio_filter, 1.0f);
    AG_LPF_Reset(&ml->edf_filter, 0.0f);
    AG_LPF_Reset(&ml->eqf_filter, 0.0f);
    AG_LPF_Reset(&ml->exp_filter, 0.0f);
    AG_LPF_Reset(&ml->expf_filter, 0.0f);
    AG_LPF_Reset(&ml->idf_filter, 0.0f);
    AG_LPF_Reset(&ml->iqf_filter, 0.0f);
    ml->e_fast = 0.0f;
    ml->ratio_fast = 1.0f;
    ml->ratio_fast_valid = false;
    ml->omega_sign = 1.0f;
    ml->delta_fast = 0.0f;
    ml->delta_fast_valid = false;
    ml->prev_id = 0.0f;
    ml->prev_iq = 0.0f;
    ml->e_d = ml->e_q = ml->e_mag = ml->e_expected = 0.0f;
    ml->stall_count = 0u;

    motor_load_estimate_t *o = &ml->out;
    o->estimated_torque_nm = 0.0f;
    o->torque_valid        = false;
    o->load_metric         = 0.0f;
    o->load_angle_rad      = 0.0f;
    o->load_angle_valid    = false;
    o->bemf_ratio          = 1.0f;
    o->bemf_mag_v          = 0.0f;
    o->bemf_d_v            = 0.0f;
    o->bemf_q_v            = 0.0f;
    o->contact_confidence  = 0.0f;
    o->contact_detected    = false;
    o->stall_detected      = false;
}

float MotorLoad_Torque(const motor_load_t *ml, float i_mag, float sin_delta)
{
    if (ml->kt <= 0.0f)
    {
        return 0.0f;
    }
    return ml->kt * i_mag * sin_delta;
}

static void MotorLoad_Finish(motor_load_t *ml, float delta, bool angle_valid, float i_mag, float ratio, bool ratio_valid,
                             float ratio_fast)
{
    motor_load_estimate_t *o = &ml->out;
    o->load_angle_rad   = delta;
    o->load_angle_valid = angle_valid;

    float s = angle_valid ? sinf(delta) : 0.0f;
    /* Load metric: fraction of the pull-out torque used to RESIST the commanded motion (rotor lagging in the
     * direction of travel), 0..1. Braking (rotor ahead while decelerating) is not load and reads 0. */
    o->load_metric = angle_valid ? AG_Max(0.0f, ml->omega_sign * s) : 0.0f;

    o->estimated_torque_nm = MotorLoad_Torque(ml, i_mag, s);
    o->torque_valid        = angle_valid && (ml->kt > 0.0f) && ml->cfg->motor.params_verified;

    o->bemf_ratio = ratio_valid ? ratio : 1.0f;

    /* Stall: back-EMF collapsed while the field keeps moving. Debounced over contact_debounce_ms; the counter
     * decays instead of resetting so that the speed spikes of a slipping rotor do not mask a stall. */
    bool stall_now = ratio_valid && (ratio < ml->cfg->contact.bemf_ratio_threshold);
    if (stall_now)
    {
        if (ml->stall_count < 0xFFFFu) { ml->stall_count++; }
    }
    else if (ml->stall_count > 0u)
    {
        ml->stall_count--;
    }
    o->stall_detected = (ml->stall_count >= ml->stall_count_limit);

    /* Fused contact confidence: load angle approaching 90 degrees and/or back-EMF collapsing. The stall term uses
     * the lightly filtered ratio so that a hard impact is seen within a millisecond (the reflex depends on it). */
    float c_load  = angle_valid ? AG_Clamp((o->load_metric - 0.3f) / 0.6f, 0.0f, 1.0f) : 0.0f;
    float c_stall = ratio_valid ? AG_Clamp(1.0f - ratio_fast / AG_Max(ml->cfg->contact.bemf_ratio_threshold * 2.0f, 1e-3f), 0.0f, 1.0f) : 0.0f;
    float conf = AG_Max(c_load, c_stall);
    if (o->stall_detected)
    {
        conf = AG_Max(conf, 0.9f);
    }
    o->contact_confidence = conf;
    o->contact_detected   = (conf >= ml->cfg->contact.confidence_threshold);
}

void MotorLoad_UpdateVoltageModel(motor_load_t *ml, ag_vec2_t v_dq, ag_vec2_t i_dq, float omega_cmd, float i_mag)
{
    const ag_motor_params_t *m = &ml->cfg->motor;
    float R  = m->phase_resistance_ohm;
    float Ld = m->phase_inductance_h;
    float Lq = (m->phase_inductance_q_h > 0.0f) ? m->phase_inductance_q_h : Ld;

    /* Differentiate lightly filtered currents: sample noise through L/dt would otherwise swamp the back-EMF. */
    float idf = AG_LPF_Update(&ml->idf_filter, i_dq.x);
    float iqf = AG_LPF_Update(&ml->iqf_filter, i_dq.y);
    float did = (idf - ml->prev_id) / ml->dt;
    float diq = (iqf - ml->prev_iq) / ml->dt;
    ml->prev_id = idf;
    ml->prev_iq = iqf;

    float ed_raw = v_dq.x - R * i_dq.x - Ld * did + omega_cmd * Lq * i_dq.y;
    float eq_raw = v_dq.y - R * i_dq.y - Lq * diq - omega_cmd * Ld * i_dq.x;

    ml->e_d = AG_LPF_Update(&ml->ed_filter, ed_raw);
    ml->e_q = AG_LPF_Update(&ml->eq_filter, eq_raw);
    ml->e_mag = sqrtf(ml->e_d * ml->e_d + ml->e_q * ml->e_q);
    /* Flux odometer for the compliance probe (integrated at the fast rate so nothing is missed). */
    ml->out.bemf_int_d_vs   += ed_raw * ml->dt;
    ml->out.bemf_int_q_vs   += eq_raw * ml->dt;
    ml->out.bemf_int_abs_vs += sqrtf(ed_raw * ed_raw + eq_raw * eq_raw) * ml->dt;
    float edf = AG_LPF_Update(&ml->edf_filter, ed_raw);
    float eqf = AG_LPF_Update(&ml->eqf_filter, eq_raw);
    ml->e_fast = sqrtf(edf * edf + eqf * eqf);
    ml->out.bemf_mag_v = ml->e_mag;
    ml->out.bemf_d_v   = ml->e_d;
    ml->out.bemf_q_v   = ml->e_q;

    bool  speed_ok = AG_Abs(omega_cmd) > m->bemf_speed_floor_rad_s;
    float ratio    = 1.0f;
    float ratio_fast = 1.0f;
    bool  ratio_valid = false;
    if (ml->lambda > 0.0f)
    {
        float e_inst = AG_Abs(omega_cmd) * ml->lambda;
        ml->e_expected = AG_LPF_Update(&ml->exp_filter, e_inst);          /* same lag as e_mag */
        float e_exp_fast = AG_LPF_Update(&ml->expf_filter, e_inst);        /* same lag as e_fast */
        if (speed_ok && (ml->e_expected > 1e-3f))
        {
            ratio      = AG_LPF_Update(&ml->ratio_filter, AG_Clamp(ml->e_mag / ml->e_expected, 0.0f, 2.0f));
            ratio_fast = AG_Clamp(ml->e_fast / AG_Max(e_exp_fast, 1e-3f), 0.0f, 2.0f);
            ratio_valid = true;
        }
        else
        {
            AG_LPF_Reset(&ml->ratio_filter, 1.0f);
        }
    }
    else
    {
        ml->e_expected = 0.0f;
    }
    ml->ratio_fast = ratio_fast;
    ml->ratio_fast_valid = ratio_valid;

    /* Load angle needs a usable back-EMF magnitude: above the floor and above twice the R*I error budget (the
     * configured uncertainty of R; this was a fixed 10 %, which at 0.6 A made the estimate drop out as soon as a
     * load slowed the rotor to three quarters of its speed, i.e. during every contact [vise, 2026-11-24]). */
    float e_floor = 2.0f * m->resistance_uncertainty * R * AG_Max(i_mag, 1e-3f);
    bool  angle_valid = speed_ok && (ml->e_mag > e_floor) && (ratio_valid ? (ratio > 0.1f) : true);
    float sgn   = (omega_cmd >= 0.0f) ? 1.0f : -1.0f;
    ml->omega_sign = sgn;
    float delta = angle_valid ? atan2f(sgn * ml->e_d, sgn * ml->e_q) : ml->out.load_angle_rad;

    ml->delta_fast_valid = speed_ok && (ml->e_fast > e_floor);
    if (ml->delta_fast_valid)
    {
        ml->delta_fast = atan2f(sgn * edf, sgn * eqf);
    }

    MotorLoad_Finish(ml, delta, angle_valid, i_mag, ratio, ratio_valid, ratio_fast);
}

void MotorLoad_UpdateFromAngle(motor_load_t *ml, float delta, float iq, float i_mag, bool rotor_speed_known, float omega_rotor, float omega_cmd)
{
    float ratio = 1.0f;
    bool  ratio_valid = false;
    if (rotor_speed_known && (AG_Abs(omega_cmd) > ml->cfg->motor.bemf_speed_floor_rad_s))
    {
        ratio       = AG_Clamp(AG_Abs(omega_rotor) / AG_Abs(omega_cmd), 0.0f, 2.0f);
        ratio_valid = true;
    }
    ml->omega_sign = (omega_cmd >= 0.0f) ? 1.0f : -1.0f;
    MotorLoad_Finish(ml, AG_WrapPi(delta), true, i_mag, ratio, ratio_valid, ratio);
    ml->ratio_fast = ratio;
    ml->ratio_fast_valid = ratio_valid;
    ml->delta_fast = AG_WrapPi(delta);
    ml->delta_fast_valid = true;
    ml->out.bemf_mag_v = rotor_speed_known ? AG_Abs(omega_rotor) * ml->lambda : 0.0f;
    ml->out.bemf_d_v   = ml->out.bemf_mag_v * sinf(delta);
    ml->out.bemf_q_v   = ml->out.bemf_mag_v * cosf(delta);
    ml->out.bemf_int_d_vs   += ml->out.bemf_d_v * ml->dt;
    ml->out.bemf_int_q_vs   += ml->out.bemf_q_v * ml->dt;
    ml->out.bemf_int_abs_vs += ml->out.bemf_mag_v * ml->dt;
    /* With a rotor frame available, torque comes straight from iq. */
    if (ml->kt > 0.0f)
    {
        ml->out.estimated_torque_nm = ml->kt * iq;
    }
}

void MotorLoad_Invalidate(motor_load_t *ml)
{
    ml->out.load_angle_valid   = false;
    ml->out.torque_valid       = false;
    ml->out.load_metric        = 0.0f;
    ml->out.contact_confidence = 0.0f;
    ml->out.contact_detected   = false;
    ml->out.stall_detected     = false;
    ml->out.bemf_ratio         = 1.0f;
    ml->stall_count            = 0u;
    ml->ratio_fast             = 1.0f;
    ml->delta_fast_valid       = false;
    AG_LPF_Reset(&ml->ratio_filter, 1.0f);
}

const motor_load_estimate_t *MotorLoad_Get(const motor_load_t *ml)
{
    return &ml->out;
}
