/**
 * @file compliance_estimator.c
 * @brief See compliance_estimator.h.
 */
#include "gripper/compliance_estimator.h"
#include "math/ag_math.h"

#define COMP_TAIL_S 0.040f

void Compliance_Init(compliance_estimator_t *ce, const ag_config_t *cfg, float dt)
{
    ce->cfg      = cfg;
    ce->dt       = dt;
    ce->state    = COMP_IDLE;
    ce->window_s = cfg->grip.compliance_probe_window_ms * 1e-3f;
    ce->tail_s   = COMP_TAIL_S;
    ce->result.object_class        = AG_OBJECT_UNKNOWN;
    ce->result.relative_compliance = 0.0f;
    ce->result.measured_compliance = 0.0f;
    ce->result.field_stiffness     = 0.0f;
    ce->result.valid               = false;
    ce->step_requested = false;
}

float Compliance_Start(compliance_estimator_t *ce, float i_now, float delta_now, float friction_nm)
{
    ce->i_before = i_now;
    ce->i_after  = AG_Min(i_now + ce->cfg->grip.compliance_probe_delta_a, ce->cfg->grip.grip_current_max_a);
    ce->delta_t  = AG_Clamp(delta_now, 0.2f, AG_HALF_PI);
    ce->friction_nm = AG_Max(friction_nm, 0.0f);
    ce->t = 0.0f;
    ce->vs_vector = ce->vs_path = 0.0f;
    ce->delta_e_rad = 0.0f;
    ce->saturated = false;
    ce->bias_d = ce->bias_q = 0.0f;
    ce->state = COMP_STEP_WAIT;
    ce->step_requested = true;
    ce->result.valid = false;
    ce->result.object_class = AG_OBJECT_UNKNOWN;
    return ce->i_after;
}

void Compliance_StepApplied(compliance_estimator_t *ce, const motor_state_t *ms_before_step)
{
    if (ce->state != COMP_STEP_WAIT)
    {
        return;
    }
    ce->acc0_d   = ms_before_step->load.bemf_int_d_vs;
    ce->acc0_q   = ms_before_step->load.bemf_int_q_vs;
    ce->acc0_abs = ms_before_step->load.bemf_int_abs_vs;
    ce->t = 0.0f;
    ce->step_requested = false;
    ce->state = COMP_INTEGRATE;
}

static void Compliance_Finish(compliance_estimator_t *ce)
{
    const ag_config_t *cfg = ce->cfg;
    float di = ce->i_after - ce->i_before;

    /* Bias from the tail slope, removed from the motion window. */
    float t_tail = AG_Max(ce->t_tail, 1e-3f);
    ce->bias_d = (ce->acc2_d - ce->acc1_d) / t_tail;
    ce->bias_q = (ce->acc2_q - ce->acc1_q) / t_tail;
    float bias_abs = (ce->acc2_abs - ce->acc1_abs) / t_tail;

    float vx = (ce->acc1_d - ce->acc0_d) - ce->bias_d * ce->t_window;
    float vy = (ce->acc1_q - ce->acc0_q) - ce->bias_q * ce->t_window;
    ce->vs_vector = sqrtf(vx * vx + vy * vy);
    ce->vs_path   = AG_Max((ce->acc1_abs - ce->acc0_abs) - bias_abs * ce->t_window, ce->vs_vector);

    ce->state = COMP_DONE;
    if (di <= 1e-3f)
    {
        ce->result.valid = false;
        ce->result.object_class = AG_OBJECT_UNKNOWN;
        return;
    }

    float lambda = cfg->motor.flux_linkage_wb;
    if ((lambda > 0.0f) && (cfg->motor.pole_pairs > 0u))
    {
        float ratio = ce->vs_vector / (2.0f * lambda);
        if (ratio < 0.95f)
        {
            ce->delta_e_rad = 2.0f * asinf(ratio);
            ce->saturated   = false;
        }
        else
        {
            ce->delta_e_rad = ce->vs_path / lambda;   /* bound: path length of an oscillating rotor */
            ce->saturated   = true;
        }
        float pp         = (float) cfg->motor.pole_pairs;
        float theta_mech = ce->delta_e_rad / pp;
        ce->result.measured_compliance = theta_mech / di;

        /* Remove the motor's magnetic spring (series with the object). */
        float kt = cfg->motor.kt_nm_per_a;
        /* The rotor relaxes toward the field during the step: evaluate the magnetic spring at the mid angle. */
        float delta_mid = AG_Clamp(ce->delta_t - 0.5f * ce->delta_e_rad, 0.1f, AG_HALF_PI);
        float sin_t = sinf(ce->delta_t);
        float cos_m = cosf(delta_mid);
        if (kt > 0.0f)
        {
            /* Torque increment delivered at the start angle, minus the static friction that must be overcome
             * before anything moves (never remove more than 60 % of it). */
            float d_torque_raw = kt * di * sin_t;
            float d_torque = AG_Max(d_torque_raw - ce->friction_nm, 0.4f * d_torque_raw);
            float c_m      = theta_mech / AG_Max(d_torque, 1e-6f);  /* rad/Nm, series combination */
            float k_field  = kt * ce->i_after * pp * cos_m;         /* Nm/rad */
            float inv_cm   = 1.0f / AG_Max(c_m, 1e-6f);
            float k_obj    = inv_cm - k_field;
            float k_min    = 0.05f * k_field;                        /* below this the correction is not resolvable */
            if (k_obj < k_min) { k_obj = k_min; }
            ce->result.field_stiffness     = k_field;
            ce->result.relative_compliance = kt / k_obj;             /* rad per A, object only */
        }
        else
        {
            ce->result.field_stiffness     = 0.0f;
            ce->result.relative_compliance = ce->result.measured_compliance;
        }
        ce->result.valid = true;
        ce->result.object_class = Compliance_Classify(cfg, ce->result.relative_compliance, true);
    }
    else
    {
        /* Flux linkage unknown: report V*s per A (path length), no class. */
        ce->result.measured_compliance = ce->vs_path / di;
        ce->result.relative_compliance = ce->result.measured_compliance;
        ce->result.field_stiffness     = 0.0f;
        ce->result.valid = false;
        ce->result.object_class = AG_OBJECT_UNKNOWN;
    }
}

bool Compliance_Update(compliance_estimator_t *ce, const motor_state_t *ms)
{
    switch (ce->state)
    {
        case COMP_INTEGRATE:
            ce->t += ce->dt;
            if (ce->t >= ce->window_s)
            {
                ce->acc1_d   = ms->load.bemf_int_d_vs;
                ce->acc1_q   = ms->load.bemf_int_q_vs;
                ce->acc1_abs = ms->load.bemf_int_abs_vs;
                ce->t_window = ce->t;
                ce->t = 0.0f;
                ce->state = COMP_TAIL;
            }
            break;

        case COMP_TAIL:
            ce->t += ce->dt;
            if (ce->t >= ce->tail_s)
            {
                ce->acc2_d   = ms->load.bemf_int_d_vs;
                ce->acc2_q   = ms->load.bemf_int_q_vs;
                ce->acc2_abs = ms->load.bemf_int_abs_vs;
                ce->t_tail   = ce->t;
                Compliance_Finish(ce);
            }
            break;

        case COMP_STEP_WAIT:
        case COMP_IDLE:
        case COMP_DONE:
        default:
            break;
    }
    return ce->state == COMP_DONE;
}

const ag_compliance_result_t *Compliance_Result(const compliance_estimator_t *ce)
{
    return &ce->result;
}

ag_object_class_t Compliance_Classify(const ag_config_t *cfg, float relative_compliance, bool valid)
{
    if (!valid)
    {
        return AG_OBJECT_UNKNOWN;
    }
    if (relative_compliance >= cfg->grip.compliance_soft_threshold)
    {
        return AG_OBJECT_SOFT;
    }
    if (relative_compliance <= cfg->grip.compliance_rigid_threshold)
    {
        return AG_OBJECT_RIGID;
    }
    return AG_OBJECT_MEDIUM;
}

const char *Compliance_ClassName(ag_object_class_t c)
{
    switch (c)
    {
        case AG_OBJECT_SOFT:   return "soft";
        case AG_OBJECT_MEDIUM: return "medium";
        case AG_OBJECT_RIGID:  return "rigid";
        default:               return "unknown";
    }
}
