/**
 * @file load_estimator.c
 * @brief See load_estimator.h.
 */
#include "gripper/load_estimator.h"
#include "math/ag_math.h"

bool LoadEstimator_ForceMeaningful(const ag_config_t *cfg)
{
    return (cfg->motor.kt_nm_per_a > 0.0f) && cfg->motor.params_verified && cfg->mechanics.geometry_verified &&
           (cfg->mechanics.effective_contact_radius_m > 0.0f);
}

ag_force_estimate_t LoadEstimator_Compute(const ag_config_t *cfg, const motor_state_t *ms)
{
    ag_force_estimate_t f;
    float i_max = AG_Max(cfg->grip.grip_current_max_a, 1e-3f);

    /* Relative load: current level scaled by the load-angle utilisation when known. */
    float util = ms->load.load_angle_valid ? AG_Clamp(ms->load.load_metric, 0.0f, 1.0f) : 1.0f;
    f.relative_load = AG_Clamp(ms->current_target_a / i_max, 0.0f, 1.0f) * util;

    if (LoadEstimator_ForceMeaningful(cfg) && ms->load.torque_valid)
    {
        float t_finger = ms->load.estimated_torque_nm * cfg->mechanics.motor_to_finger_ratio *
                         cfg->mechanics.transmission_efficiency;
        f.estimated_force_n = t_finger / cfg->mechanics.effective_contact_radius_m;
        f.source = AG_FORCE_SOURCE_ESTIMATED;
    }
    else
    {
        f.estimated_force_n = 0.0f;
        f.source = AG_FORCE_SOURCE_NONE;
    }
    return f;
}

float LoadEstimator_TorqueForForce(const ag_config_t *cfg, float force_n)
{
    if (!LoadEstimator_ForceMeaningful(cfg))
    {
        return 0.0f;
    }
    float t_finger = force_n * cfg->mechanics.effective_contact_radius_m;
    float denom = cfg->mechanics.motor_to_finger_ratio * AG_Max(cfg->mechanics.transmission_efficiency, 0.05f);
    return t_finger / denom;
}

float LoadEstimator_CurrentForTorque(const ag_config_t *cfg, float torque_nm)
{
    if (cfg->motor.kt_nm_per_a <= 0.0f)
    {
        return 0.0f;
    }
    return torque_nm / cfg->motor.kt_nm_per_a;
}
