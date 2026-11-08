/**
 * @file contact_detection.c
 * @brief See contact_detection.h.
 */
#include "gripper/contact_detection.h"
#include "math/ag_math.h"

void Contact_Init(contact_detector_t *cd, const ag_config_t *cfg, float dt)
{
    cd->cfg = cfg;
    cd->dt  = dt;
    cd->count_limit = (uint16_t) AG_Max(1.0f, (cfg->contact.contact_debounce_ms * 1e-3f) / dt);
    Contact_Stop(cd);
}

void Contact_Start(contact_detector_t *cd, float mech_angle_now)
{
    cd->t_since_start    = 0.0f;
    cd->count            = 0u;
    cd->armed            = true;
    cd->detected         = false;
    cd->confidence       = 0.0f;
    cd->start_mech_angle = mech_angle_now;
    cd->travel_rad       = 0.0f;
}

void Contact_Stop(contact_detector_t *cd)
{
    cd->armed      = false;
    cd->detected   = false;
    cd->count      = 0u;
    cd->confidence = 0.0f;
    cd->t_since_start = 0.0f;
    cd->travel_rad = 0.0f;
}

bool Contact_Update(contact_detector_t *cd, const motor_state_t *ms)
{
    if (!cd->armed)
    {
        return false;
    }
    if (cd->detected)
    {
        return true;
    }
    const ag_contact_cfg_t *c = &cd->cfg->contact;
    cd->t_since_start += cd->dt;
    cd->travel_rad = AG_Abs(ms->mech_angle_cmd_rad - cd->start_mech_angle);

    /* Motor-level fused confidence (load angle, back-EMF ratio, stall). */
    float conf = ms->load.contact_confidence;

    /* Closed loop / observer: velocity collapse relative to the command. */
    if (ms->observer_locked && (AG_Abs(ms->velocity_cmd_rad_s) > c->minimum_closing_velocity))
    {
        float ratio = AG_Abs(ms->velocity_est_rad_s) / AG_Abs(ms->velocity_cmd_rad_s);
        float c_vel = AG_Clamp((0.5f - ratio) / 0.4f, 0.0f, 1.0f);
        conf = AG_Max(conf, c_vel);
    }

    /* Torque threshold, only when the estimate is meaningful. */
    if (ms->load.torque_valid && (c->torque_threshold_nm > 0.0f) &&
        (AG_Abs(ms->load.estimated_torque_nm) > c->torque_threshold_nm))
    {
        conf = AG_Max(conf, 0.85f);
    }

    /* Load threshold on the relative metric. */
    if (ms->load.load_angle_valid && (ms->load.load_metric > c->load_threshold))
    {
        conf = AG_Max(conf, 0.75f);
    }

    cd->confidence = conf;

    /* Gates: let the drive accelerate first and require real commanded motion. */
    bool gated = (cd->t_since_start < c->minimum_close_time_ms * 1e-3f) ||
                 (AG_Abs(ms->velocity_cmd_rad_s) < c->minimum_closing_velocity);
    if (gated)
    {
        cd->count = 0u;
        return false;
    }

    if (conf >= c->confidence_threshold)
    {
        if (cd->count < 0xFFFFu) { cd->count++; }
    }
    else if (cd->count > 0u)
    {
        cd->count--;
    }

    if (cd->count >= cd->count_limit)
    {
        cd->detected = true;
    }
    return cd->detected;
}
