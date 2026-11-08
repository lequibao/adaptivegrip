/**
 * @file adaptive_grip.c
 * @brief See adaptive_grip.h.
 */
#include "gripper/adaptive_grip.h"
#include "math/ag_math.h"

float Adaptive_HoldCurrent(const ag_config_t *cfg, ag_object_class_t object_class)
{
    float a;
    switch (object_class)
    {
        case AG_OBJECT_SOFT:   a = cfg->grip.hold_current_soft_a;   break;
        case AG_OBJECT_MEDIUM: a = cfg->grip.hold_current_medium_a; break;
        case AG_OBJECT_RIGID:  a = cfg->grip.hold_current_rigid_a;  break;
        default:               a = cfg->grip.hold_current_unknown_a; break;
    }
    return AG_Clamp(a, 0.0f, cfg->grip.grip_current_max_a);
}

void Adaptive_SlipInit(slip_monitor_t *sm, const ag_config_t *cfg, float dt)
{
    sm->cfg = cfg;
    sm->dt  = dt;
    sm->above_limit = (uint16_t) AG_Max(1.0f, 0.010f / dt); /* 10 ms of motion */
    Adaptive_SlipReset(sm);
}

void Adaptive_SlipReset(slip_monitor_t *sm)
{
    sm->above_count  = 0u;
    sm->refractory_s = 0.0f;
    sm->events       = 0u;
    sm->suspected    = false;
}

bool Adaptive_SlipUpdate(slip_monitor_t *sm, const motor_state_t *ms)
{
    if (!sm->cfg->grip.slip_monitor_enabled)
    {
        return false;
    }
    if (sm->refractory_s > 0.0f)
    {
        sm->refractory_s -= sm->dt;
        return false;
    }
    /* Only meaningful with a frozen field (no commanded motion). */
    if (ms->velocity_cmd_rad_s != 0.0f)
    {
        sm->above_count = 0u;
        return false;
    }
    if (ms->load.bemf_mag_v > sm->cfg->grip.slip_bemf_threshold_v)
    {
        if (sm->above_count < 0xFFFFu) { sm->above_count++; }
        if (sm->above_count >= sm->above_limit)
        {
            sm->above_count  = 0u;
            sm->refractory_s = 0.200f;
            sm->events++;
            sm->suspected = true;
            return true;
        }
    }
    else
    {
        sm->above_count = 0u;
    }
    return false;
}

void Adaptive_SlipAck(slip_monitor_t *sm)
{
    sm->suspected = false;
}

float Adaptive_SlipResponse(const ag_config_t *cfg, float current_hold_a)
{
    return AG_Min(current_hold_a + cfg->grip.slip_current_step_a, cfg->grip.grip_current_max_a);
}
