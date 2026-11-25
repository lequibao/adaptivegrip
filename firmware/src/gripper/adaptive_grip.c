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
