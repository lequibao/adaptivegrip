/**
 * @file compliance_estimator.c
 * @brief See compliance_estimator.h.
 */
#include "gripper/compliance_estimator.h"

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
