/**
 * @file compliance_estimator.h
 * @brief Object class from a relative compliance figure (brief section 17).
 *
 * The figure itself comes from the approach (gripper.c, Gripper_DynamicCompliance): how far the motor travels
 * while the load angle rises from the start of the measuring window to the stop, per amp of torque-producing
 * current. It is the object's compliance as the motor sees it, in mechanical rad per A (Kt / k_object), with the
 * mechanism's own give in it. This module only sorts it into a class with the configured limits. No material
 * modulus is claimed.
 *
 * A probe at standstill (a current step with the field frozen, the rotor movement read from the integrated
 * back-EMF) lived here until 2026-11-25. It worked in simulation and not on the 2804: see the engineering log,
 * 2026-11-22.
 */
#ifndef AG_COMPLIANCE_ESTIMATOR_H
#define AG_COMPLIANCE_ESTIMATOR_H

#include "ag_types.h"
#include "system/config.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Classify a relative compliance value using the configured thresholds. */
ag_object_class_t Compliance_Classify(const ag_config_t *cfg, float relative_compliance, bool valid);
const char *Compliance_ClassName(ag_object_class_t c);

#ifdef __cplusplus
}
#endif

#endif /* AG_COMPLIANCE_ESTIMATOR_H */
