/**
 * @file load_estimator.h
 * @brief Finger-level torque / force from the motor-level load estimate (brief section 15).
 *
 *     T_finger  = T_motor * G * eta              (G = motor_to_finger_ratio)
 *     F_contact = T_finger / effective_contact_radius
 *
 * The result carries its provenance: ESTIMATED only when the motor constants and the finger geometry are both
 * verified; otherwise only the relative load (0..1 of the configured maximum grip current) is reported.
 * There is no measured force in this design.
 */
#ifndef AG_LOAD_ESTIMATOR_H
#define AG_LOAD_ESTIMATOR_H

#include "ag_types.h"
#include "system/config.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Compute the finger force estimate for the current motor state. */
ag_force_estimate_t LoadEstimator_Compute(const ag_config_t *cfg, const motor_state_t *ms);

/** Motor torque needed for a finger force (0 when the estimate is not meaningful). */
float LoadEstimator_TorqueForForce(const ag_config_t *cfg, float force_n);

/** Current magnitude for a motor torque assuming the field is in quadrature (0 when Kt unknown). */
float LoadEstimator_CurrentForTorque(const ag_config_t *cfg, float torque_nm);

/** True when force in newtons can be quoted (Kt and geometry verified). */
bool  LoadEstimator_ForceMeaningful(const ag_config_t *cfg);

#ifdef __cplusplus
}
#endif

#endif /* AG_LOAD_ESTIMATOR_H */
