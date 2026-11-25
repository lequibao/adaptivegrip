/**
 * @file foc.h
 * @brief d/q current regulation.
 *
 * Chain: phase currents -> Clarke -> Park(theta) -> PI(d), PI(q) with cross-coupling feed-forward ->
 *        voltage-vector limit -> inverse Park -> alpha/beta voltages (the power stage turns them into duties).
 */
#ifndef AG_FOC_H
#define AG_FOC_H

#include "ag_types.h"
#include "system/config.h"
#include "math/ag_math.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    const ag_config_t *cfg;
    float    dt;
    ag_pi_t  pi_d;
    ag_pi_t  pi_q;
    float    v_limit;        /**< Max |v_dq| (V), set per period from vbus. */
    float    sin_t;
    float    cos_t;
    ag_vec2_t i_ab;
    ag_vec2_t i_dq;
    ag_vec2_t v_dq;
    ag_vec2_t v_ab;
    bool     saturated;
} foc_t;

void      FOC_Init(foc_t *f, const ag_config_t *cfg, float dt);
void      FOC_Reset(foc_t *f);
/** Override gains (identification results / tuning). */
void      FOC_SetGains(foc_t *f, float kp, float ki);
/**
 * One regulation step.
 * @param i        measured phase currents
 * @param theta    frame angle (electrical rad)
 * @param id_ref   d-axis current reference (A)
 * @param iq_ref   q-axis current reference (A)
 * @param omega_e  electrical speed of the frame for decoupling (rad/s)
 * @param v_max    maximum voltage vector magnitude (V)
 * @return alpha/beta voltages to apply
 */
ag_vec2_t FOC_Update(foc_t *f, const ag_phase_currents_t *i, float theta, float id_ref, float iq_ref, float omega_e, float v_max);

/** Open-loop voltage output (identification / debug): sets v_dq directly and returns v_ab. */
ag_vec2_t FOC_OpenLoopVoltage(foc_t *f, const ag_phase_currents_t *i, float theta, float vd, float vq);

#ifdef __cplusplus
}
#endif

#endif /* AG_FOC_H */
