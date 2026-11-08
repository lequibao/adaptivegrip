/**
 * @file compliance_estimator.h
 * @brief Relative object compliance from motor behaviour only (brief section 17).
 *
 * Probe: with the finger resting on the object at current I0 and the field frozen, the grip current is stepped
 * to I1 = I0 + dI. A soft object compresses, so the rotor moves toward the field; a rigid one does not. The
 * rotor motion is read from the back-EMF estimate e(t) = (e_d, e_q) in the (static) commanded frame, which the
 * motor layer integrates at the fast loop rate (flux odometer, motor_load_estimate_t::bemf_int_*):
 *
 *   rotor flux in that frame     psi = lambda * exp(-j*delta)
 *   back-EMF                     e   = d(psi)/dt
 *   net rotor displacement       |integral(e - e_bias) dt| = 2 lambda sin(|d(delta)|/2)       (vector integral)
 *   total path length            integral |e - e_bias| dt ~ lambda * path(delta)             (magnitude integral)
 *
 * e_bias is the resistive/offset error of the voltage model; it is measured as the odometer slope in a tail
 * window after the motion has stopped and removed from the probe window. The vector integral is exact below one
 * electrical half-turn (0.58 rad electrical fits a 7-pole-pair BLDC probe; a 50-tooth stepper covers 1.8 degrees
 * mechanical before it saturates), after which the path integral is used (it over-reads an oscillating rotor,
 * so it is a bound).
 *
 *   C_measured = (d(delta)/pole_pairs) / dI          [mechanical rad per A]
 *
 * The rotor is held by two springs in series: the object (k_obj) and the motor's own magnetic spring
 * K_f = Kt * I * pole_pairs * cos(delta_t) (Nm/rad), where delta_t is the load angle the approach loaded the
 * object to. The probe therefore measures 1/(k_obj + K_f); with Kt known the object alone is recovered:
 *
 *   C_m [rad/Nm] = C_measured / (Kt * sin(delta_t))
 *   k_obj        = 1/C_m - K_f            (clamped: a result below ~5 % of K_f is reported as "very soft")
 *   C_relative   = Kt / k_obj             [rad per A, object only]   -> classified by configured thresholds.
 *
 * Friction in the pivot/transmission absorbs part of the torque step and biases the result toward "stiffer".
 * When lambda (flux linkage) is unknown the raw value is reported in V*s per A and the class stays UNKNOWN.
 * No material modulus is claimed.
 */
#ifndef AG_COMPLIANCE_ESTIMATOR_H
#define AG_COMPLIANCE_ESTIMATOR_H

#include "ag_types.h"
#include "system/config.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
    COMP_IDLE = 0,
    COMP_STEP_WAIT,    /**< Step requested; waiting for the gripper to apply it (odometer start taken then). */
    COMP_INTEGRATE,    /**< Motion window. */
    COMP_TAIL,         /**< Bias window (motion finished). */
    COMP_DONE
} compliance_state_t;

typedef struct
{
    const ag_config_t *cfg;
    float    dt;
    compliance_state_t state;
    float    t;
    float    i_before;
    float    i_after;
    float    delta_t;                    /**< Load angle at the probe start (from the standstill tracker). */
    float    friction_nm;                /**< Static friction/detent torque estimate absorbed before motion starts. */
    float    window_s;
    float    tail_s;
    /* odometer snapshots */
    float    acc0_d, acc0_q, acc0_abs;   /**< at the step */
    float    acc1_d, acc1_q, acc1_abs;   /**< end of the motion window */
    float    acc2_d, acc2_q, acc2_abs;   /**< end of the tail */
    float    t_window;                   /**< actual window duration */
    float    t_tail;                     /**< actual tail duration */
    float    bias_d, bias_q;             /**< V, from the tail slope */
    float    vs_vector;                  /**< |integral (e - bias) dt| over the window, V*s */
    float    vs_path;                    /**< integral |e| dt - |bias|*T over the window, V*s */
    float    delta_e_rad;                /**< Estimated electrical displacement. */
    bool     saturated;                  /**< Vector integral saturated: path integral used. */
    ag_compliance_result_t result;
    bool     step_requested;             /**< Gripper must apply i_after, then call Compliance_StepApplied(). */
} compliance_estimator_t;

void  Compliance_Init(compliance_estimator_t *ce, const ag_config_t *cfg, float dt);
/** Begin the probe from the present current and load angle, with the friction torque estimate (Nm, 0 if unknown).
 *  Returns the current to apply; step_requested is set at once. */
float Compliance_Start(compliance_estimator_t *ce, float i_now, float delta_now, float friction_nm);
/** The gripper calls this right after commanding the stepped current, passing the snapshot it acted on. */
void  Compliance_StepApplied(compliance_estimator_t *ce, const motor_state_t *ms_before_step);
/** One gripper-loop update with the latest motor snapshot. Returns true when finished (result valid or not). */
bool  Compliance_Update(compliance_estimator_t *ce, const motor_state_t *ms);
const ag_compliance_result_t *Compliance_Result(const compliance_estimator_t *ce);
/** Classify a relative compliance value using the configured thresholds. */
ag_object_class_t Compliance_Classify(const ag_config_t *cfg, float relative_compliance, bool valid);
const char *Compliance_ClassName(ag_object_class_t c);

#ifdef __cplusplus
}
#endif

#endif /* AG_COMPLIANCE_ESTIMATOR_H */
