/**
 * @file motor_load.h
 * @brief Motor-as-sensor: load angle, back-EMF ratio (stall metric), torque and relative load from electrical
 *        quantities only. Shared by the stepper (2-phase) and BLDC (3-phase) paths.
 *
 * Voltage model in the commanded rotating frame (angle theta_cmd, speed omega_cmd):
 *
 *     v_d = R i_d + L di_d/dt - omega_cmd L i_q + e_d
 *     v_q = R i_q + L di_q/dt + omega_cmd L i_d + e_q
 *
 * With the rotor flux at theta_r = theta_cmd - delta and rotor speed omega_r the back-EMF seen in that frame is
 *
 *     e_d = omega_r * lambda * sin(delta)
 *     e_q = omega_r * lambda * cos(delta)
 *
 * so    delta = atan2(e_d, e_q)  (both components change sign with omega_r, so the sign of the commanded speed
 * resolves the quadrant) and |e| = |omega_r| * lambda. The ratio |e| / (|omega_cmd| * lambda) is ~1 while the
 * rotor is synchronous and falls to 0 when it stalls: this is the primary stall / contact indicator while moving.
 *
 * Torque with the current vector on the commanded axis (magnitude I):
 *     T = Kt * I * sin(delta)              Kt = 1.5 p lambda (BLDC)   or   N_r lambda (stepper)
 *
 * Limits (brief section 9/11): the estimate is meaningless below the back-EMF speed floor; load_angle_valid and
 * contact_confidence reflect that. At standstill the caller must fall back to a position-based or observer-based
 * indicator - this module never claims a load angle at zero speed.
 */
#ifndef AG_MOTOR_LOAD_H
#define AG_MOTOR_LOAD_H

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
    float    kt;                 /**< Effective torque constant used (0 when unknown). */
    float    lambda;             /**< Flux linkage used for the back-EMF expectation (0 when unknown). */
    ag_lpf_t ed_filter;
    ag_lpf_t eq_filter;
    ag_lpf_t ratio_filter;
    ag_lpf_t edf_filter;         /**< Lightly filtered e_d / e_q (400 Hz) for the damping and the contact reflex. */
    ag_lpf_t eqf_filter;
    ag_lpf_t exp_filter;         /**< Expected |e| filtered like e_mag so the ratio compares like with like. */
    ag_lpf_t expf_filter;        /**< Expected |e| filtered like e_fast. */
    ag_lpf_t idf_filter;         /**< Currents filtered (1 kHz) before differentiation: the L di/dt term is noisy. */
    ag_lpf_t iqf_filter;
    float    e_fast;             /**< |e| from the lightly filtered components. */
    float    ratio_fast;         /**< e_fast / e_expected (1 = synchronous, 0 = stalled), lightly filtered. */
    bool     ratio_fast_valid;
    float    omega_sign;         /**< Sign of the commanded speed used for the direction-aware load metric. */
    float    delta_fast;         /**< Load angle from the lightly filtered components (valid with delta_fast_valid). */
    bool     delta_fast_valid;
    float    prev_id;
    float    prev_iq;
    float    e_d;
    float    e_q;
    float    e_mag;
    float    e_expected;
    uint16_t stall_count;
    uint16_t stall_count_limit;
    motor_load_estimate_t out;
} motor_load_t;

void MotorLoad_Init(motor_load_t *ml, const ag_config_t *cfg, float dt);
void MotorLoad_Reset(motor_load_t *ml);

/**
 * Voltage-model update, call once per current-loop period.
 * @param v_dq       voltages applied in the commanded frame (V)
 * @param i_dq       measured currents in the commanded frame (A)
 * @param omega_cmd  commanded electrical speed (rad/s)
 * @param i_mag      current magnitude target (A) used for torque/load scaling
 */
void MotorLoad_UpdateVoltageModel(motor_load_t *ml, ag_vec2_t v_dq, ag_vec2_t i_dq, float omega_cmd, float i_mag);

/**
 * Angle-based update when a trusted rotor angle exists (observer locked, hall, encoder).
 * @param delta  load angle = commanded field angle - rotor angle (electrical rad)
 * @param iq     torque current in the rotor frame (A), used directly for torque when available
 */
void MotorLoad_UpdateFromAngle(motor_load_t *ml, float delta, float iq, float i_mag, bool rotor_speed_known, float omega_rotor, float omega_cmd);

/** Mark the estimate invalid (e.g. PWM off, current zero). */
void MotorLoad_Invalidate(motor_load_t *ml);

const motor_load_estimate_t *MotorLoad_Get(const motor_load_t *ml);

/** Torque from current magnitude and load angle (0 when Kt unknown). */
float MotorLoad_Torque(const motor_load_t *ml, float i_mag, float sin_delta);

#ifdef __cplusplus
}
#endif

#endif /* AG_MOTOR_LOAD_H */
