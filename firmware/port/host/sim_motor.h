/**
 * @file sim_motor.h
 * @brief Host-side plant model: electrical and mechanical dynamics of a three-phase PMSM, an object spring the
 *        finger pushes into, an open-side hard stop, and the current-sense and ADC chain.
 *
 * Used by the host HAL to close the loop around the real firmware core so that the whole control chain
 * (current loops, synchronous drive, observers, contact detection, compliance probe, state machine) can be
 * exercised and regression tested without hardware. The model is intentionally simple: linear magnetics,
 * sinusoidal back-EMF, viscous + Coulomb friction, optional detent torque. It is a development aid; nothing
 * here is a substitute for the measurements listed in docs/bringup.md.
 */
#ifndef AG_SIM_MOTOR_H
#define AG_SIM_MOTOR_H

#include "ag_types.h"
#include "system/config.h"
#include "hal/ag_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    /* electrical */
    float R;
    float L;
    float lambda;           /**< Flux linkage (Wb). */
    float pole_pairs;
    float vbus;
    /* mechanical */
    float J;                /**< kg m^2 */
    float B;                /**< viscous, Nm s/rad */
    float coulomb;          /**< Nm */
    float detent_nm;        /**< Detent torque amplitude, four periods per electrical turn (0 = off). */
    /* environment */
    float closing_direction;
    bool  object_present;
    float object_angle;     /**< Motor mechanical angle where the finger meets the object. */
    float object_k;         /**< Nm/rad */
    float object_c;         /**< Nm s/rad */
    bool  stop_present;
    float stop_angle;       /**< Open-side hard stop (motor mechanical angle). */
    float stop_k;
    /* measurement */
    float current_noise_a;  /**< Gaussian-ish noise std added to each shunt sample. */
    float offset_error_a;   /**< Static offset error injected per channel (amps). */
    uint8_t substeps;       /**< Electrical sub-steps per PWM period. */
    float bump_nm;          /**< Extra Coulomb friction that comes and goes with position (a screw that binds
                                 once per turn): peak value, 0 = none. */
    float bump_period_rad;  /**< Mechanical period of that friction. */
    float bump_phase_rad;   /**< Position of a peak. */
} sim_params_t;

typedef struct
{
    sim_params_t p;
    const ag_config_t *cfg;
    float    t;
    float    i_a, i_b, i_c;
    float    theta_m;       /**< Mechanical angle (rad). */
    float    omega_m;
    float    theta_e;
    float    torque_e;      /**< Last electromagnetic torque. */
    float    torque_load;   /**< Last external (object/stop) torque. */
    float    object_force_proxy; /**< k * compression, Nm. */
    float    v_a, v_b, v_c; /**< Last applied phase voltages. */
    bool     outputs_enabled;
    uint32_t rng;
} sim_motor_t;

/** Default parameters consistent with the configuration (R, L, pole pairs; lambda derived from Kt or a typical value). */
void Sim_DefaultParams(sim_params_t *p, const ag_config_t *cfg);
/**
 * The motor the simulated grip scenarios are written for: 50 pole pairs, 1.33 ohm, 2 mH, strongly synchronised
 * (damping gain 300), approached at 3 rad/s. Call it on a configuration that holds the defaults, then set Kt
 * (the scenarios use 0.165 Nm/A) and derive again. It is not the 2804 of the bench: that motor's back-EMF is
 * too small for the standstill sensing some of these scenarios exercise.
 *
 * Until 2026-11-25 this was a simulated two-phase stepper with 2 ohm and 3 mH. A three-phase machine with the
 * same Kt and pole pairs has 2/3 of the flux linkage per phase, so R and L are 2/3 of those too: currents,
 * torques, time constants and every ratio of voltages are what they were.
 */
void Sim_ReferenceMotor(ag_config_t *cfg);
/** Plant for that motor: Sim_DefaultParams plus its heavier rotor, its friction and its detent torque. */
void Sim_ReferenceParams(sim_params_t *p, const ag_config_t *cfg);
void Sim_Init(sim_motor_t *s, const ag_config_t *cfg, const sim_params_t *p);
/** Advance one PWM period with the three half-bridge duties. */
void Sim_Step(sim_motor_t *s, const float *duty, uint8_t count, float period_s, bool outputs_enabled);
/** Produce the ADC frame the firmware would see for the present currents. */
void Sim_AdcFrame(const sim_motor_t *s, ag_hal_adc_frame_t *frame, uint32_t timestamp_us);
/** True electrical load angle = field angle - rotor angle (for test assertions). */
float Sim_LoadAngle(const sim_motor_t *s, float field_angle_e);

#ifdef __cplusplus
}
#endif

#endif /* AG_SIM_MOTOR_H */
