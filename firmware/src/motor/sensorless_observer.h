/**
 * @file sensorless_observer.h
 * @brief Rotor-flux observer (Ortega et al. nonlinear observer, as used by VESC) with a PLL for angle and speed,
 *        plus explicit lock/confidence logic. Works for the 3-phase BLDC (alpha/beta from Clarke) and for the
 *        2-phase stepper (alpha/beta = phase quantities).
 *
 * Stator flux estimate x = (x1, x2):
 *     x_dot = v_ab - R i_ab + gamma/2 * (x - L i_ab) * (lambda^2 - |x - L i_ab|^2)
 * Rotor flux  = x - L i_ab,   theta_raw = atan2(rotor_flux_beta, rotor_flux_alpha)
 * PLL: err = wrap(theta_raw - theta); omega += ki*err*dt; theta += (omega + kp*err)*dt
 *
 * Confidence = f(normalized flux-magnitude error, speed above the back-EMF floor). The observer only reports
 * `locked` after confidence has been high for sensorless_switch_time_ms while |omega| exceeds
 * sensorless_switch_speed_rad_s. It never claims an angle at zero speed (brief section 9).
 */
#ifndef AG_SENSORLESS_OBSERVER_H
#define AG_SENSORLESS_OBSERVER_H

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
    float    R;
    float    L;
    float    lambda;
    float    gamma;
    float    x1;
    float    x2;
    float    theta_raw;
    float    theta;
    float    omega;
    float    pll_kp;
    float    pll_ki;
    float    flux_err_norm;      /**< |lambda^2 - |psi|^2| / lambda^2, filtered. */
    ag_lpf_t err_filter;
    ag_lpf_t omega_filter;
    float    omega_filtered;
    float    confidence;
    bool     locked;
    bool     enabled;            /**< False when lambda is unknown: observer cannot run. */
    uint16_t lock_count;
    uint16_t lock_count_limit;
} flux_observer_t;

void  Observer_Init(flux_observer_t *o, const ag_config_t *cfg, float dt);
void  Observer_Reset(flux_observer_t *o, float theta_seed);
/** One step with the applied alpha/beta voltage and measured alpha/beta current. */
void  Observer_Update(flux_observer_t *o, ag_vec2_t v_ab, ag_vec2_t i_ab);
static inline float Observer_Theta(const flux_observer_t *o)      { return o->theta; }
static inline float Observer_Omega(const flux_observer_t *o)      { return o->omega_filtered; }
static inline bool  Observer_Locked(const flux_observer_t *o)     { return o->locked; }
static inline float Observer_Confidence(const flux_observer_t *o) { return o->confidence; }

#ifdef __cplusplus
}
#endif

#endif /* AG_SENSORLESS_OBSERVER_H */
