/**
 * @file odometer.h
 * @brief Flux odometer: rotor displacement at standstill from the integrated back-EMF estimate.
 *
 * With the field frozen (or stepped) the commanded frame is static, so the rotor flux vector in that frame is
 * psi = lambda * exp(-j*delta) and the integral of the back-EMF estimate between two instants equals the change
 * of psi. The motor layer keeps the running integrals (motor_load_estimate_t::bemf_int_*); this helper turns two
 * readings into an electrical displacement:
 *
 *     |psi(b) - psi(a)| = 2 lambda sin(|d(delta)| / 2)   ->   |d(delta)| = 2 asin(|integral| / (2 lambda))
 *
 * valid for |d(delta)| < pi (one electrical half-turn per step). The resistive model error integrates as a
 * constant bias; it is measured as the odometer slope over a quiet interval and subtracted.
 *
 * This is the only rotor-position information available at zero speed in this project and it is incremental:
 * it tracks changes of the load angle from a known starting point (the last dynamic estimate before the rotor
 * stopped), it does not measure the absolute angle.
 */
#ifndef AG_ODOMETER_H
#define AG_ODOMETER_H

#include "ag_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    float d;       /**< integral e_d dt, V*s */
    float q;       /**< integral e_q dt, V*s */
    float abs;     /**< integral |e| dt, V*s */
    float t_s;     /**< time stamp (s) */
} odo_t;

/** Snapshot the odometer from a motor state at time @p t_s. */
odo_t Odo_Read(const motor_state_t *ms, float t_s);
/** Bias (V) from a quiet interval a..b. */
void  Odo_Bias(const odo_t *a, const odo_t *b, float *bias_d, float *bias_q);
/**
 * Electrical displacement between a and b with bias removed. Returns the vector result when it is below one
 * half-turn, otherwise the (bias-corrected) path length; *saturated tells which.
 */
float Odo_DeltaE(const odo_t *a, const odo_t *b, float bias_d, float bias_q, float lambda, bool *saturated);

#ifdef __cplusplus
}
#endif

#endif /* AG_ODOMETER_H */
