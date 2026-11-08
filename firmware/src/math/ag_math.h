/**
 * @file ag_math.h
 * @brief Motor-control math: angle wrapping, PI controller, filters, Clarke/Park transforms, SVPWM, motion profile.
 *
 * On the RA6T3 build (AG_TARGET_RA6T3) the FSP header bsp_api.h is included so that sinf/cosf/atan2f/hypotf
 * are routed to the TFU trigonometric accelerator by the "TFU Mathlib" BSP option. On the host the C library
 * is used. All functions are pure and unit tested (tests/test_math.c).
 */
#ifndef AG_MATH_H
#define AG_MATH_H

#include <math.h>
#include <stdint.h>
#include <stdbool.h>
#include "ag_types.h"

#ifdef AG_TARGET_RA6T3
#include "bsp_api.h"
#endif

#ifdef __cplusplus
extern "C" {
#endif

#define AG_PI         3.14159265358979f
#define AG_TWO_PI     6.28318530717959f
#define AG_HALF_PI    1.57079632679490f
#define AG_SQRT3      1.73205080756888f
#define AG_INV_SQRT3  0.57735026918963f
#define AG_SQRT3_2    0.86602540378444f
#define AG_TWO_THIRDS 0.66666666666667f

static inline float AG_Clamp(float v, float lo, float hi)
{
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static inline float AG_Sign(float v)
{
    return (v > 0.0f) ? 1.0f : ((v < 0.0f) ? -1.0f : 0.0f);
}

static inline float AG_Abs(float v)
{
    return (v < 0.0f) ? -v : v;
}

static inline float AG_Max(float a, float b) { return (a > b) ? a : b; }
static inline float AG_Min(float a, float b) { return (a < b) ? a : b; }

/** Wrap to [-pi, pi). */
float AG_WrapPi(float angle);
/** Wrap to [0, 2pi). */
float AG_WrapTwoPi(float angle);

/** Combined sin/cos (routes to TFU on target through the BSP mathlib macros). */
static inline void AG_SinCos(float angle, float *s, float *c)
{
    *s = sinf(angle);
    *c = cosf(angle);
}

/* ------------------------------------------------------------------------------------------------ PI controller */

typedef struct
{
    float kp;
    float ki;
    float integrator;
    float out_min;
    float out_max;
    float dt;
} ag_pi_t;

void  AG_PI_Init(ag_pi_t *pi, float kp, float ki, float out_min, float out_max, float dt);
void  AG_PI_Reset(ag_pi_t *pi);
void  AG_PI_SetLimits(ag_pi_t *pi, float out_min, float out_max);
/** Anti-windup: integrator is frozen while the output is saturated in the error direction. */
float AG_PI_Update(ag_pi_t *pi, float error);
/** PI with a feed-forward term added before saturation (and accounted for in anti-windup). */
float AG_PI_UpdateFF(ag_pi_t *pi, float error, float feedforward);

/* ------------------------------------------------------------------------------------------------ filters */

typedef struct
{
    float alpha;   /**< dt / (tau + dt). */
    float state;
    bool  primed;
} ag_lpf_t;

void  AG_LPF_Init(ag_lpf_t *f, float cutoff_hz, float dt);
void  AG_LPF_Reset(ag_lpf_t *f, float value);
float AG_LPF_Update(ag_lpf_t *f, float input);

/** Slew-rate limiter. */
typedef struct
{
    float rate_per_s;
    float state;
    float dt;
} ag_ramp_t;

void  AG_Ramp_Init(ag_ramp_t *r, float rate_per_s, float initial, float dt);
float AG_Ramp_Update(ag_ramp_t *r, float target);
void  AG_Ramp_Set(ag_ramp_t *r, float value);

/* ------------------------------------------------------------------------------------------------ transforms */

/** Clarke (amplitude invariant): ia, ib, ic -> alpha, beta. Uses all three currents (tolerates small imbalance). */
ag_vec2_t AG_Clarke3(const ag_phase_currents_t *i);
/** Clarke from two currents assuming ia+ib+ic = 0. */
ag_vec2_t AG_Clarke2(float ia, float ib);
/** Park: alpha/beta -> d/q at angle theta (sin/cos precomputed). */
ag_vec2_t AG_Park(ag_vec2_t ab, float sin_t, float cos_t);
/** Inverse Park: d/q -> alpha/beta. */
ag_vec2_t AG_InvPark(ag_vec2_t dq, float sin_t, float cos_t);
/** Inverse Clarke: alpha/beta -> a,b,c (amplitude invariant). */
ag_phase_currents_t AG_InvClarke(ag_vec2_t ab);

/**
 * Space-vector PWM via min/max common-mode injection. Input: phase voltages va, vb, vc (V) and bus voltage.
 * Output: three half-bridge duties in [0,1], each clamped to [duty_min, duty_max]. Returns the modulation
 * index used (|v_ab| / (vbus/sqrt3)); values > 1 mean the request was clipped.
 */
float AG_SVPWM(float va, float vb, float vc, float vbus, float duty_min, float duty_max, float duty_out[3]);

/** Limit a d/q voltage vector to the SVPWM linear range: |v| <= vbus/sqrt(3) * max_modulation. d has priority. */
ag_vec2_t AG_LimitVoltageVector(ag_vec2_t v, float vbus, float max_modulation);

/** Map a bipolar phase voltage to two half-bridge duties around 0.5 (locked anti-phase H-bridge drive). */
void AG_HBridgeDuties(float v_phase, float vbus, float duty_min, float duty_max, float *duty_leg1, float *duty_leg2);

/* ------------------------------------------------------------------------------------------------ motion profile */

/** Trapezoidal motion profile: moves pos toward target respecting vmax/amax. */
typedef struct
{
    float pos;
    float vel;
    float vmax;
    float amax;
    float dt;
} ag_profile_t;

void AG_Profile_Init(ag_profile_t *p, float pos, float vmax, float amax, float dt);
/** One step; returns true when pos == target and vel == 0. */
bool AG_Profile_Step(ag_profile_t *p, float target);
/** Constant-velocity advance (no target); used for approach / homing until an event stops it. */
void AG_Profile_Run(ag_profile_t *p, float velocity_target);

#ifdef __cplusplus
}
#endif

#endif /* AG_MATH_H */
