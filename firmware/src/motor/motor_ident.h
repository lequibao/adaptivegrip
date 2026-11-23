/**
 * @file motor_ident.h
 * @brief On-target identification of winding resistance and inductance (brief section 28).
 *
 * Sequence (runs inside the current ISR, one axis at a time, current never exceeds the configured test level):
 *   1. RAMP    : the alpha-axis voltage rises in small steps every 20 ms until the measured current reaches
 *                i_test (or the voltage ceiling is hit).
 *   2. HOLD    : 200 ms at constant voltage; average V and I  ->  R = V / I.
 *   3. DECAY   : voltage set to zero; the current decays through the winding with time constant L/R. The
 *                integral of the decaying current equals I0 * tau, so  L = R * (sum i*dt) / I0.
 *   4. (stepper only) repeat on the beta axis (phase B); report both and store the average.
 *
 * Result is written into the configuration (phase_resistance_ohm, phase_inductance_h, rl_measured = true) and
 * the current-loop gains are re-derived. Kt / pole pairs are NOT identified here (see docs/bringup.md).
 */
#ifndef AG_MOTOR_IDENT_H
#define AG_MOTOR_IDENT_H

#include "ag_types.h"
#include "system/config.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
    IDENT_IDLE = 0,
    IDENT_RAMP,
    IDENT_HOLD,
    IDENT_DECAY,
    IDENT_DONE,
    IDENT_FAILED
} ident_state_t;

typedef struct
{
    const ag_config_t *cfg;
    float    dt;
    ident_state_t state;
    uint8_t  axis;             /**< 0 = alpha / phase A, 1 = beta / phase B. */
    uint8_t  axes_total;
    float    i_test;
    float    v_cmd;
    float    v_step;
    float    v_max;
    float    t;
    float    sum_v;
    float    sum_i;
    uint32_t n;
    uint16_t neg_count;      /**< Consecutive clearly negative samples during the ramp. */
    float    i0;
    float    decay_integral;
    float    r_meas[2];
    float    l_meas[2];
    float    r_result;
    float    l_result;
    const char *fail_reason;
} motor_ident_t;

void Ident_Init(motor_ident_t *id, const ag_config_t *cfg, float dt);
/** Start with the given test current (A) and voltage ceiling (V). */
void Ident_Start(motor_ident_t *id, float i_test, float v_max);
/**
 * One ISR step. @p i_axis is the measured current along the excited axis.
 * Returns the voltage to apply on that axis. *axis_out tells which axis to excite.
 */
float Ident_Step(motor_ident_t *id, float i_axis, uint8_t *axis_out);
bool  Ident_Running(const motor_ident_t *id);
bool  Ident_Done(const motor_ident_t *id);
/** Copy results into the configuration and mark R/L measured. Returns false when the run failed. */
bool  Ident_Apply(const motor_ident_t *id, ag_config_t *cfg);

#ifdef __cplusplus
}
#endif

#endif /* AG_MOTOR_IDENT_H */
