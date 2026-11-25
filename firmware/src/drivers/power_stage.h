/**
 * @file power_stage.h
 * @brief Voltage command to half-bridge duties for the three-phase stage.
 *
 * The motor layer thinks in phase voltages; this module converts them into duties and enforces the duty ceiling
 * and the minimum low-side conduction needed for current sampling.
 */
#ifndef AG_POWER_STAGE_H
#define AG_POWER_STAGE_H

#include "ag_types.h"
#include "system/config.h"
#include "hal/ag_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    const ag_config_t *cfg;
    float   duty_min;                           /**< From min_low_side_on_ns and the carrier period. */
    float   duty_max;                           /**< From limits.max_duty and min conduction. */
    float   duty[AG_HAL_MAX_PWM_OUTPUTS];       /**< Last applied duties. */
    float   modulation_index;                   /**< Last SVPWM modulation index. */
    bool    enabled;
    bool    saturated;                          /**< Last command hit the duty limits. */
} power_stage_t;

void  PowerStage_Init(power_stage_t *ps, const ag_config_t *cfg);
void  PowerStage_Enable(power_stage_t *ps, bool enable);
bool  PowerStage_IsEnabled(const power_stage_t *ps);

/** Apply three phase voltages (V) relative to the virtual neutral. */
void  PowerStage_ApplyThreePhase(power_stage_t *ps, float va, float vb, float vc, float vbus);

/** Zero voltage (all half-bridges at 50 %), keeps the stage enabled; used for offset calibration. */
void  PowerStage_ApplyZero(power_stage_t *ps);

/** Immediate hardware kill (fault path). */
void  PowerStage_Kill(power_stage_t *ps);

/** Largest phase voltage magnitude achievable at @p vbus without exceeding the duty limits. */
float PowerStage_MaxPhaseVoltage(const power_stage_t *ps, float vbus);

#ifdef __cplusplus
}
#endif

#endif /* AG_POWER_STAGE_H */
