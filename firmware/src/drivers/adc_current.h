/**
 * @file adc_current.h
 * @brief Turns a raw ADC frame into signed motor phase currents and a bus voltage, according to the shunt topology.
 *
 * Topologies (ag_sense_topology_t):
 *  - BLDC, low-side per leg: channels U,V,W read -I_phase while the low side conducts (sampled at the trough).
 *    When three legs are measured, the leg with the highest duty (shortest low-side window) is discarded and
 *    reconstructed from the other two (Kirchhoff). Two legs -> third by Kirchhoff.
 *  - Stepper, in-line bidirectional: channel 0 = I_A, channel 1 = I_B, signed as-is.
 *  - Stepper, low-side per leg (4 channels): I_A = (leg1 + leg2)/2 with polarities (-1,+1), same for B.
 *  - Stepper, bridge return unsigned (2 channels): |I| only; sign taken from the last commanded winding voltage.
 */
#ifndef AG_ADC_CURRENT_H
#define AG_ADC_CURRENT_H

#include "ag_types.h"
#include "system/config.h"
#include "hal/ag_hal.h"
#include "current/current_sense.h"
#include "drivers/power_stage.h"
#include "math/ag_math.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    const ag_config_t *cfg;
    current_sense_t    cs;
    float    amps[AG_HAL_MAX_SENSE_CHANNELS];
    ag_phase_currents_t phase;
    float    vbus_v;
    float    vbus_volts_per_count;
    ag_lpf_t vbus_filter;
    bool     vbus_measured;
    bool     overcurrent;
    uint8_t  over_count;                 /**< Consecutive frames above the software limit. */
    uint8_t  discarded_leg;              /**< BLDC: which leg was reconstructed this frame (3 = none). */
    float    common_mode_a;              /**< BLDC, three sensors: mean of the three readings this frame. */
    float    common_mode_peak_a;         /**< Largest |common mode| seen since start-up (diagnostic). */
} adc_current_t;

void AdcCurrent_Init(adc_current_t *ac, const ag_config_t *cfg, float loop_dt, float vbus_divider_ratio);

/** Convert a frame. @p ps supplies duties/signs for reconstruction decisions. */
void AdcCurrent_Process(adc_current_t *ac, const ag_hal_adc_frame_t *frame, const power_stage_t *ps);

/** Offset calibration pass-through (power stage must be at zero voltage). Returns true when finished. */
bool AdcCurrent_OffsetCalStep(adc_current_t *ac, const ag_hal_adc_frame_t *frame);
void AdcCurrent_StartOffsetCal(adc_current_t *ac);
bool AdcCurrent_CalOk(const adc_current_t *ac);

#ifdef __cplusplus
}
#endif

#endif /* AG_ADC_CURRENT_H */
