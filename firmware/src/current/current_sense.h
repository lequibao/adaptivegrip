/**
 * @file current_sense.h
 * @brief Raw ADC to signed amperes for the 100 mOhm shunt channels, zero-current offset calibration,
 *        shunt dissipation tracking and over-current checks.
 *
 * Scaling chain (configurable through ag_current_sense_cfg_t):
 *
 *     V_shunt = I * R_shunt
 *     V_adc   = offset_v + gain * V_shunt         (gain = 1, offset = 0 when the shunt feeds the ADC directly)
 *     raw     = V_adc / V_ref * full_scale
 *
 * hence   amps_per_count = V_ref / full_scale / (gain * R_shunt)
 *
 * A channel is signed only if the topology makes it so (in-line bidirectional amplifier, or per-leg low-side
 * shunt sampled while that leg conducts). Topology handling is in drivers/adc_current.c; this module is purely
 * per-channel scaling. The optional per-channel sign (polarity[]) lets the port declare the physical direction
 * of each shunt (low-side shunts read negative for current flowing into the motor).
 */
#ifndef AG_CURRENT_SENSE_H
#define AG_CURRENT_SENSE_H

#include "ag_types.h"
#include "system/config.h"
#include "hal/ag_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    const ag_current_sense_cfg_t *cfg;
    float    amps_per_count;
    float    volts_per_count;
    float    offset_counts[AG_HAL_MAX_SENSE_CHANNELS];  /**< Zero-current ADC reading per channel. */
    float    polarity[AG_HAL_MAX_SENSE_CHANNELS];       /**< +1 or -1 per channel. */
    float    last_amps[AG_HAL_MAX_SENSE_CHANNELS];
    float    power_w[AG_HAL_MAX_SENSE_CHANNELS];        /**< Filtered I^2 R per shunt. */
    float    power_filter_alpha;
    bool     calibrated;
    bool     cal_in_progress;
    bool     cal_failed;
    uint32_t cal_sum[AG_HAL_MAX_SENSE_CHANNELS];
    uint16_t cal_count;
    float    full_scale_amps;                           /**< Largest |I| representable on either side of the offset. */
} current_sense_t;

/** Bind to configuration and precompute scaling. Offsets start at the nominal value implied by amplifier_offset_v. */
void  CurrentSense_Init(current_sense_t *cs, const ag_current_sense_cfg_t *cfg, float loop_dt);

/** Set the physical polarity of channel @p ch (+1 or -1). Default +1. */
void  CurrentSense_SetPolarity(current_sense_t *cs, uint8_t ch, float polarity);

/** Begin zero-current offset calibration. The power stage must be enabled with zero duty (or disabled). */
void  CurrentSense_StartOffsetCal(current_sense_t *cs);

/** Feed one raw frame while calibrating. Returns true when calibration completed (check CurrentSense_CalOk). */
bool  CurrentSense_OffsetCalStep(current_sense_t *cs, const uint16_t *raw, uint8_t count);

/** True when the last calibration finished within tolerance. */
bool  CurrentSense_CalOk(const current_sense_t *cs);

/** Convert one raw value. */
float CurrentSense_RawToAmps(const current_sense_t *cs, uint8_t ch, uint16_t raw);

/** Convert a frame; stores results in last_amps and updates dissipation estimates. */
void  CurrentSense_Convert(current_sense_t *cs, const uint16_t *raw, uint8_t count, float *amps_out);

/** Any |I| over the configured maximum? */
bool  CurrentSense_Overcurrent(const current_sense_t *cs, const float *amps, uint8_t count);

/** Continuous current limit implied by the shunt rating and derating (0 when the rating is unknown). */
float CurrentSense_ShuntCurrentLimit(const current_sense_t *cs);

/** Instantaneous shunt power for a current. */
float CurrentSense_ShuntPowerW(const current_sense_t *cs, float amps);

/** Shunt voltage for a current (for comparator threshold calculations). */
float CurrentSense_ShuntVoltage(const current_sense_t *cs, float amps);

/** ADC raw value corresponding to a given current on a channel (for hardware comparator thresholds). */
uint16_t CurrentSense_AmpsToRaw(const current_sense_t *cs, uint8_t ch, float amps);

#ifdef __cplusplus
}
#endif

#endif /* AG_CURRENT_SENSE_H */
