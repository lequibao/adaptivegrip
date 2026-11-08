/**
 * @file contact_detection.h
 * @brief State-based contact detection from motor signals (brief section 13). No force sensor.
 *
 * Indicators fused into one confidence:
 *   - motor-level: load angle approaching 90 deg and/or back-EMF ratio collapsing (motor_load.c),
 *   - closed-loop (BLDC observer locked): observed velocity falling well below the commanded velocity,
 *   - torque threshold when a valid torque estimate exists.
 * Gates: minimum closing time after APPROACH starts (acceleration transient), minimum commanded velocity,
 * debounce over contact_debounce_ms, and the detection is sticky until Contact_Start() is called again.
 */
#ifndef AG_CONTACT_DETECTION_H
#define AG_CONTACT_DETECTION_H

#include "ag_types.h"
#include "system/config.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    const ag_config_t *cfg;
    float    dt;
    float    t_since_start;
    uint16_t count;
    uint16_t count_limit;
    bool     armed;
    bool     detected;
    float    confidence;
    float    start_mech_angle;
    float    travel_rad;
} contact_detector_t;

void  Contact_Init(contact_detector_t *cd, const ag_config_t *cfg, float dt);
/** Arm the detector at the start of an approach / homing move. */
void  Contact_Start(contact_detector_t *cd, float mech_angle_now);
/** Disarm (no detection reported). */
void  Contact_Stop(contact_detector_t *cd);
/** One gripper-loop update. Returns true on the tick the (debounced) detection fires and afterwards. */
bool  Contact_Update(contact_detector_t *cd, const motor_state_t *ms);
static inline float Contact_Confidence(const contact_detector_t *cd) { return cd->confidence; }

#ifdef __cplusplus
}
#endif

#endif /* AG_CONTACT_DETECTION_H */
