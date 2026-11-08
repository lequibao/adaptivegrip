/**
 * @file adaptive_grip.h
 * @brief Adaptive layer (brief sections 18, 19): hold-current selection from the compliance class and an
 *        EXPERIMENTAL motor-only slip monitor. Kept separate from the motor-control layer.
 *
 * Slip monitor: while holding with a frozen field, any rotor motion shows up as back-EMF. A back-EMF magnitude
 * above slip_bemf_threshold_v for longer than a few ms is counted as an "unexpected motion" event. This is an
 * inference, not a measurement of slip; it is disabled by default and must be validated on hardware before
 * being relied upon.
 */
#ifndef AG_ADAPTIVE_GRIP_H
#define AG_ADAPTIVE_GRIP_H

#include "ag_types.h"
#include "system/config.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    const ag_config_t *cfg;
    float    dt;
    uint16_t above_count;
    uint16_t above_limit;
    float    refractory_s;
    uint16_t events;
    bool     suspected;        /**< Set on an event, cleared by Adaptive_SlipAck(). */
} slip_monitor_t;

/** Hold current for an object class, bounded by grip_current_max_a. */
float Adaptive_HoldCurrent(const ag_config_t *cfg, ag_object_class_t object_class);

void  Adaptive_SlipInit(slip_monitor_t *sm, const ag_config_t *cfg, float dt);
void  Adaptive_SlipReset(slip_monitor_t *sm);
/** Returns true on the tick an event is registered. */
bool  Adaptive_SlipUpdate(slip_monitor_t *sm, const motor_state_t *ms);
void  Adaptive_SlipAck(slip_monitor_t *sm);
/** Hold current after a suspected slip (one step up, bounded). */
float Adaptive_SlipResponse(const ag_config_t *cfg, float current_hold_a);

#ifdef __cplusplus
}
#endif

#endif /* AG_ADAPTIVE_GRIP_H */
