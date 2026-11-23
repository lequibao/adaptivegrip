/**
 * @file sync_field.h
 * @brief Synchronous field reference generator: the open-loop (I/f, "stepper mode") angle and current references
 *        used by both motor types for align, approach, homing, grip hold and the compliance probe.
 *
 * Split between two rates:
 *  - SyncField_Tick()     at the motion-loop rate (1 kHz): trapezoidal profile -> commanded mechanical velocity.
 *  - SyncField_IsrUpdate() at the current-loop rate: integrates the velocity into the mechanical angle, derives
 *    the electrical field angle theta_e = pole_pairs * theta_m and ramps the current magnitude.
 *
 * In SYNC_POSITION the mechanical angle is the position reference. As long as the rotor stays synchronous
 * (no stall / pole slip, monitored by motor_load.c) the shaft is within one load angle (< 90 electrical
 * degrees) of this value - that is the project's sensorless position feedback. CURRENT_HOLD freezes the
 * field and only ramps current.
 */
#ifndef AG_SYNC_FIELD_H
#define AG_SYNC_FIELD_H

#include "ag_types.h"
#include "system/config.h"
#include "math/ag_math.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
    SYNC_MOTION_HOLD = 0,   /**< Field frozen. */
    SYNC_MOTION_TARGET,     /**< Trapezoidal move to target_mech. */
    SYNC_MOTION_VELOCITY    /**< Constant velocity run until told otherwise. */
} sync_motion_t;

typedef struct
{
    const ag_config_t *cfg;
    float    dt_isr;
    float    pole_pairs;
    ag_profile_t profile;        /**< Runs at tick rate; pos mirrors the ISR angle. */
    sync_motion_t motion;
    float    target_mech;
    float    velocity_target;
    volatile float vel_cmd;      /**< Mechanical rad/s, written by Tick, read by ISR. */
    float    mech_angle;         /**< Integrated mechanical angle (ISR). */
    float    mech_comp;          /**< What rounding has cost mech_angle so far (compensated summation). */
    float    theta_e;            /**< Electrical field angle, wrapped. */
    float    omega_e;
    ag_ramp_t current_ramp;
    float    i_ref;              /**< Ramped current magnitude. */
    float    i_target;
    bool     target_reached;
} sync_field_t;

void  SyncField_Init(sync_field_t *sf, const ag_config_t *cfg, float dt_isr, float dt_tick);

/** Position reference reset (homing). Does not move the field: the electrical angle is kept continuous. */
void  SyncField_SetMechAngle(sync_field_t *sf, float mech_angle);

/** Start a trapezoidal move. */
void  SyncField_MoveTo(sync_field_t *sf, float target_mech, float vmax, float amax);
/** Run at constant velocity (ramped with amax). */
void  SyncField_RunVelocity(sync_field_t *sf, float vel, float vmax, float amax);
/** Freeze the field where it is (velocity -> 0 immediately). */
void  SyncField_Hold(sync_field_t *sf);

/** Current magnitude target with ramp rate (A/s). */
void  SyncField_SetCurrent(sync_field_t *sf, float amps, float ramp_a_per_s);
/** Immediate current set (no ramp). */
void  SyncField_ForceCurrent(sync_field_t *sf, float amps);

/** Motion-loop update. */
void  SyncField_Tick(sync_field_t *sf);
/** Current-loop update. */
void  SyncField_IsrUpdate(sync_field_t *sf);

/** Force the electrical angle (used when handing back from closed loop: keep the current vector where it was). */
void  SyncField_SetThetaE(sync_field_t *sf, float theta_e);

/** Take an offset that was being applied on top of the field into the reference itself (electrical rad): the
 *  electrical angle and the mechanical position move together, so the reference says where the field really is.
 *  Call from the current loop only. */
void  SyncField_AbsorbOffset(sync_field_t *sf, float offset_e);

static inline float SyncField_ThetaE(const sync_field_t *sf)      { return sf->theta_e; }
static inline float SyncField_OmegaE(const sync_field_t *sf)      { return sf->omega_e; }
static inline float SyncField_Current(const sync_field_t *sf)     { return sf->i_ref; }
static inline float SyncField_MechAngle(const sync_field_t *sf)   { return sf->mech_angle; }
static inline float SyncField_MechVel(const sync_field_t *sf)     { return sf->vel_cmd; }
static inline bool  SyncField_Reached(const sync_field_t *sf)     { return sf->target_reached; }
static inline bool  SyncField_Moving(const sync_field_t *sf)      { return sf->vel_cmd != 0.0f; }

#ifdef __cplusplus
}
#endif

#endif /* AG_SYNC_FIELD_H */
