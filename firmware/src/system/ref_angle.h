/**
 * @file ref_angle.h
 * @brief Reference rotor angle from an optional shaft encoder: ground truth for validation, never for control.
 *
 * The gripper is sensorless by design. When a shaft encoder happens to be fitted (the 2804 gimbal motor on the
 * bench carries a quadrature encoder), this module turns its readings into the quantities the estimators claim to know, so they can be
 * compared in the telemetry:
 *   - enc_rad:    shaft angle, unwrapped, relative to the first reading (mechanical rad, encoder's own direction)
 *   - enc_vel:    shaft speed (mechanical rad/s, low-pass filtered)
 *   - delta_true: true load angle = commanded field angle - rotor angle (electrical rad), relative to the moment
 *                 RefAngle_Zero() was called with the rotor resting in the field and no load on the shaft
 *
 * The encoder's counting direction relative to positive field rotation is not known in advance (it depends on the
 * phase order and on which side of the magnet the chip sits); it is detected from the first electrical turn after
 * zeroing and applied retroactively.
 *
 * Nothing here feeds back into the motor or gripper layers.
 */
#ifndef AG_REF_ANGLE_H
#define AG_REF_ANGLE_H

#include "ag_types.h"
#include "system/config.h"
#include "math/ag_math.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    const ag_config_t *cfg;
    bool     present;          /**< Last read succeeded. */
    bool     started;          /**< At least one reading taken (unwrapping has a reference). */
    bool     zeroed;           /**< RefAngle_Zero() captured the no-load alignment. */
    bool     dir_known;        /**< Counting direction detected (kept across a zero: it is a property of the
                                    wiring, not of the zero). */
    float    dir;              /**< +1 or -1: encoder direction for positive field rotation. */
    float    dir_evidence;     /**< Sum of (field step x shaft step) over trusted polls: its sign is the direction. */
    float    dir_norm;         /**< Sum of (field step)^2 over the same polls. */
    float    dir_travel;       /**< Field travel over the same polls, electrical rad. */
    float    raw_rad;          /**< Last reading, 0..2pi. */
    float    enc_rad;          /**< Unwrapped shaft angle since the first reading. */
    float    enc_vel_rad_s;    /**< Filtered shaft speed. */
    float    field_e_rad;      /**< Unwrapped commanded field angle (electrical) since the first reading. */
    float    last_field_wrapped;
    float    enc_zero_rad;     /**< enc_rad at the zero capture. */
    float    field_zero_e_rad; /**< field_e_rad at the zero capture. */
    float    delta_true_rad;   /**< True load angle (electrical, wrapped to +/-pi); 0 until zeroed. */
    uint32_t last_us;
    uint32_t reads_ok;
    uint32_t reads_failed;
} ref_angle_t;

void RefAngle_Init(ref_angle_t *r, const ag_config_t *cfg);

/**
 * Take one reading (may block for the duration of the sensor transaction, well under a millisecond) and update.
 * @param field_angle_e  angle of the applied field, electrical, wrapped (motor_state_t.angle_applied_rad)
 * @param now_us         AG_HAL_TimeUs()
 * Call at 50 Hz or faster so neither angle moves more than half a turn between calls.
 */
void RefAngle_Poll(ref_angle_t *r, float field_angle_e, uint32_t now_us);

/** Declare "the rotor is resting in the field, no load": the true load angle is zero from here. */
bool RefAngle_Zero(ref_angle_t *r);

#ifdef __cplusplus
}
#endif

#endif /* AG_REF_ANGLE_H */
