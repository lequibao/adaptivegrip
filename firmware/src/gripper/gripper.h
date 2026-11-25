/**
 * @file gripper.h
 * @brief Gripper application layer: explicit state machine (brief section 14), contact capture, grip ramp,
 *        compliance probe, adaptive hold, release and fault handling. Drives the motor facade only through
 *        its command API and reads it only through snapshots.
 *
 * Finger geometry: finger_angle = finger_zero + closing_direction * (motor_angle - home) / ratio.
 * Positive finger angle closes toward the fixed pad. "home" is the motor angle at the OPEN hard stop found by
 * HOMING (or the angle at enable when not homed; then positions are relative and flagged as such).
 */
#ifndef AG_GRIPPER_H
#define AG_GRIPPER_H

#include "ag_types.h"
#include "system/config.h"
#include "motor/motor.h"
#include "gripper/contact_detection.h"
#include "gripper/compliance_estimator.h"
#include "gripper/adaptive_grip.h"
#include "gripper/load_estimator.h"
#include "gripper/odometer.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
    GRIPPER_CMD_NONE = 0,
    GRIPPER_CMD_ENABLE,
    GRIPPER_CMD_DISABLE,
    GRIPPER_CMD_HOME,
    GRIPPER_CMD_OPEN,
    GRIPPER_CMD_CLOSE,
    GRIPPER_CMD_HOLD,
    GRIPPER_CMD_RELEASE,
    GRIPPER_CMD_CLEAR_FAULT,
    GRIPPER_CMD_IDENT
} gripper_cmd_t;

typedef struct
{
    gripper_state_t    state;
    float              state_time_s;
    bool               homed;
    bool               position_trusted;
    bool               no_object;
    float              finger_angle_cmd_rad;
    float              finger_angle_est_rad;
    ag_object_class_t  object_class;
    ag_compliance_result_t compliance;
    ag_force_estimate_t force;
    float              hold_current_a;
    float              user_current_a;      /**< 0 = adaptive/default. */
    float              contact_finger_angle_rad;
    float              contact_current_a;
    float              contact_load_metric;
    float              contact_torque_nm;
    float              contact_bemf_ratio;
    float              contact_load_angle_rad;   /**< Estimated load angle when the field was frozen. */
    float              load_angle_est_rad;       /**< Standstill load angle tracked by the flux odometer. */
    float              grip_torque_est_nm;       /**< Kt * I * sin(load_angle_est) while gripping (0 if Kt unknown). */
    uint8_t            load_steps;               /**< Quasi-static loading steps performed. */
    uint16_t           slip_events;
    bool               slip_suspected;
    bool               ident_running;
    uint32_t           faults;
    const char        *message;             /**< Last human-readable event. */
} gripper_status_t;

typedef struct
{
    ag_config_t       *cfg;
    motor_t           *motor;
    float              dt;
    gripper_state_t    state;
    gripper_state_t    prev_state;
    float              t_state;
    uint8_t            phase;               /**< Sub-step inside a state. */
    float              t_phase;
    bool               enabling;
    bool               homed;
    float              home_mech;
    float              user_speed_rad_s;    /**< 0 = default approach speed (motor rad/s). */
    float              grip_target_a;
    float              probe_current_a;
    bool               probe_done;          /**< The compliance probe has run for this grip (it runs once). */
    bool               reload_requested;    /**< HOLD: re-load the object at the new current (soft objects). */
    float              approach_from_a;     /**< APPROACH: current when the close was commanded (for the ramp). */
    bool               learning;            /**< APPROACH: this close is the learning pass of the friction map. */
    bool               session_home_set;    /**< An enable since the reset has defined home (mechanics.session_home). */
    bool               learn_requested;     /**< The next close is to be a learning pass (`learn`). */
    float              map_current_a;       /**< Approach current, speed and acceleration the map was learned at. */
    float              map_speed_rad_s;
    float              map_accel_rad_s2;
    float              hold_relax_at_s;     /**< HOLD: time in the state at which the current is taken down. */
    float              loaded_current_a;    /**< Current at which the field was last loaded to load_angle_target. */
    float              delta_now;           /**< Tracked standstill load angle (electrical rad). */
    float              step_e;              /**< Current loading step (electrical rad). */
    bool               last_step_followed;  /**< The rotor moved with the last loading step (object yielding). */
    ag_lpf_t           friction_filter;     /**< Kt*I*sin(load angle) during the free approach = friction + detent. */
    float              friction_est_nm;
    float              reload_sign;         /**< +1 when the current rose (rotor relaxes toward the field). */
    odo_t              odo0, odo1;          /**< Odometer snapshots for the step/relaxation measurement. */
    float              t_now_s;             /**< Gripper time base for odometer stamps. */
    motor_state_t      ms;
    contact_detector_t contact;
    compliance_estimator_t comp;
    slip_monitor_t     slip;
    gripper_status_t   status;
    volatile gripper_cmd_t pending;
} gripper_t;

void  Gripper_Init(gripper_t *g, ag_config_t *cfg, motor_t *motor, float dt);
/** Queue a command (processed on the next tick). Returns false when the command is meaningless in this state. */
bool  Gripper_Command(gripper_t *g, gripper_cmd_t cmd);
/** True when the move behind @p cmd (close or home) would run below the estimator's minimum speed, i.e. with
 *  the contact reflex unable to see anything. Such a move is refused. */
bool  Gripper_SensingBlind(const gripper_t *g, gripper_cmd_t cmd);
/** Grip current in A (0 = adaptive default). Applied live while holding. */
bool  Gripper_SetCurrent(gripper_t *g, float amps);
/** Motor torque in Nm -> current through Kt. False when Kt is unknown. */
bool  Gripper_SetTorque(gripper_t *g, float torque_nm);
/** Finger force in N -> current through the mechanical model. False when the estimate is not meaningful. */
bool  Gripper_SetForce(gripper_t *g, float force_n);
/** Approach speed (motor mechanical rad/s, 0 = default). */
bool  Gripper_SetSpeed(gripper_t *g, float speed_rad_s);
/** Friction map: forget what was learned and make the next close a learning pass (jaws empty). Only while
 *  open, and only with the map switched on (grip.friction_map_enabled). */
bool  Gripper_RequestLearn(gripper_t *g);
/** Move home: the jaw goes @p motor_rad from where it stands (positive = closing) with the opening move's
 *  current and contact protection, and that place is home from then on. For parking a mechanism that must
 *  not be turned by hand. Only while open; at most 1.5 times the travel. */
bool  Gripper_Jog(gripper_t *g, float motor_rad);
/** Periodic update at rates.gripper_loop_hz. */
void  Gripper_Tick(gripper_t *g);
const gripper_status_t *Gripper_Status(const gripper_t *g);
const motor_state_t    *Gripper_MotorState(const gripper_t *g);
const char *Gripper_StateName(gripper_state_t s);
const char *Gripper_CommandName(gripper_cmd_t c);
/** Finger angle for a motor angle with the present home reference. */
float Gripper_FingerAngle(const gripper_t *g, float mech_angle);
float Gripper_MechAngle(const gripper_t *g, float finger_angle);

#ifdef __cplusplus
}
#endif

#endif /* AG_GRIPPER_H */
