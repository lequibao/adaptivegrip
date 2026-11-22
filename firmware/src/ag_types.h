/**
 * @file ag_types.h
 * @brief AdaptiveGrip shared types: motor selection, feedback modes, load/force estimates, faults, gripper states.
 *
 * Pure C11, no hardware dependencies. Everything that crosses a module boundary is defined here so that the
 * motor layer, the gripper layer and the system layer agree on one vocabulary.
 */
#ifndef AG_TYPES_H
#define AG_TYPES_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Motor architecture selected at configuration time (see ag_config_t::motor_type). */
typedef enum
{
    AG_MOTOR_TYPE_STEPPER_BIPOLAR = 0, /**< 2-phase bipolar stepper driven by two H-bridges, treated as a 2-phase PMSM. */
    AG_MOTOR_TYPE_BLDC            = 1  /**< 3-phase BLDC/PMSM driven by an external 6-switch inverter. */
} ag_motor_type_t;

/** Rotor position source. Only OPEN_LOOP and SENSORLESS are exercised by this project; HALL/ENCODER are
 *  supported architecturally (motor_feedback.c) so the firmware does not have to be restructured later. */
typedef enum
{
    AG_FEEDBACK_OPEN_LOOP  = 0, /**< Commanded (synchronous) angle, no rotor measurement. */
    AG_FEEDBACK_HALL       = 1, /**< 60-degree Hall sector feedback (BLDC only). */
    AG_FEEDBACK_ENCODER    = 2, /**< Incremental encoder feedback. */
    AG_FEEDBACK_SENSORLESS = 3  /**< Back-EMF / flux observer with PLL (needs speed). */
} ag_feedback_mode_t;

/** Where a current-sense channel sits in the power stage. Determines how a signed winding current is rebuilt. */
typedef enum
{
    /** One shunt per low-side leg, sampled while all low sides conduct (PWM trough). Signed per leg. */
    AG_SENSE_LOW_SIDE_PER_LEG = 0,
    /** Bidirectional amplifier on an in-line (phase) shunt. Signed, valid at any time. */
    AG_SENSE_INLINE_BIDIRECTIONAL = 1,
    /** Single shunt in the H-bridge ground return. Unsigned magnitude; sign taken from the active diagonal. */
    AG_SENSE_BRIDGE_RETURN_UNSIGNED = 2
} ag_sense_topology_t;

/** Fault flags. Bit set = fault latched. Cleared only by Fault_Clear() when the cause is gone. */
typedef enum
{
    AG_FAULT_NONE               = 0u,
    AG_FAULT_OVERCURRENT_SW     = 1u << 0,  /**< ADC sample above configured phase limit. */
    AG_FAULT_OVERCURRENT_HW     = 1u << 1,  /**< Comparator / POEG trip reported by the HAL. */
    AG_FAULT_SHUNT_POWER        = 1u << 2,  /**< I^2 R over the derated shunt rating for too long. */
    AG_FAULT_CURRENT_DURATION   = 1u << 3,  /**< Winding current above continuous rating for too long. */
    AG_FAULT_OVERDUTY           = 1u << 4,  /**< Voltage demand saturated (controller windup / open phase). */
    AG_FAULT_OVERSPEED          = 1u << 5,
    AG_FAULT_FINGER_LIMIT       = 1u << 6,  /**< Commanded/estimated finger angle outside limits. */
    AG_FAULT_GRIP_TIMEOUT       = 1u << 7,
    AG_FAULT_DRIVER             = 1u << 8,  /**< External gate driver nFAULT asserted. */
    AG_FAULT_VBUS               = 1u << 9,  /**< Bus voltage outside range. */
    AG_FAULT_LOSS_OF_SYNC       = 1u << 10, /**< Rotor lost synchronism with the commanded field (stepper/I-f). */
    AG_FAULT_OBSERVER           = 1u << 11, /**< Sensorless observer lost lock while in closed loop. */
    AG_FAULT_OFFSET_CAL         = 1u << 12, /**< ADC offset calibration out of tolerance. */
    AG_FAULT_CONFIG             = 1u << 13, /**< Configuration failed validation. */
    AG_FAULT_WATCHDOG           = 1u << 14, /**< Control ISR overran or stopped. */
    AG_FAULT_ADC_TIMEOUT        = 1u << 15  /**< No ADC frame delivered while PWM is running. */
} ag_fault_t;

/** Gripper top-level states, exactly as required by the project brief. */
typedef enum
{
    GRIPPER_DISABLED = 0,
    GRIPPER_HOMING,
    GRIPPER_OPEN,
    GRIPPER_APPROACH,
    GRIPPER_CONTACT,
    GRIPPER_GRIP,
    GRIPPER_HOLD,
    GRIPPER_RELEASE,
    GRIPPER_FAULT,
    GRIPPER_STATE_COUNT
} gripper_state_t;

/** Relative object compliance class. No material modulus is claimed. */
typedef enum
{
    AG_OBJECT_UNKNOWN = 0,
    AG_OBJECT_SOFT,
    AG_OBJECT_MEDIUM,
    AG_OBJECT_RIGID
} ag_object_class_t;

/** Source of a force number, so telemetry never presents an estimate as a measurement. */
typedef enum
{
    AG_FORCE_SOURCE_NONE      = 0, /**< Nothing meaningful: only a relative load level is available. */
    AG_FORCE_SOURCE_ESTIMATED = 1, /**< Model based (Kt, gear ratio, lever arm). */
    AG_FORCE_SOURCE_MEASURED  = 2  /**< A real force sensor. Not present in this design. */
} ag_force_source_t;

/** Signed phase currents in the motor's natural frame. For a stepper only a/b are used (alpha/beta directly). */
typedef struct
{
    float a;
    float b;
    float c;
} ag_phase_currents_t;

/** Two-axis vector (alpha/beta or d/q). */
typedef struct
{
    float x;
    float y;
} ag_vec2_t;

/** Output of the motor-as-sensor load estimator (one per control period). */
typedef struct
{
    float estimated_torque_nm;   /**< Model-based motor torque. 0 and torque_valid=false when Kt unknown. */
    bool  torque_valid;          /**< True only when motor constants are verified and the angle source permits it. */
    float load_metric;           /**< Dimensionless 0..1+ relative load (1.0 = pull-out torque at the present current). */
    float load_angle_rad;        /**< Estimated electrical load angle delta (commanded field minus rotor). */
    bool  load_angle_valid;      /**< False below the back-EMF speed floor or when the observer is not locked. */
    float bemf_ratio;            /**< |e_est| / |e_expected(omega_cmd)|. 1 = rotor follows, 0 = stalled. */
    float bemf_mag_v;            /**< |e_est| (V): rotor motion indicator usable even when the angle is not. */
    float bemf_d_v;              /**< Back-EMF estimate component along the commanded axis (V). */
    float bemf_q_v;              /**< Back-EMF estimate component in quadrature with the commanded axis (V). */
    float bemf_int_d_vs;         /**< Running integral of the unfiltered e_d (V*s), fast-loop rate: flux odometer. */
    float bemf_int_q_vs;         /**< Running integral of the unfiltered e_q (V*s). */
    float bemf_int_abs_vs;       /**< Running integral of |e| (V*s): path length. */
    float contact_confidence;    /**< 0..1 fused confidence that the finger is pushing on something. */
    bool  contact_detected;      /**< Debounced decision. */
    bool  stall_detected;        /**< Rotor is not following the commanded field. */
} motor_load_estimate_t;

/** Force estimate at the finger pad. */
typedef struct
{
    ag_force_source_t source;
    float estimated_force_n;     /**< Valid only when source == ESTIMATED. */
    float relative_load;         /**< Always available: 0..1 of configured maximum grip current. */
} ag_force_estimate_t;

/** Object compliance result (see compliance_estimator.c). */
typedef struct
{
    ag_object_class_t object_class;
    float relative_compliance;   /**< Object-only compliance expressed as mechanical rad per A of grip current. */
    float measured_compliance;   /**< Raw probe result: rotor displacement per A (object in series with the field spring). */
    float field_stiffness;       /**< Magnetic-spring stiffness assumed in the correction (Nm per rad), 0 = not applied. */
    bool  valid;
} ag_compliance_result_t;

/** Operating mode requested from a motor driver (bldc_control / stepper_control). */
typedef enum
{
    MOTOR_MODE_DISABLED = 0,     /**< PWM off, outputs safe. */
    MOTOR_MODE_IDLE,             /**< PWM on, zero current. */
    MOTOR_MODE_ALIGN,            /**< Fixed field angle, ramped current (rotor pulls into alignment). */
    MOTOR_MODE_SYNC_POSITION,    /**< Open-loop synchronous stepping to a target angle with a current limit. */
    MOTOR_MODE_CURRENT_HOLD,     /**< Fixed field angle, commanded current magnitude (grip hold). */
    MOTOR_MODE_TORQUE_CLOSED,    /**< Closed-loop torque (iq) using a locked angle source (BLDC sensorless/hall/encoder). */
    MOTOR_MODE_IDENT             /**< Parameter identification (R/L) - voltage steps on one axis. */
} motor_mode_t;

/** Snapshot of the motor layer published every control period for the gripper and telemetry. */
typedef struct
{
    motor_mode_t mode;
    float angle_cmd_rad;         /**< Commanded electrical angle (field angle): the position reference. */
    float angle_applied_rad;     /**< Electrical angle of the frame actually used this period: the reference plus the
                                      bounded damping offset (or the observer angle in closed loop). Load angles
                                      are measured against this one. */
    float angle_est_rad;         /**< Best estimate of electrical rotor angle (equals cmd minus load angle when valid). */
    float mech_angle_cmd_rad;    /**< Commanded mechanical shaft angle (integrated). */
    float mech_angle_est_rad;    /**< Estimated mechanical shaft angle. */
    float velocity_cmd_rad_s;    /**< Commanded mechanical velocity. */
    float velocity_est_rad_s;    /**< Estimated mechanical velocity (observer or commanded if open loop). */
    ag_phase_currents_t i_phase; /**< Measured signed phase currents. */
    ag_vec2_t i_ab;              /**< alpha/beta currents. */
    ag_vec2_t i_dq;              /**< d/q currents in the field (commanded or estimated) frame. */
    ag_vec2_t v_dq;              /**< Applied d/q voltages. */
    float current_target_a;      /**< Current magnitude target in use. */
    float duty_max;              /**< Largest half-bridge duty applied this period. */
    float vbus_v;
    bool  observer_locked;
    float observer_confidence;
    bool  position_trusted;      /**< False after a loss-of-synchronism until re-homed. */
    motor_load_estimate_t load;
} motor_state_t;

#ifdef __cplusplus
}
#endif

#endif /* AG_TYPES_H */
