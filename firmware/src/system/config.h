/**
 * @file config.h
 * @brief Central configuration for AdaptiveGrip. Every electrical, mechanical, control and safety parameter lives here.
 *
 * Nothing in this file is a hidden constant: modules receive a pointer to ag_config_t at init.
 * Values that cannot be known without measuring the real hardware are marked UNKNOWN in config.c and tracked by
 * Config_Validate(), which reports what still has to be measured before a feature (e.g. torque in Nm) is enabled.
 */
#ifndef AG_CONFIG_H
#define AG_CONFIG_H

#include "ag_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Current-sense chain for one shunt channel. All values configurable, nothing hard coded (brief section 5). */
typedef struct
{
    float    shunt_resistance_ohm;   /**< 0.100 ohm as supplied. */
    float    shunt_power_rating_w;   /**< Resistor rating from its datasheet (UNKNOWN until read off the part). */
    float    shunt_derating;         /**< Fraction of rating allowed continuously (0.5 = 50 %). */
    float    amplifier_gain_v_per_v; /**< External CSA or internal PGA gain. 1.0 = shunt straight into ADC. */
    float    amplifier_offset_v;     /**< Output voltage at zero current (mid-rail for bidirectional CSAs). */
    float    adc_reference_v;        /**< VREFH0, 3.3 V on FPB-RA6T3 (AVCC0). */
    uint16_t adc_full_scale;         /**< 4095 for 12-bit. */
    float    max_phase_current_a;    /**< Absolute software trip level. */
    ag_sense_topology_t topology;
    uint8_t  channel_count;          /**< 3 for BLDC (U,V,W), 2 or 4 for stepper depending on topology. */
    uint16_t offset_cal_samples;     /**< Samples averaged for zero-current offset calibration. */
    float    offset_cal_tolerance_a; /**< Max |offset| accepted after calibration before AG_FAULT_OFFSET_CAL. */
    bool     offset_cal_stage_on;    /**< Calibrate with the stage enabled at zero voltage (50 % duty everywhere).
                                          Needed when the amplifiers live inside the driver and are only alive
                                          while it is enabled (DRV8316: asleep = amplifiers off). */
    uint16_t offset_cal_settle_samples; /**< Samples discarded after enabling the stage, before averaging. */
    bool     remove_common_mode;     /**< Three sensed phases: subtract their mean (real phase currents sum to
                                          zero, so the mean is measurement error: reference shift, glitch). */
    uint8_t  overcurrent_samples;    /**< Consecutive over-limit samples before the software trip (0/1 = one). */
} ag_current_sense_cfg_t;

/** Electrical / magnetic motor parameters. */
typedef struct
{
    bool     params_verified;        /**< Set true only after the values below were measured or read from a datasheet. */
    bool     rl_measured;            /**< Set by the on-target identification routine when R and L were measured. */
    float    phase_resistance_ohm;   /**< Line-to-neutral (BLDC) or per winding (stepper). */
    float    phase_inductance_h;     /**< Ld (BLDC) or per winding (stepper). */
    float    phase_inductance_q_h;   /**< Lq for BLDC (set equal to Ld for a surface magnet motor). */
    float    kt_nm_per_a;            /**< Torque constant. BLDC: Nm per A of iq. Stepper: holding torque / rated current. */
    float    flux_linkage_wb;        /**< PM flux linkage. Derived from Kt when 0 (see Config_Derive()). */
    uint8_t  pole_pairs;             /**< BLDC pole pairs. Stepper: rotor tooth count (50 for a 1.8 degree motor). */
    float    rated_current_a;        /**< Continuous winding/phase current rating. */
    float    max_current_a;          /**< Peak allowed by motor (not by shunt - see limits). */
    float    bemf_speed_floor_rad_s; /**< Electrical speed below which back-EMF estimates are not trusted
                                          (derived: the larger of the base value and what the current needs). */
    float    bemf_speed_floor_base_rad_s; /**< Lowest value that floor may take, whatever the current. */
    float    resistance_uncertainty; /**< How well R is known, as a fraction (0.1 = 10 %). The resistive voltage
                                          error it stands for has to stay a third of the back-EMF, which sets
                                          the floor: 3 x fraction x R x I / flux. */
} ag_motor_params_t;

/** Mechanical transmission and finger geometry (brief section 16). */
typedef struct
{
    float motor_to_finger_ratio;     /**< Finger angle = motor angle / ratio. 1.0 for direct drive. */
    float closing_direction;         /**< +1: positive motor rotation closes the finger, -1: negative closes. */
    float session_home;              /**< Not 0: the mechanism holds the rotor while the stage is off (a screw),
                                          so the position reference survives a disable. The first enable after
                                          a reset then defines home for the whole session; a later enable keeps
                                          it and brings the jaw back there, and a learned friction map stays. */
    float transmission_efficiency;   /**< 0..1 forward efficiency. */
    float finger_length_m;           /**< Pivot to pad centre. */
    float effective_contact_radius_m;/**< Pivot to expected contact point (defaults to finger_length_m). */
    float finger_zero_angle_rad;     /**< Finger angle at the OPEN hard stop (home). */
    float finger_min_angle_rad;      /**< Most open allowed angle. */
    float finger_max_angle_rad;      /**< Most closed allowed angle (fixed pad). */
    bool  backdrivable;              /**< False for worm/lead-screw stages: force is held without current. */
    bool  geometry_verified;         /**< True once ratio and lever arm were measured on the real mechanism. */
} ag_mechanics_cfg_t;

/** Loop rates (brief section 20). The current loop runs on the ADC-complete ISR, every N PWM periods. */
typedef struct
{
    uint32_t pwm_frequency_hz;       /**< Carrier (10-20 kHz). */
    uint8_t  current_loop_divider;   /**< Current loop runs every N PWM periods (1 = every period). */
    uint32_t motion_loop_hz;         /**< Velocity/position profile update. */
    uint32_t gripper_loop_hz;        /**< State machine. */
    uint32_t telemetry_hz;
    float    dead_time_ns;           /**< Hardware dead time for complementary PWM. */
    float    min_low_side_on_ns;     /**< Minimum low-side conduction so the shunt can be sampled. */
} ag_rates_cfg_t;

/** Hard safety limits (brief section 21). */
typedef struct
{
    float max_phase_current_a;
    float max_rms_current_a;
    float max_iq_a;
    float max_current_duration_s;    /**< Time above rated current allowed before AG_FAULT_CURRENT_DURATION. */
    float max_shunt_voltage_v;
    float max_torque_nm;
    float max_duty;                  /**< 0..1 ceiling for any half-bridge. */
    float max_speed_rad_s;           /**< Mechanical. */
    float max_finger_angle_rad;
    float max_grip_time_s;
    float vbus_min_v;
    float vbus_max_v;
    float vbus_nominal_v;            /**< Used for duty scaling when no bus-voltage divider is wired. */
    float unverified_current_cap_a;  /**< Current ceiling applied while motor R/L are not verified (bring-up safety). */
} ag_limits_cfg_t;

/** Contact detection thresholds (brief section 13). */
typedef struct
{
    float minimum_closing_velocity;  /**< rad/s mechanical commanded; below this contact logic is paused. */
    float load_threshold;            /**< load_metric above which contact is suspected. */
    float torque_threshold_nm;       /**< Used only when torque_valid. */
    float bemf_ratio_threshold;      /**< bemf_ratio below which the rotor is considered stalled. */
    float contact_debounce_ms;
    float minimum_close_time_ms;     /**< Ignore contact for this long after APPROACH starts (acceleration transient). */
    float confidence_threshold;      /**< Fused confidence needed to declare contact. */
} ag_contact_cfg_t;

/** Grip behaviour (brief sections 14, 17, 19, 23). */
typedef struct
{
    float approach_speed_rad_s;      /**< Mechanical motor speed during APPROACH. */
    float approach_current_a;        /**< Current magnitude during APPROACH (sets pull-out torque). */
    float approach_accel_rad_s2;
    float grip_current_min_a;        /**< First grip level after contact. */
    float load_angle_target_rad;     /**< Approach continues into the object until the load angle reaches this (rad e). */
    float grip_current_max_a;        /**< Never exceeded by adaptive logic. */
    float grip_ramp_a_per_s;         /**< Smooth current ramp rate. */
    float hold_current_soft_a;
    float hold_current_medium_a;
    float hold_current_rigid_a;
    float hold_current_unknown_a;
    float compliance_probe_delta_a;  /**< Current increment used for the compliance probe. */
    float compliance_probe_advance_speed_rad_s; /**< Slow field advance speed while probing. */
    float compliance_soft_threshold; /**< relative_compliance above this = SOFT. */
    float compliance_rigid_threshold;/**< relative_compliance below this = RIGID. */
    float homing_current_a;
    float homing_speed_rad_s;
    float homing_backoff_rad;        /**< Move away from the stop after homing. */
    float release_speed_rad_s;
    float open_angle_rad;            /**< Finger angle considered OPEN. */
    float idle_current_a;            /**< Current while OPEN (position keeping on a backdrivable stage). */
    float contact_settle_ms;         /**< Dwell in CONTACT before GRIP starts ramping. */
    float compliance_probe_window_ms;/**< Back-EMF integration window after the probe current step. */
    float compliance_probe_blank_ms; /**< Ignore this long after the step (L di/dt transient). */
    bool  compliance_probe_enabled;
    bool  adaptive_hold_enabled;
    bool  hold_after_contact;        /**< After the contact stop just hold the frozen field: no quasi-static
                                          loading and no standstill probe (both need the flux odometer, which
                                          a small-flux motor on a real driver cannot support). */
    bool  dynamic_compliance_enabled;/**< Judge the object from how far the motor travels while the load angle
                                          rises from rise_start_rad to the stop target during the approach. */
    float rise_start_rad;            /**< Load angle (electrical) where that rise measurement starts. */
    float friction_map_enabled;      /**< Not 0: learn what the load angle reads along the travel with the jaws empty and
                                          judge contact and object on the excess over it (motor/friction_map.h).
                                          The absolute stop level (load_angle_target_rad) stays in force. */
    float friction_map_auto_learn;   /**< Not 0: a close with no valid map is a learning pass: run to the end with the
                                          jaws empty, learn, open again. Otherwise only the `learn` command. */
    float contact_excess_rad;        /**< With a map: stop when the load angle is this far above the learned level. */
    float rise_excess_start_rad;     /**< With a map: the rise measurement starts at this excess. */
    float rise_excess_drop_frac;     /**< With a map: a started measurement is dropped when the averaged excess
                                          falls this fraction of the start level below it (1 = only when it
                                          is back on the learned level). */
    float rise_excess_lpf_hz;        /**< With a map: cutoff of the average the start and the drop are judged on. */
    bool  energise_before_move;      /**< Bring the current up to the approach level before the field starts to
                                          turn, instead of ramping both together (mechanisms with friction). */
    float release_current_a;         /**< Current for the opening move when it has to be more than the approach
                                          current (0 = use the approach current). A screw that has been
                                          tightened needs more torque to break loose than it took to tighten. */
    float allow_blind_moves;         /**< Not 0: close and home are allowed below the estimator's minimum speed.
                                          For deliberate slow test moves only (tools/friction_probe.py). */
    float hold_relax_s;              /**< A hold that has stood this long has its current taken down to
                                          hold_relax_current_a (0 = never). */
    float hold_relax_current_a;      /**< Current for a long hold: the motor's rated current on a mechanism that
                                          needs holding, close to nothing on one that holds by itself. */
    bool  slip_monitor_enabled;      /**< Experimental motor-only slip inference during HOLD. */
    float slip_bemf_threshold_v;     /**< Back-EMF magnitude that counts as unexpected motion while holding. */
    float slip_current_step_a;       /**< Hold-current increase per suspected slip (adaptive). */
} ag_grip_cfg_t;

/** Controller gains and observer parameters. */
typedef struct
{
    float current_bandwidth_hz;      /**< Current PI designed as Kp = L*w, Ki = R*w from motor params when gains are 0. */
    float current_kp;                /**< Override; 0 = derive. */
    float current_ki;
    float current_ff_decoupling;     /**< 1.0 enables cross-coupling feed-forward. */
    float speed_kp;
    float speed_ki;
    float observer_gamma;            /**< Flux observer gain (Ortega). */
    float pll_bandwidth_hz;
    float sensorless_switch_speed_rad_s; /**< Electrical speed to hand over from I/f to observer. */
    float sensorless_switch_angle_tol_rad;
    float sensorless_switch_time_ms;
    float load_angle_filter_hz;      /**< LPF on the back-EMF load-angle estimate. */
    float sync_damping_gain;         /**< I/f damping [1/s]: field speed correction = -gain * HPF(load angle). 0 = off. */
    float contact_reflex_ms;         /**< Fast-loop debounce before the field is frozen on contact (motor layer). */
    float align_current_a;
    float align_time_ms;
    uint16_t stepper_microsteps;     /**< Micro-steps per full step for the step planner (ref. only; angle is continuous). */
    bool  stepper_dq_control;        /**< true: current PI in the rotating commanded frame; false: per-phase PI. */
    bool  closed_loop_approach;      /**< BLDC: let the sensorless closed loop take over during APPROACH (experimental). */
    bool  observer_in_sync_drive;    /**< Keep the flux observer running in the synchronous drive although the
                                          closed loop may not take over, so that its angle is there for
                                          telemetry and it is locked the moment the handover is allowed.
                                          Costs interrupt time; off where the closed loop is never used. */
} ag_control_cfg_t;

/** The one configuration object. */
typedef struct
{
    ag_motor_type_t        motor_type;
    ag_feedback_mode_t     feedback_mode;
    ag_current_sense_cfg_t current_sense;
    ag_motor_params_t      motor;
    ag_mechanics_cfg_t     mechanics;
    ag_rates_cfg_t         rates;
    ag_limits_cfg_t        limits;
    ag_contact_cfg_t       contact;
    ag_grip_cfg_t          grip;
    ag_control_cfg_t       control;
} ag_config_t;

/** Which parameters are still UNKNOWN. Bit set = unknown/unverified. */
typedef enum
{
    AG_UNKNOWN_NONE           = 0u,
    AG_UNKNOWN_SHUNT_RATING   = 1u << 0,
    AG_UNKNOWN_MOTOR_RL       = 1u << 1,
    AG_UNKNOWN_MOTOR_KT       = 1u << 2,
    AG_UNKNOWN_POLE_PAIRS     = 1u << 3,
    AG_UNKNOWN_GEAR_RATIO     = 1u << 4,
    AG_UNKNOWN_FINGER_GEOMETRY= 1u << 5,
    AG_UNKNOWN_AMPLIFIER_GAIN = 1u << 6
} ag_unknown_t;

/** Fill @p cfg with the documented bring-up defaults for the given motor type. */
void     Config_LoadDefaults(ag_config_t *cfg, ag_motor_type_t motor_type);

/** Derive dependent values (flux linkage from Kt, PI gains from R/L, limits from shunt rating). Call after edits. */
void     Config_Derive(ag_config_t *cfg);

/** Check consistency. Returns a bitmask of ag_fault_t problems (0 = ok); @p unknowns gets ag_unknown_t flags. */
uint32_t Config_Validate(const ag_config_t *cfg, uint32_t *unknowns);

/** Maximum continuous current the shunt can carry at the configured derating: sqrt(P*derate/R). */
float    Config_ShuntCurrentLimitA(const ag_current_sense_cfg_t *cs);

/**
 * Describe a finger on a pivot behind a gear reduction: motor turns per finger turn, pivot-to-pad distance in
 * metres, swing between the open stop and the closed position in radians, and the efficiency of the gears
 * (0 keeps the current value). Call Config_Derive() afterwards.
 */
void     Config_SetGearedFinger(ag_config_t *cfg, float ratio, float pad_radius_m, float swing_rad, float efficiency);

/** Human readable name helpers (telemetry, command responses). */
const char *Config_MotorTypeName(ag_motor_type_t t);
const char *Config_UnknownName(ag_unknown_t u);

#ifdef __cplusplus
}
#endif

#endif /* AG_CONFIG_H */
