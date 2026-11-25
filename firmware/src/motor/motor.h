/**
 * @file motor.h
 * @brief Motor facade used by the gripper layer. One API for both motor types:
 *
 *   - Stepper (2 H-bridges): current-regulated microstepping in the rotating commanded frame (dq) or per phase,
 *     synchronous (open-loop) positioning, current hold, back-EMF load/stall estimation.
 *   - BLDC (3-phase inverter): the same synchronous I/f drive for approach/hold, plus an optional sensorless
 *     closed loop (flux observer + PLL) that takes over at speed and hands back to the synchronous drive when the
 *     speed collapses (contact). Hall/encoder feedback modes are accepted by the configuration but not wired to
 *     hardware in this project.
 *
 * Everything time critical runs in Motor_CurrentIsr() (called by the HAL from the ADC-complete interrupt) and
 * Motor_Tick() (motion-loop rate). The gripper reads a snapshot (Motor_Snapshot) and issues commands; commands
 * only set targets and are safe to call from the main loop.
 */
#ifndef AG_MOTOR_H
#define AG_MOTOR_H

#include "ag_types.h"
#include "system/config.h"
#include "hal/ag_hal.h"
#include "drivers/power_stage.h"
#include "drivers/adc_current.h"
#include "motor/sync_field.h"
#include "motor/foc.h"
#include "motor/sensorless_observer.h"
#include "motor/motor_load.h"
#include "motor/motor_ident.h"
#include "motor/friction_map.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
    MOTOR_SEQ_OFF = 0,
    MOTOR_SEQ_CALIBRATING,   /**< Offset calibration with the stage disabled. */
    MOTOR_SEQ_READY
} motor_seq_t;

typedef struct
{
    ag_config_t       *cfg;      /**< Non-const: identification writes back R/L. */
    float              dt_isr;
    float              dt_tick;
    power_stage_t      ps;
    adc_current_t      adc;
    sync_field_t       sf;
    foc_t              foc;
    flux_observer_t    obs;
    motor_load_t       load;
    motor_ident_t      ident;
    ag_pi_t            speed_pi;
    volatile motor_mode_t mode;
    volatile motor_seq_t  seq;
    uint16_t           cal_settle;         /**< Samples still to discard before the offset average starts. */
    bool               closed_loop_allowed;
    bool               in_closed_loop;
    float              current_cap;        /**< Effective current ceiling (config, shunt, unverified cap). */
    float              iq_cmd;             /**< Closed-loop torque current reference. */
    float              align_timer_s;
    float              over_rated_s;
    ag_lpf_t           i2_filter;
    float              i_rms;
    float              theta_cmd_at_stall;
    float              advance_since_stall_e;
    bool               position_trusted;
    volatile uint32_t  isr_count;
    uint32_t           isr_count_last_tick;
    uint16_t           isr_missing_ticks;
    uint16_t           saturated_ticks;
    bool               stop_on_contact;    /**< Fast-loop reflex: freeze the field when contact is detected. */
    volatile bool      contact_latched;    /**< Set by the reflex; read and cleared by the gripper. */
    float              latch_int_d;        /**< Flux odometer at the latch instant (V*s): start of the relaxation. */
    float              latch_int_q;
    float              latch_int_abs;
    float              latch_delta_fast;   /**< Dynamic load-angle estimate at the latch instant (electrical rad). */
    bool               latch_delta_valid;
    /* Load rise before the stop (fast loop): field position and load angle the last time the load angle left
     * the free-running band (grip.rise_start_rad, with hysteresis), evaluated against the latch instant. */
    bool               rise_active;
    uint32_t           rise_drop_isr;      /**< isr_count when the last start was dropped (fell back into the band). */
    float              rise_theta_start;   /**< Applied field angle, mechanical rad. */
    float              rise_delta_start;   /**< Load angle there, electrical rad, positive = loaded. */
    float              rise_theta_end;     /**< Same at the first sign of the stop condition. */
    float              rise_delta_end;
    uint8_t            trace_flags;        /**< Reflex inputs of this period, for the contact trace. */
    bool               latch_rise_valid;   /**< A rise was in progress when the reflex latched. */
    bool               latch_abrupt;       /**< Latched on the stall path with no rise at all, although the estimate
                                                was working up to the stop: the rotor was stopped faster than the
                                                estimator can follow. */
    uint32_t           delta_valid_isr;    /**< isr_count of the last usable load-angle estimate. */
    uint16_t           reflex_hold;        /**< Periods the debounce counter has been held instead of decayed. */
    float              latch_rise_travel_rad; /**< Field travel from the start to the end of the rise, mech rad. */
    float              latch_rise_delta0;
    float              latch_rise_delta1;
    /* Friction map: the load angle the mechanism alone produces along the travel (learned with the jaws empty).
     * While it is valid the reflex and the rise measurement work on the excess over it. */
    friction_map_t     fmap;
    bool               rise_on_excess;     /**< This rise is being measured on the excess over the map. */
    ag_lpf_t           rise_lpf;           /**< 1 ms average of the excess, for the start of the measurement. */
    float              rise_base_start;    /**< Learned level where the rise started (0 without a map). */
    float              rise_base_end;      /**< Same at the first sign of the stop condition. */
    float              latch_rise_base0;
    float              latch_rise_base1;
    bool               latch_on_excess;    /**< The latched rise was measured on the excess. */
    uint32_t           latch_time_us;
    uint16_t           reflex_count;
    uint16_t           reflex_limit;
    float              closed_loop_holdoff_s; /**< Time left before closed loop may be re-entered after a handback. */
    ag_lpf_t           damp_lpf;           /**< Slow average of the load angle (removes the steady operating point). */
    float              damp_corr;          /**< Last field-speed correction (electrical rad/s). */
    float              damp_offset_e;      /**< Accumulated field offset from damping (bounded, electrical rad). */
    uint32_t           handover_count;     /**< Diagnostics: open-loop -> closed-loop transitions. */
    uint32_t           handback_count;
    motor_state_t      state;              /**< Written by the ISR. */
} motor_t;

/** @p vbus_divider_ratio 0 when no bus-voltage measurement is wired (nominal is used). */
void  Motor_Init(motor_t *m, ag_config_t *cfg, float vbus_divider_ratio);

/** Power stage on: runs offset calibration first, then idles at zero current. */
void  Motor_Enable(motor_t *m);
void  Motor_Disable(motor_t *m);
bool  Motor_IsReady(const motor_t *m);
bool  Motor_IsEnabled(const motor_t *m);

/** Fixed field, ramped current (rotor pulls into alignment). Use before the first move. */
void  Motor_Align(motor_t *m, float current_a);
bool  Motor_AlignDone(const motor_t *m);

/** Synchronous trapezoidal move of the mechanical angle. */
void  Motor_MoveTo(motor_t *m, float mech_angle, float vmax, float amax, float current_a);
/** Synchronous constant-velocity run (approach / homing / probe). */
void  Motor_RunVelocity(motor_t *m, float vel, float amax, float current_a);
/** Freeze the field where it is and regulate the current magnitude (ramped). */
void  Motor_Hold(motor_t *m, float current_a, float ramp_a_per_s);
/** Stop any motion (deceleration), keep the current. */
void  Motor_Stop(motor_t *m);
/** Zero current, outputs active. */
void  Motor_Idle(motor_t *m);
/** Redefine the mechanical angle reference (homing). */
void  Motor_SetMechAngle(motor_t *m, float mech_angle);
/** Allow the BLDC sensorless closed loop to take over when the observer locks. */
void  Motor_SetClosedLoopAllowed(motor_t *m, bool allow);
/** Start R/L identification; completes on its own, then returns to IDLE. */
void  Motor_StartIdent(motor_t *m, float i_test);
bool  Motor_IdentDone(const motor_t *m);
const motor_ident_t *Motor_IdentResult(const motor_t *m);

/** Hook for the HAL: current loop. */
void  Motor_CurrentIsr(motor_t *m, const ag_hal_adc_frame_t *frame);
/** Motion-loop update and monitoring (call at rates.motion_loop_hz). */
void  Motor_Tick(motor_t *m);

/** Copy the ISR-published state under a critical section. */
void  Motor_Snapshot(const motor_t *m, motor_state_t *out);
bool  Motor_TargetReached(const motor_t *m);
float Motor_CurrentCap(const motor_t *m);
/** Re-trust position (after homing). */
void  Motor_TrustPosition(motor_t *m);
/** Arm/disarm the fast-loop contact reflex (also clears the latch). */
void  Motor_SetStopOnContact(motor_t *m, bool enable);
/** True once the reflex froze the field; cleared by Motor_SetStopOnContact(). */
bool  Motor_ContactLatched(const motor_t *m);

/** Friction map (motor/friction_map.h). Begin: the move now starting, from the present position in direction
 *  @p dir over @p travel_rad at the motor, is run with nothing in the way and is to be learned. */
void  Motor_FrictionMapBegin(motor_t *m, float dir, float travel_rad);
/** End of that move. @p keep false (something was in the way) discards it. Returns true if a map is now valid. */
bool  Motor_FrictionMapEnd(motor_t *m, bool keep);
/** Forget the map (the position reference no longer means the same place). */
void  Motor_FrictionMapClear(motor_t *m);
bool  Motor_FrictionMapValid(const motor_t *m);
bool  Motor_FrictionMapLearning(const motor_t *m);

#ifdef __cplusplus
}
#endif

#endif /* AG_MOTOR_H */
