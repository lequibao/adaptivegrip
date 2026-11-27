/**
 * @file app.h
 * @brief AdaptiveGrip application entry points, called by a port's main().
 *
 * App_Init() builds the configuration, the motor and gripper objects and starts the HAL with the ISR hooks.
 * App_Step() runs one iteration of the background work (commands, telemetry) and is called in a loop.
 */
#ifndef AG_APP_H
#define AG_APP_H

#include "ag_types.h"
#include "system/config.h"
#include "motor/motor.h"
#include "gripper/gripper.h"
#include "system/telemetry.h"
#include "system/command.h"

#ifdef __cplusplus
extern "C" {
#endif

#ifndef AG_VBUS_DIVIDER_RATIO
#define AG_VBUS_DIVIDER_RATIO 0.0f   /**< 0 = no bus voltage divider wired to the ADC. */
#endif

typedef struct
{
    ag_config_t  cfg;
    motor_t      motor;
    gripper_t    gripper;
    telemetry_t  telemetry;
    command_t    command;
    ref_angle_t  ref;              /**< Optional shaft encoder: validation only. */
    uint32_t     ref_last_ms;
    volatile uint32_t tick_count;
    volatile bool     gripper_due;
    uint32_t     gripper_div;
    uint32_t     telemetry_period_ms;
    uint32_t     time_ms;          /**< Milliseconds since start-up (wraps after 49.7 days). */
    bool         ref_zero_pending; /**< Zero the reference encoder once the rotor rests after an enable. */
    uint32_t     ref_zero_ms;      /**< When that was requested. */
    uint32_t     time_last_us;     /**< Microsecond clock at the last whole millisecond counted. */
    uint32_t     telemetry_last_ms;
    uint32_t     heartbeat_last_ms;
    bool         led_state;
    gripper_state_t last_state;    /**< For the state-change event lines. */
    bool         button_raw;       /**< Last sampled level of the user button. */
    bool         button_state;     /**< Debounced state. */
    uint32_t     button_change_ms; /**< When the raw level last changed. */
    gripper_cmd_t   button_pending;       /**< Close or release that a press asked for and that waits out
                                               grip.button_delay_s (GRIPPER_CMD_NONE = nothing waiting). */
    gripper_state_t button_pending_state; /**< State at that press; the wait is dropped if it changes by itself. */
    uint32_t     button_press_ms;  /**< When that press was taken. */
} app_t;

extern app_t g_app;

void App_Init(void);
void App_Step(void);
/** What LED2 shows: steady = holding a rigid object, blinking = a soft one, fast flicker = fault, else dark. */
bool App_VerdictLed(const gripper_status_t *gs, bool fault, uint32_t now_ms);
/** Hooks installed in the HAL. */
void App_CurrentIsr(const ag_hal_adc_frame_t *frame, void *ctx);
void App_TickIsr(void *ctx);

#ifdef __cplusplus
}
#endif

#endif /* AG_APP_H */
