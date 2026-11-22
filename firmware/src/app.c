/**
 * @file app.c
 * @brief See app.h.
 */
#include <string.h>
#include "app.h"
#include "system/fault_manager.h"
#include "hal/ag_hal.h"

app_t g_app;

void App_CurrentIsr(const ag_hal_adc_frame_t *frame, void *ctx)
{
    (void) ctx;
    Motor_CurrentIsr(&g_app.motor, frame);
}

void App_TickIsr(void *ctx)
{
    (void) ctx;
    g_app.tick_count++;
    Motor_Tick(&g_app.motor);
    if ((g_app.tick_count % g_app.gripper_div) == 0u)
    {
        Gripper_Tick(&g_app.gripper);
    }
    AG_HAL_WatchdogKick();
}

void App_Init(void)
{
    memset(&g_app, 0, sizeof(g_app));

    Config_LoadDefaults(&g_app.cfg, (ag_motor_type_t) AG_DEFAULT_MOTOR_TYPE);
    uint32_t unknowns = 0u;
    uint32_t cfg_faults = Config_Validate(&g_app.cfg, &unknowns);

    Fault_Init();
    Motor_Init(&g_app.motor, &g_app.cfg, AG_VBUS_DIVIDER_RATIO);

    float gripper_dt = 1.0f / (float) g_app.cfg.rates.gripper_loop_hz;
    Gripper_Init(&g_app.gripper, &g_app.cfg, &g_app.motor, gripper_dt);
    Telemetry_Init(&g_app.telemetry, &g_app.cfg);
    Command_Init(&g_app.command, &g_app.cfg, &g_app.gripper, &g_app.telemetry);

    g_app.gripper_div = g_app.cfg.rates.motion_loop_hz / g_app.cfg.rates.gripper_loop_hz;
    if (g_app.gripper_div == 0u) { g_app.gripper_div = 1u; }
    g_app.telemetry_period_ms = 1000u / g_app.cfg.rates.telemetry_hz;

    ag_hal_init_t hal;
    memset(&hal, 0, sizeof(hal));
    hal.topology             = (g_app.cfg.motor_type == AG_MOTOR_TYPE_BLDC) ? AG_HAL_PWM_THREE_PHASE : AG_HAL_PWM_DUAL_HBRIDGE;
    hal.sample_point         = (g_app.cfg.current_sense.topology == AG_SENSE_BRIDGE_RETURN_UNSIGNED) ? AG_HAL_SAMPLE_QUARTER : AG_HAL_SAMPLE_TROUGH;
    hal.pwm_frequency_hz     = g_app.cfg.rates.pwm_frequency_hz;
    hal.dead_time_ns         = g_app.cfg.rates.dead_time_ns;
    hal.current_loop_divider = g_app.cfg.rates.current_loop_divider;
    hal.sense_channel_count  = g_app.cfg.current_sense.channel_count;
    hal.tick_hz              = g_app.cfg.rates.motion_loop_hz;
    hal.current_isr          = App_CurrentIsr;
    hal.tick_isr             = App_TickIsr;
    hal.vbus_divider_ratio   = AG_VBUS_DIVIDER_RATIO;
    hal.adc_reference_v      = g_app.cfg.current_sense.adc_reference_v;
    AG_HAL_Init(&hal);

    if (cfg_faults != 0u)
    {
        Fault_Raise(AG_FAULT_CONFIG);
    }
    RefAngle_Init(&g_app.ref, &g_app.cfg);
    Telemetry_SetRef(&g_app.telemetry, &g_app.ref);
    Command_SetRef(&g_app.command, &g_app.ref);
    Telemetry_RequestHeader(&g_app.telemetry);
}

void App_Step(void)
{
    Command_Poll(&g_app.command);

    uint32_t now_ms = AG_HAL_TimeUs() / 1000u;

    /* Reference encoder, 100 Hz: one short bus transaction, results only go to telemetry and `enc`. */
    if ((uint32_t) (now_ms - g_app.ref_last_ms) >= 10u)
    {
        g_app.ref_last_ms = now_ms;
        /* The field angle must be as fresh as the encoder reading: the gripper's copy of the motor state is up to
         * one gripper period (4 ms) old, which at 130 rad/s electrical is half a radian of apparent load angle.
         * Motor_Snapshot() returns what the current loop published in its last period (50 us). */
        /* And it must be the angle the field really has: the synchronous drive adds a damping offset of up to
         * +/-0.3 rad to the position reference, and the load-angle estimate is relative to the sum. */
        motor_state_t fresh;
        Motor_Snapshot(&g_app.motor, &fresh);
        RefAngle_Poll(&g_app.ref, fresh.angle_applied_rad, AG_HAL_TimeUs());
    }
    if ((uint32_t) (now_ms - g_app.telemetry_last_ms) >= g_app.telemetry_period_ms)
    {
        g_app.telemetry_last_ms = now_ms;
        Telemetry_Emit(&g_app.telemetry, &g_app.gripper, now_ms);
    }

    /* LED1: heartbeat (fast when enabled). LED2: fault. */
    uint32_t period = Motor_IsEnabled(&g_app.motor) ? 150u : 600u;
    if ((uint32_t) (now_ms - g_app.heartbeat_last_ms) >= period)
    {
        g_app.heartbeat_last_ms = now_ms;
        g_app.led_state = !g_app.led_state;
        AG_HAL_LedSet(0u, g_app.led_state);
    }
    AG_HAL_LedSet(1u, Fault_Any());
}
