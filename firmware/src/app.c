/**
 * @file app.c
 * @brief See app.h.
 */
#include <string.h>
#include "app.h"
#include "system/fmt.h"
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

    Config_LoadDefaults(&g_app.cfg);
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

/** A line of the application's own between the telemetry lines, in the form of the state-change lines. */
static void App_Note(uint32_t now_ms, const char *text)
{
    char  line[96];
    fmt_t f;
    Fmt_Init(&f, line, sizeof(line));
    Fmt_Str(&f, "# ");
    Fmt_UInt(&f, now_ms);
    Fmt_Char(&f, ' ');
    Fmt_Str(&f, Gripper_StateName(Gripper_Status(&g_app.gripper)->state));
    Fmt_Char(&f, ' ');
    Fmt_Str(&f, text);
    Fmt_Char(&f, '\n');
    if (!f.overflow && (AG_HAL_UartTxFree() >= f.len))
    {
        AG_HAL_UartWrite((const uint8_t *) line, f.len);
    }
}

/**
 * One-button operation, for running the gripper without a console: each press of the user button does the next
 * sensible thing for the current state.
 *   DISABLED -> enable        OPEN -> close        FAULT -> clear_fault
 *   anything in motion or holding (homing, approach, contact, hold) -> release
 * Debounced over 30 ms; acts on the press, not on the release.
 *
 * The two presses that set the finger in motion from rest, the close from OPEN and the opening from HOLD, act
 * grip.button_delay_s after the press, so that the hand is out of the way (and out of the picture) when it
 * moves. LED1 flickers during the wait. A second press in that time cancels it, and so does anything that
 * changes the state meanwhile. A press while the finger is moving stops it at once, as before.
 */
static void App_Button(uint32_t now_ms)
{
    if (g_app.button_pending != GRIPPER_CMD_NONE)
    {
        if (Gripper_Status(&g_app.gripper)->state != g_app.button_pending_state)
        {
            g_app.button_pending = GRIPPER_CMD_NONE;        /* overtaken: a console command, a fault, a timeout */
        }
        else if ((uint32_t) (now_ms - g_app.button_press_ms) >= (uint32_t) (g_app.cfg.grip.button_delay_s * 1000.0f))
        {
            gripper_cmd_t due = g_app.button_pending;
            g_app.button_pending = GRIPPER_CMD_NONE;
            (void) Gripper_Command(&g_app.gripper, due);
        }
    }

    bool raw = AG_HAL_ButtonPressed();
    if (raw != g_app.button_raw)
    {
        g_app.button_raw       = raw;
        g_app.button_change_ms = now_ms;
        return;
    }
    if ((raw == g_app.button_state) || ((uint32_t) (now_ms - g_app.button_change_ms) < 30u))
    {
        return;
    }
    g_app.button_state = raw;
    if (!raw)
    {
        return;
    }
    if (g_app.button_pending != GRIPPER_CMD_NONE)
    {
        g_app.button_pending = GRIPPER_CMD_NONE;
        App_Note(now_ms, "button: cancelled");
        return;
    }
    gripper_state_t state = Gripper_Status(&g_app.gripper)->state;
    gripper_cmd_t cmd;
    switch (state)
    {
        case GRIPPER_DISABLED: cmd = GRIPPER_CMD_ENABLE;      break;
        case GRIPPER_OPEN:     cmd = GRIPPER_CMD_CLOSE;       break;
        case GRIPPER_FAULT:    cmd = GRIPPER_CMD_CLEAR_FAULT; break;
        default:               cmd = GRIPPER_CMD_RELEASE;     break;
    }
    bool from_rest = (state == GRIPPER_OPEN) || (state == GRIPPER_HOLD);
    if (from_rest && (g_app.cfg.grip.button_delay_s > 0.0f))
    {
        g_app.button_pending       = cmd;
        g_app.button_pending_state = state;
        g_app.button_press_ms      = now_ms;
        App_Note(now_ms, (cmd == GRIPPER_CMD_CLOSE) ? "button: closing after the wait" : "button: opening after the wait");
        return;
    }
    (void) Gripper_Command(&g_app.gripper, cmd);
}

/**
 * One line per gripper state change, between the CSV telemetry lines and marked with '#' so that log readers can
 * tell them apart:  # <t_ms> <STATE> <message>   and, on entering CONTACT, the raw load-rise measurement.
 */
static void App_Events(uint32_t now_ms)
{
    const gripper_status_t *gs = Gripper_Status(&g_app.gripper);
    if (gs->state == g_app.last_state)
    {
        return;
    }
    if ((g_app.last_state == GRIPPER_DISABLED) && (gs->state == GRIPPER_OPEN))
    {
        /* Just enabled: the alignment has pulled the rotor onto the field, so the reference encoder can be
         * zeroed (what `enc zero` does by hand); without it the encoder's load angle stays blank after every
         * reset. Not at this instant, though: the rotor may still be swinging in. App_Step does it once the
         * shaft has been at rest for a moment. Validation output only; no effect without an encoder. */
        g_app.ref_zero_pending = true;
        g_app.ref_zero_ms      = now_ms;
    }
    if (gs->state != GRIPPER_OPEN)
    {
        g_app.ref_zero_pending = false;
    }
    g_app.last_state = gs->state;

    char  line[256];
    fmt_t f;
    Fmt_Init(&f, line, sizeof(line));
    Fmt_Str(&f, "# ");
    Fmt_UInt(&f, now_ms);
    Fmt_Char(&f, ' ');
    Fmt_Str(&f, Gripper_StateName(gs->state));
    Fmt_Char(&f, ' ');
    Fmt_Str(&f, (gs->message != NULL) ? gs->message : "");
    if (gs->state == GRIPPER_CONTACT)
    {
        const motor_t *m = &g_app.motor;
        Fmt_Str(&f, " rise_valid=");   Fmt_UInt(&f, m->latch_rise_valid ? 1u : 0u);
        Fmt_Str(&f, " travel_rad=");   Fmt_Float(&f, m->latch_rise_travel_rad, 4);
        Fmt_Str(&f, " d0=");           Fmt_Float(&f, m->latch_rise_delta0, 3);
        Fmt_Str(&f, " d1=");           Fmt_Float(&f, m->latch_rise_delta1, 3);
        Fmt_Str(&f, " raw_rad_per_a="); Fmt_Float(&f, gs->compliance.measured_compliance, 3);
        Fmt_Str(&f, " object_rad_per_a="); Fmt_Float(&f, gs->compliance.relative_compliance, 3);
        Fmt_Str(&f, " class=");        Fmt_Str(&f, Compliance_ClassName(gs->object_class));
        Fmt_Str(&f, " abrupt=");       Fmt_UInt(&f, m->latch_abrupt ? 1u : 0u);
        if (m->latch_on_excess)
        {
            /* Measured on the excess over the friction map: the learned level at both ends of the rise. */
            Fmt_Str(&f, " b0=");       Fmt_Float(&f, m->latch_rise_base0, 3);
            Fmt_Str(&f, " b1=");       Fmt_Float(&f, m->latch_rise_base1, 3);
        }
    }
    Fmt_Char(&f, '\n');
    if (!f.overflow && (AG_HAL_UartTxFree() >= f.len))
    {
        AG_HAL_UartWrite((const uint8_t *) line, f.len);
    }
}

void App_Step(void)
{
    Command_Poll(&g_app.command);

    /* Milliseconds counted from differences of the microsecond clock. That clock wraps every 71.6 minutes;
     * dividing it by 1000 made every time stamp restart from zero there. */
    uint32_t whole_ms = (uint32_t) (AG_HAL_TimeUs() - g_app.time_last_us) / 1000u;
    g_app.time_last_us += whole_ms * 1000u;
    g_app.time_ms      += whole_ms;
    uint32_t now_ms = g_app.time_ms;
    App_Button(now_ms);
    App_Events(now_ms);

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
        if (g_app.ref_zero_pending && ((uint32_t) (now_ms - g_app.ref_zero_ms) >= 300u))
        {
            /* At rest: under 0.05 rad/s on the filtered shaft speed. Give up after 3 s (no encoder, or a shaft
             * that never settles); `enc zero` remains available. */
            if (g_app.ref.present && (AG_Abs(g_app.ref.enc_vel_rad_s) < 0.05f))
            {
                (void) RefAngle_Zero(&g_app.ref);
                g_app.ref_zero_pending = false;
            }
            else if ((uint32_t) (now_ms - g_app.ref_zero_ms) >= 3000u)
            {
                g_app.ref_zero_pending = false;
            }
        }
    }
    if ((uint32_t) (now_ms - g_app.telemetry_last_ms) >= g_app.telemetry_period_ms)
    {
        g_app.telemetry_last_ms = now_ms;
        Telemetry_Emit(&g_app.telemetry, &g_app.gripper, now_ms);
    }

    /* LED1: steady while closing or gripping (approach, contact, hold), otherwise a heartbeat that is fast
     * when the stage is enabled and slow when it is not. On a bare motor closing and opening look the same, so
     * this is the only way to tell them apart without a console. While a press of the button waits to act it
     * flickers, in a hold too. LED2: the verdict on the object held, or a fault (App_VerdictLed). */
    gripper_state_t gstate = Gripper_Status(&g_app.gripper)->state;
    bool waiting  = (g_app.button_pending != GRIPPER_CMD_NONE);
    bool gripping = !waiting &&
                    ((gstate == GRIPPER_APPROACH) || (gstate == GRIPPER_CONTACT) || (gstate == GRIPPER_HOLD));
    uint32_t period = waiting ? 50u : (Motor_IsEnabled(&g_app.motor) ? 150u : 600u);
    if (gripping)
    {
        if (!g_app.led_state)
        {
            g_app.led_state = true;
            AG_HAL_LedSet(0u, true);
        }
        g_app.heartbeat_last_ms = now_ms;
    }
    else if ((uint32_t) (now_ms - g_app.heartbeat_last_ms) >= period)
    {
        g_app.heartbeat_last_ms = now_ms;
        g_app.led_state = !g_app.led_state;
        AG_HAL_LedSet(0u, g_app.led_state);
    }
    AG_HAL_LedSet(1u, App_VerdictLed(Gripper_Status(&g_app.gripper), Fault_Any(), now_ms));
}

/* LED2 says what is being held, so the verdict can be read off the board: steady = rigid, blinking (2.5 Hz) =
 * soft, dark = nothing held, or held without a clear verdict (medium, unknown). A fault flickers it at 10 Hz
 * whatever else is going on (it used to be steady for a fault, which now means rigid). */
bool App_VerdictLed(const gripper_status_t *gs, bool fault, uint32_t now_ms)
{
    if (fault)
    {
        return ((now_ms / 50u) & 1u) == 0u;
    }
    if ((gs->state != GRIPPER_HOLD) || gs->no_object)
    {
        return false;
    }
    if (gs->object_class == AG_OBJECT_RIGID)
    {
        return true;
    }
    if (gs->object_class == AG_OBJECT_SOFT)
    {
        return ((now_ms / 200u) & 1u) == 0u;
    }
    return false;
}
