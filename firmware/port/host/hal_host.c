/**
 * @file hal_host.c
 * @brief See hal_host.h.
 */
#include <string.h>
#include "hal_host.h"
#include "math/ag_math.h"

#define UART_RING 8192u

static ag_hal_init_t s_init;
static sim_motor_t  *s_sim;
static float    s_duty[AG_HAL_MAX_PWM_OUTPUTS];
static uint8_t  s_duty_count;
static bool     s_enabled;
static bool     s_killed;
static bool     s_driver_fault;
static bool     s_hw_oc;
static uint32_t s_time_us;
static uint32_t s_period_count;
static uint32_t s_isr_count;
static uint32_t s_ticks_per_period_x1000; /* fixed point tick scheduling */
static uint32_t s_tick_accum;
static bool     s_led[2];
static uint8_t  s_tx[UART_RING];
static size_t   s_tx_head, s_tx_tail;
static uint8_t  s_rx[UART_RING];
static size_t   s_rx_head, s_rx_tail;

void HostHal_AttachSim(sim_motor_t *sim) { s_sim = sim; }

bool AG_HAL_Init(const ag_hal_init_t *init)
{
    s_init = *init;
    s_duty_count = (init->topology == AG_HAL_PWM_THREE_PHASE) ? 3u : 4u;
    for (uint8_t i = 0; i < AG_HAL_MAX_PWM_OUTPUTS; i++) { s_duty[i] = 0.5f; }
    s_enabled = false;
    s_killed  = false;
    s_time_us = 0u;
    s_period_count = 0u;
    s_isr_count = 0u;
    s_tick_accum = 0u;
    /* ticks per PWM period in 1/1000 units */
    s_ticks_per_period_x1000 = (init->pwm_frequency_hz == 0u) ? 0u : (uint32_t) ((uint64_t) init->tick_hz * 1000u / init->pwm_frequency_hz);
    s_tx_head = s_tx_tail = 0u;
    s_rx_head = s_rx_tail = 0u;
    return true;
}

void AG_HAL_PwmEnable(bool enable)
{
    if (enable && s_killed)
    {
        s_killed = false; /* re-arm after a kill once the core re-enables */
    }
    s_enabled = enable;
}

bool AG_HAL_PwmIsEnabled(void) { return s_enabled; }

void AG_HAL_PwmSetDuties(const float *duty, uint8_t count)
{
    if (count > AG_HAL_MAX_PWM_OUTPUTS) { count = AG_HAL_MAX_PWM_OUTPUTS; }
    for (uint8_t i = 0; i < count; i++) { s_duty[i] = duty[i]; }
}

void AG_HAL_PwmKill(void)
{
    s_enabled = false;
    s_killed  = true;
}

bool AG_HAL_DriverFault(void) { return s_driver_fault; }
void AG_HAL_ClearHwTrip(void) { s_hw_oc = false; }
uint32_t AG_HAL_TimeUs(void)  { return s_time_us; }
void AG_HAL_IsrTime(float *last_us, float *max_us, uint32_t *overruns, bool reset)
{
    (void) reset;
    if (last_us != NULL)  { *last_us = 0.0f; }
    if (max_us != NULL)   { *max_us = 0.0f; }
    if (overruns != NULL) { *overruns = 0u; }
}
void AG_HAL_DelayMs(uint32_t ms) { HostHal_RunMs(ms); }

static size_t Ring_Free(size_t head, size_t tail) { return UART_RING - 1u - ((head - tail + UART_RING) % UART_RING); }

size_t AG_HAL_UartWrite(const uint8_t *data, size_t len)
{
    size_t n = 0u;
    while (n < len && Ring_Free(s_tx_head, s_tx_tail) > 0u)
    {
        s_tx[s_tx_head] = data[n++];
        s_tx_head = (s_tx_head + 1u) % UART_RING;
    }
    return n;
}

size_t AG_HAL_UartRead(uint8_t *data, size_t len)
{
    size_t n = 0u;
    while (n < len && s_rx_tail != s_rx_head)
    {
        data[n++] = s_rx[s_rx_tail];
        s_rx_tail = (s_rx_tail + 1u) % UART_RING;
    }
    return n;
}

size_t AG_HAL_UartTxFree(void) { return Ring_Free(s_tx_head, s_tx_tail); }

void AG_HAL_LedSet(uint8_t index, bool on) { if (index < 2u) { s_led[index] = on; } }
static bool s_button;
bool HostHal_Led(uint8_t index) { return (index < 2u) ? s_led[index] : false; }
void HostHal_SetButton(bool pressed) { s_button = pressed; }
void HostHal_SetTimeUs(uint32_t time_us) { s_time_us = time_us; }
bool AG_HAL_ButtonPressed(void) { return s_button; }
void AG_HAL_DebugDac(uint8_t channel, float value_0_to_1) { (void) channel; (void) value_0_to_1; }
uint32_t AG_HAL_EnterCritical(void) { return 0u; }
void AG_HAL_ExitCritical(uint32_t key) { (void) key; }
void AG_HAL_WatchdogKick(void) {}

static bool  s_ref_fitted = true;
static float s_ref_dir    = 1.0f;
void HostHal_SetRefAngle(bool fitted, float direction) { s_ref_fitted = fitted; s_ref_dir = (direction < 0.0f) ? -1.0f : 1.0f; }

bool AG_HAL_RefAngleRead(float *angle_rad)
{
    if ((s_sim == NULL) || !s_ref_fitted)
    {
        return false;
    }
    /* An ideal 12-bit absolute encoder on the simulated shaft, 0..2pi. */
    float a = AG_WrapPi(s_ref_dir * s_sim->theta_m);
    if (a < 0.0f) { a += AG_TWO_PI; }
    float lsb = AG_TWO_PI / 4096.0f;
    *angle_rad = lsb * (float) (uint32_t) (a / lsb);
    return true;
}

size_t AG_HAL_RefAngleDiag(char *buf, size_t cap) { if (cap > 0u) { buf[0] = '\0'; } return 0u; }

uint16_t AG_HAL_RefRawCount(void)
{
    if ((s_sim == NULL) || !s_ref_fitted) { return 0u; }
    return (uint16_t) (int32_t) (s_ref_dir * s_sim->theta_m * (4096.0f / AG_TWO_PI));
}

uint32_t AG_HAL_RefAngleStatus(void)
{
    return ((s_sim != NULL) && s_ref_fitted) ? (AG_HAL_REF_PRESENT | AG_HAL_REF_MAGNET_OK) : 0u;
}

/* ------------------------------------------------------------------------------------------------ test helpers */

void HostHal_RunPeriods(uint32_t periods)
{
    float period_s = 1.0f / (float) s_init.pwm_frequency_hz;
    uint32_t period_us = 1000000u / s_init.pwm_frequency_hz;
    for (uint32_t k = 0; k < periods; k++)
    {
        if (s_sim != NULL)
        {
            Sim_Step(s_sim, s_duty, s_duty_count, period_s, s_enabled);
        }
        s_time_us += period_us;
        s_period_count++;

        if ((s_init.current_isr != NULL) && ((s_period_count % s_init.current_loop_divider) == 0u))
        {
            ag_hal_adc_frame_t frame;
            if (s_sim != NULL)
            {
                Sim_AdcFrame(s_sim, &frame, s_time_us);
            }
            else
            {
                memset(&frame, 0, sizeof(frame));
                frame.channel_count = s_init.sense_channel_count;
            }
            frame.hw_overcurrent = s_hw_oc;
            s_isr_count++;
            s_init.current_isr(&frame, s_init.current_ctx);
        }

        s_tick_accum += s_ticks_per_period_x1000;
        while (s_tick_accum >= 1000u)
        {
            s_tick_accum -= 1000u;
            if (s_init.tick_isr != NULL)
            {
                s_init.tick_isr(s_init.tick_ctx);
            }
        }
    }
}

void HostHal_RunMs(uint32_t ms)
{
    uint32_t periods = (uint32_t) (((uint64_t) ms * s_init.pwm_frequency_hz) / 1000u);
    HostHal_RunPeriods(periods);
}

void HostHal_InjectRx(const char *text)
{
    while (*text != '\0' && Ring_Free(s_rx_head, s_rx_tail) > 0u)
    {
        s_rx[s_rx_head] = (uint8_t) *text++;
        s_rx_head = (s_rx_head + 1u) % UART_RING;
    }
}

size_t HostHal_ReadTx(char *out, size_t cap)
{
    size_t n = 0u;
    while (n + 1u < cap && s_tx_tail != s_tx_head)
    {
        out[n++] = (char) s_tx[s_tx_tail];
        s_tx_tail = (s_tx_tail + 1u) % UART_RING;
    }
    if (cap > 0u) { out[n] = '\0'; }
    return n;
}

void HostHal_SetDriverFault(bool fault) { s_driver_fault = fault; }
bool HostHal_Killed(void) { return s_killed; }
bool HostHal_OutputsEnabled(void) { return s_enabled; }
const float *HostHal_Duties(uint8_t *count) { if (count) { *count = s_duty_count; } return s_duty; }
void HostHal_SetHwOvercurrent(bool trip) { s_hw_oc = trip; }
uint32_t HostHal_IsrCount(void) { return s_isr_count; }
