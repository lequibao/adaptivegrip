/**
 * @file hal_ra6t3.c
 * @brief ag_hal.h implementation for the Renesas FPB-RA6T3 on FSP 5.4.0 (driver APIs unchanged through 6.x).
 *
 * Resources
 * ---------
 *  PWM      GPT1 (U / stepper bridge A: GTIOC1A/1B), GPT2 (V / bridge B), GPT4 (W, BLDC) in symmetric triangle
 *           mode at AG_PWM_FREQUENCY_HZ; BLDC uses r_gpt_three_phase with hardware dead time, the stepper drives
 *           the four half-bridge inputs with independent duties and no dead time (the driver IC adds it).
 *           Both timers of the stepper are started together through the GTSTR register.
 *  ADC      ADC0 single scan of AN000..AN002 (shunts, sample-and-hold), AN004 (Vbus), AN005 (aux), triggered by
 *           GPT1's A/D start request A just after the carrier trough, routed through the ELC (GPT1_AD_TRIG_A ->
 *           ADC0); the scan-end interrupt runs the current loop.
 *           The three shunt inputs go through the internal PGA in pseudo-differential mode (gain 2.333, offset
 *           AVCC/2) so the 100 mOhm shunts need no external amplifier.
 *  POEG0    GTETRGA (driver nFAULT) and software disable: all GTIOC outputs forced low.
 *  AGT0     1 kHz tick for the motion loop and the gripper state machine.
 *  SCI0     115200 8N1 telemetry/command UART on Arduino D0/D1 (the on-board debugger has no VCOM).
 *  RTT      the same console through the debug probe (rtt_console.c): output is mirrored, input is merged.
 *  DAC0/1   debug outputs. LED1 heartbeat, LED2 fault, SW1 button.
 *  DWT      cycle counter as the microsecond time base.
 */
#include <string.h>
#include "hal_data.h"
#include "hal/ag_hal.h"
#include "app.h"
#include "rtt_console.h"
#include "as5600.h"
#include "encoder_quad.h"

#define UART_RING 2048u

static ag_hal_init_t s_init;
static volatile bool s_outputs_enabled;
static volatile bool s_killed;
static volatile bool s_hw_trip;
static volatile uint32_t s_period_count;
static uint8_t  s_duty_count;
static uint16_t s_duty_counts[AG_HAL_MAX_PWM_OUTPUTS];
static uint32_t s_cycles_per_us;
static volatile uint32_t s_time_us;   /* advanced by one carrier period in every ADC scan-end interrupt */
/* Run time of the current-loop interrupt, in counts of the PWM timer since the carrier trough that triggered
 * the conversion (the timer counts up from the trough to its period value and down again). */
volatile uint32_t g_isr_exit_counts;      /* at the return of the last interrupt */
volatile uint32_t g_isr_exit_counts_max;
volatile uint32_t g_isr_overruns;         /* interrupts that returned after the next trough */

#define AG_STACK_FILL 0xA5A5A5A5u

/* Black box: the last AG_TRACE_LEN current-loop samples taken while the outputs were enabled. It stops
 * advancing when the stage is switched off, so after a trip it holds the run-up to it. "Impossible" samples (a
 * sense input far below its zero level) are counted all the time. To look at one, set g_trace_glitch_trigger
 * (tools/trace_dump.py --glitch-trigger on): the buffer then also stops AG_TRACE_POST samples after the next
 * such sample. That trigger is off by default, because the glitch is frequent on the DRV8316 board and a buffer
 * frozen on it minutes earlier showed nothing of a later trip [bench 2026-11-22]. Re-armed at every enable.
 * Read over SWD with tools/trace_dump.py; costs 4 KB of RAM and a few cycles per interrupt. */
#define AG_TRACE_LEN        256u
#define AG_TRACE_POST       96u
#define AG_TRACE_LOW_COUNTS 1900u   /* 1.53 V: about 0.85 A below the zero of a 150 mV/A amplifier */
typedef struct
{
    uint16_t raw[3];    /* ADC counts, phase order U V W (after any channel swap) */
    uint16_t high[3];   /* commanded high-time counts per phase for the following period */
    uint16_t vbus;      /* ADC counts of the bus-voltage input (AN004): a reference for the ADC itself */
    uint16_t pins;      /* bit0 EN, bit1 PWM U, bit2 PWM V, bit3 PWM W pin level, bit4 counting up */
} ag_trace_sample_t;
volatile uint32_t  g_trace_count;                 /* samples written since reset */
volatile uint32_t  g_trace_glitches;              /* samples with a sense input below AG_TRACE_LOW_COUNTS */
volatile uint16_t  g_trace_post;                  /* samples left before the freeze, 0 = not triggered */
volatile bool      g_trace_frozen;
volatile uint8_t   g_trace_glitch_trigger;        /* 1: freeze AG_TRACE_POST samples after the next glitch sample */
static uint32_t    s_trace_since_enable;          /* the trigger ignores the driver's wake-up (first 100 ms) */
ag_trace_sample_t  g_trace[AG_TRACE_LEN];
extern uint32_t __StackLimit;

static uint8_t  s_tx[UART_RING];
static volatile size_t s_tx_head, s_tx_tail;
static volatile bool   s_tx_busy;
static uint8_t  s_tx_chunk[128];
static uint8_t  s_rx[UART_RING];
static volatile size_t s_rx_head, s_rx_tail;

/* ------------------------------------------------------------------------------------------------ helpers */

static inline size_t Ring_Used(size_t head, size_t tail) { return (head - tail + UART_RING) % UART_RING; }
static inline size_t Ring_Free(size_t head, size_t tail) { return UART_RING - 1u - Ring_Used(head, tail); }

static void Dwt_Init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;
    s_cycles_per_us = SystemCoreClock / 1000000u;
    if (s_cycles_per_us == 0u) { s_cycles_per_us = 200u; }
    s_time_us     = 0u;
}

/**
 * Paint the unused part of the main stack so its high-water mark can be read over SWD: the first word above
 * __StackLimit that no longer holds AG_STACK_FILL marks the deepest the stack has ever been.
 */
static void Stack_Paint(void)
{
    uint32_t *p   = &__StackLimit;
    uint32_t *end = (uint32_t *) (__get_MSP() - 64u);
    while (p < end)
    {
        *p++ = AG_STACK_FILL;
    }
}

/**
 * RA6T3 PGA, pseudo-differential mode on AN000..AN002 against PGAVSS000 (P003):
 *   Vout = G * (ANn - PGAVSS) + AVCC0/2,   P00nDG: 00 = 1.5, 01 = 2.333, 10 = 4.0, 11 = 5.667
 * Register access per the RA6T3 Hardware User's Manual (ADPGACR / ADPGAGS0 / ADPGADCR0); FSP's r_adc disables
 * the PGA at open, so this runs after R_ADC_Open and before the first scan. Verify on hardware (docs/bringup.md).
 */
static void Pga_ConfigureDifferential(uint8_t channel_mask, uint8_t dg)
{
    uint16_t acr   = R_ADC0->ADPGACR;
    uint16_t dcr   = R_ADC0->ADPGADCR0;
    uint16_t gain  = R_ADC0->ADPGAGS0;
    for (uint8_t ch = 0; ch < 3u; ch++)
    {
        if (channel_mask & (1u << ch))
        {
            uint16_t shift = (uint16_t) (ch * 4u);
            /* SEL0 = 0 (no through path), SEL1 = 1 (amplifier path), ENAMP = 1, GEN = 1 */
            acr  = (uint16_t) ((acr & (uint16_t) ~(0xFu << shift)) | (uint16_t) (0xEu << shift));
            /* DEN = 1, DG = dg */
            dcr  = (uint16_t) ((dcr & (uint16_t) ~(0xFu << shift)) | (uint16_t) (((uint16_t) (dg & 0x3u) | 0x8u) << shift));
            gain = (uint16_t) (gain & (uint16_t) ~(0xFu << shift));      /* single-ended gain field unused */
        }
    }
    R_ADC0->ADPGAGS0  = gain;
    R_ADC0->ADPGADCR0 = dcr;
    R_ADC0->ADPGACR   = acr;
}

static void Pwm_WriteDuties(void)
{
#if AG_DEFAULT_MOTOR_TYPE == 1
    /* R_GPT_THREE_PHASE_DutyCycleSet() takes the raw compare value, not a duty: GTIOCA is high while the counter
     * is above it, so high time = period - compare (unlike R_GPT_DutyCycleSet, which converts for us). Passing
     * the duty straight through inverted every phase voltage; found on the bench 2026-11-22 when the current
     * loop ran away. The API also rejects 0 and values >= period, which would silently keep the old duty. */
    three_phase_duty_cycle_t d;
    for (uint8_t ch = 0; ch < 3u; ch++)
    {
        uint32_t high = s_duty_counts[ch];
        if (high < 1u)                           { high = 1u; }
        if (high > (AG_PWM_PERIOD_COUNTS - 1u))  { high = AG_PWM_PERIOD_COUNTS - 1u; }
        d.duty[ch]        = AG_PWM_PERIOD_COUNTS - high;
        d.duty_buffer[ch] = d.duty[ch];
    }
    (void) R_GPT_THREE_PHASE_DutyCycleSet(&g_three_phase_ctrl, &d);
#else
    (void) R_GPT_DutyCycleSet(&g_gpt_u_ctrl, s_duty_counts[0], GPT_IO_PIN_GTIOCA);
    (void) R_GPT_DutyCycleSet(&g_gpt_u_ctrl, s_duty_counts[1], GPT_IO_PIN_GTIOCB);
    (void) R_GPT_DutyCycleSet(&g_gpt_v_ctrl, s_duty_counts[2], GPT_IO_PIN_GTIOCA);
    (void) R_GPT_DutyCycleSet(&g_gpt_v_ctrl, s_duty_counts[3], GPT_IO_PIN_GTIOCB);
#endif
}

static void Uart_KickTx(void)
{
    if (s_tx_busy)
    {
        return;
    }
    size_t used = Ring_Used(s_tx_head, s_tx_tail);
    if (used == 0u)
    {
        return;
    }
    size_t n = (used > sizeof(s_tx_chunk)) ? sizeof(s_tx_chunk) : used;
    for (size_t i = 0; i < n; i++)
    {
        s_tx_chunk[i] = s_tx[s_tx_tail];
        s_tx_tail = (s_tx_tail + 1u) % UART_RING;
    }
    s_tx_busy = true;
    if (FSP_SUCCESS != R_SCI_UART_Write(&g_uart0_ctrl, s_tx_chunk, (uint32_t) n))
    {
        s_tx_busy = false;
    }
}

/* ------------------------------------------------------------------------------------------------ callbacks */

void adc0_callback(adc_callback_args_t *p_args)
{
    if (ADC_EVENT_SCAN_COMPLETE != p_args->event)
    {
        return;
    }
    s_period_count++;
    s_time_us += (1000000u / AG_PWM_FREQUENCY_HZ);
    if ((s_period_count % s_init.current_loop_divider) != 0u)
    {
        return;
    }
    ag_hal_adc_frame_t frame;
    uint16_t v = 0u;
    /* Phase order of the sense inputs. AG_SENSE_SWAP_VW: the signal for phase V arrives on A2 and the one for
     * phase W on A1 (found on the bench with the SimpleFOCMini v2 wiring, 2026-11-22). */
#if defined(AG_SENSE_SWAP_VW)
    (void) R_ADC_Read(&g_adc0_ctrl, ADC_CHANNEL_0, &v); frame.raw[0] = v;
    (void) R_ADC_Read(&g_adc0_ctrl, ADC_CHANNEL_2, &v); frame.raw[1] = v;
    (void) R_ADC_Read(&g_adc0_ctrl, ADC_CHANNEL_1, &v); frame.raw[2] = v;
#else
    (void) R_ADC_Read(&g_adc0_ctrl, ADC_CHANNEL_0, &v); frame.raw[0] = v;
    (void) R_ADC_Read(&g_adc0_ctrl, ADC_CHANNEL_1, &v); frame.raw[1] = v;
    (void) R_ADC_Read(&g_adc0_ctrl, ADC_CHANNEL_2, &v); frame.raw[2] = v;
#endif
    frame.raw[3] = 0u;
    (void) R_ADC_Read(&g_adc0_ctrl, ADC_CHANNEL_4, &v); frame.vbus_raw = v;
    (void) R_ADC_Read(&g_adc0_ctrl, ADC_CHANNEL_5, &v); frame.aux_raw  = v;
    bool trace_glitch = false;
    if (s_outputs_enabled)
    {
        if (s_trace_since_enable < 0xFFFFFFFFu) { s_trace_since_enable++; }
#if defined(AG_SENSE_EXTERNAL_CSA)
        if ((s_trace_since_enable > 2000u) &&
            ((frame.raw[0] < AG_TRACE_LOW_COUNTS) || (frame.raw[1] < AG_TRACE_LOW_COUNTS) || (frame.raw[2] < AG_TRACE_LOW_COUNTS)))
        {
            trace_glitch = true;
            g_trace_glitches++;
        }
#endif
    }
    if (s_outputs_enabled && !g_trace_frozen)
    {
        ag_trace_sample_t *t = &g_trace[g_trace_count % AG_TRACE_LEN];
        t->raw[0]  = frame.raw[0];      t->raw[1]  = frame.raw[1];      t->raw[2]  = frame.raw[2];
        t->high[0] = s_duty_counts[0];  t->high[1] = s_duty_counts[1];  t->high[2] = s_duty_counts[2];
        t->vbus    = frame.vbus_raw;
        t->pins    = (uint16_t) (((R_PORT5->PIDR >> 0) & 1u)
                               | (((R_PORT4->PIDR >> 9) & 1u) << 1)
                               | (((R_PORT1->PIDR >> 13) & 1u) << 2)
                               | (((R_PORT2->PIDR >> 5) & 1u) << 3)
                               | ((R_GPT1->GTST_b.TUCF & 1u) << 4));
        g_trace_count++;
        if (trace_glitch && (g_trace_glitch_trigger != 0u) && (g_trace_post == 0u)) { g_trace_post = AG_TRACE_POST; }
        if (g_trace_post != 0u)
        {
            g_trace_post--;
            if (g_trace_post == 0u) { g_trace_frozen = true; }
        }
    }
    frame.channel_count  = s_init.sense_channel_count;
    frame.timestamp_us   = AG_HAL_TimeUs();

    /* A POEG disable request that we did not issue ourselves is a hardware trip. */
    poeg_status_t st;
    if ((FSP_SUCCESS == R_POEG_StatusGet(&g_poeg0_ctrl, &st)) &&
        (st.state & (POEG_STATE_PIN_DISABLE_REQUEST | POEG_STATE_GPT_OR_COMPARATOR_DISABLE_REQUEST)))
    {
        s_hw_trip = true;
    }
    frame.hw_overcurrent = s_hw_trip;

    if (s_init.current_isr != NULL)
    {
        s_init.current_isr(&frame, s_init.current_ctx);
    }
    /* Where the carrier is now: counting up, the count itself; counting down, past the crest. An interrupt
     * that is still running at the next trough shows as a small figure again, so that case is caught by the
     * conversion that finished meanwhile: its scan-end flag is already pending when we get here. */
    {
        uint32_t pr  = R_GPT1->GTPR;
        uint32_t cnt = R_GPT1->GTCNT;
        uint32_t since = (R_GPT1->GTST_b.TUCF != 0u) ? cnt : (2u * pr - cnt);
        g_isr_exit_counts = since;
        if (since > g_isr_exit_counts_max) { g_isr_exit_counts_max = since; }
        if (R_ICU->IELSR_b[ADC0_SCAN_END_IRQn].IR != 0u) { g_isr_overruns++; }
    }
}

void agt_tick_callback(timer_callback_args_t *p_args)
{
    if ((TIMER_EVENT_CYCLE_END == p_args->event) && (s_init.tick_isr != NULL))
    {
        s_init.tick_isr(s_init.tick_ctx);
    }
}

void uart0_callback(uart_callback_args_t *p_args)
{
    switch (p_args->event)
    {
        case UART_EVENT_RX_CHAR:
            if (Ring_Free(s_rx_head, s_rx_tail) > 0u)
            {
                s_rx[s_rx_head] = (uint8_t) p_args->data;
                s_rx_head = (s_rx_head + 1u) % UART_RING;
            }
            break;
        case UART_EVENT_TX_COMPLETE:
            s_tx_busy = false;
            Uart_KickTx();
            break;
        default:
            break;
    }
}

void sw1_irq_callback(external_irq_callback_args_t *p_args)
{
    (void) p_args;
}

/* ------------------------------------------------------------------------------------------------ ag_hal API */

bool AG_HAL_Init(const ag_hal_init_t *init)
{
    s_init = *init;
    s_duty_count = (init->topology == AG_HAL_PWM_THREE_PHASE) ? 3u : 4u;
    for (uint8_t i = 0; i < AG_HAL_MAX_PWM_OUTPUTS; i++)
    {
        s_duty_counts[i] = (uint16_t) (AG_PWM_PERIOD_COUNTS / 2u);
    }
    if (s_init.current_loop_divider == 0u) { s_init.current_loop_divider = 1u; }
    s_outputs_enabled = false;
    s_killed  = false;
    s_hw_trip = false;
    s_tx_head = s_tx_tail = 0u;
    s_rx_head = s_rx_tail = 0u;
    s_tx_busy = false;

    Stack_Paint();
    Dwt_Init();
    Rtt_Init();
    (void) R_ELC_Open(&g_elc_ctrl, &g_elc_cfg);
    (void) R_ELC_Enable(&g_elc_ctrl);          /* carries the GPT1 A/D start request to ADC0 */

    /* UART first so early faults can be reported. */
    (void) R_SCI_UART_BaudCalculate(115200u, false, 5000u, &g_uart0_baud_setting);
    (void) R_SCI_UART_Open(&g_uart0_ctrl, &g_uart0_cfg);

    /* Output disable path before the timers. */
    (void) R_POEG_Open(&g_poeg0_ctrl, &g_poeg0_cfg);
    (void) R_POEG_Reset(&g_poeg0_ctrl);

    /* ADC: scan configuration, then the PGA (r_adc disables it at open), then wait for the GPT trigger. */
    (void) R_ADC_Open(&g_adc0_ctrl, &g_adc0_cfg);
    (void) R_ADC_ScanCfg(&g_adc0_ctrl, &g_adc0_channel_cfg);
#if defined(AG_SENSE_EXTERNAL_CSA)
    /* Amplified current signals from the driver (DRV8316 SOx): R_ADC_Open left the PGA off, so AN000..AN002 go
     * to the sample-and-hold circuits directly. */
    (void) Pga_ConfigureDifferential;
#else
    Pga_ConfigureDifferential(0x07u, 0x1u);   /* AN000..AN002, gain 2.333 */
#endif
    (void) R_ADC_ScanStart(&g_adc0_ctrl);      /* arms the hardware trigger */

    /* PWM timers run from init so the ADC is clocked by the carrier even while the outputs are off. */
#if AG_DEFAULT_MOTOR_TYPE == 1
    (void) R_GPT_THREE_PHASE_Open(&g_three_phase_ctrl, &g_three_phase_cfg);
    Pwm_WriteDuties();
    (void) R_GPT_THREE_PHASE_Start(&g_three_phase_ctrl);
#else
    (void) R_GPT_Open(&g_gpt_u_ctrl, &g_gpt_u_cfg);
    (void) R_GPT_Open(&g_gpt_v_ctrl, &g_gpt_v_cfg);
    Pwm_WriteDuties();
    /* Simultaneous start of channels 1 and 2 so the two carriers (and the trough sampling) stay aligned. */
    R_GPT1->GTSTR = (1U << 1) | (1U << 2);
#endif
    /* Outputs stay disabled (POEG software request) until AG_HAL_PwmEnable(true). */
    (void) R_POEG_OutputDisable(&g_poeg0_ctrl);
    R_IOPORT_PinWrite(&g_ioport_ctrl, AG_PIN_DRV_ENABLE, BSP_IO_LEVEL_LOW);

    (void) R_DAC_Open(&g_dac0_ctrl, &g_dac0_cfg);
    (void) R_DAC_Start(&g_dac0_ctrl);
    (void) R_DAC_Open(&g_dac1_ctrl, &g_dac1_cfg);
    (void) R_DAC_Start(&g_dac1_ctrl);

    (void) R_ICU_ExternalIrqOpen(&g_sw1_irq_ctrl, &g_sw1_irq_cfg);
    (void) R_ICU_ExternalIrqEnable(&g_sw1_irq_ctrl);

#if defined(AG_ENCODER_QUAD_CPR)
    EncoderQuad_Init();
#elif defined(AG_ENCODER_AS5600)
    As5600_Init();
#endif

    (void) R_AGT_Open(&g_agt_tick_ctrl, &g_agt_tick_cfg);
    (void) R_AGT_Start(&g_agt_tick_ctrl);
    return true;
}

void AG_HAL_PwmEnable(bool enable)
{
    if (enable)
    {
        s_killed = false;
        if (!s_outputs_enabled) { g_trace_post = 0u; g_trace_frozen = false; s_trace_since_enable = 0u; }   /* re-arm the black box */
        Pwm_WriteDuties();
        (void) R_POEG_Reset(&g_poeg0_ctrl);          /* release the software disable */
        R_IOPORT_PinWrite(&g_ioport_ctrl, AG_PIN_DRV_ENABLE, BSP_IO_LEVEL_HIGH);
        s_outputs_enabled = true;
    }
    else
    {
        R_IOPORT_PinWrite(&g_ioport_ctrl, AG_PIN_DRV_ENABLE, BSP_IO_LEVEL_LOW);
        (void) R_POEG_OutputDisable(&g_poeg0_ctrl);  /* all GTIOC outputs to their disable level (low) */
        s_outputs_enabled = false;
    }
}

bool AG_HAL_PwmIsEnabled(void)
{
    return s_outputs_enabled;
}

void AG_HAL_PwmSetDuties(const float *duty, uint8_t count)
{
    if (count > s_duty_count) { count = s_duty_count; }
    for (uint8_t i = 0; i < count; i++)
    {
        float d = duty[i];
        if (d < 0.0f) { d = 0.0f; }
        if (d > 1.0f) { d = 1.0f; }
        s_duty_counts[i] = (uint16_t) (d * (float) AG_PWM_PERIOD_COUNTS + 0.5f);
    }
    if (s_outputs_enabled)
    {
        Pwm_WriteDuties();
    }
}

void AG_HAL_PwmKill(void)
{
    R_IOPORT_PinWrite(&g_ioport_ctrl, AG_PIN_DRV_ENABLE, BSP_IO_LEVEL_LOW);
    (void) R_POEG_OutputDisable(&g_poeg0_ctrl);
    s_outputs_enabled = false;
    s_killed = true;
}

bool AG_HAL_DriverFault(void)
{
    bsp_io_level_t level = BSP_IO_LEVEL_HIGH;
    (void) R_IOPORT_PinRead(&g_ioport_ctrl, AG_PIN_DRV_NFAULT, &level);
    return (level == BSP_IO_LEVEL_LOW);
}

void AG_HAL_ClearHwTrip(void)
{
    s_hw_trip = false;
    (void) R_POEG_Reset(&g_poeg0_ctrl);
    if (!s_outputs_enabled)
    {
        (void) R_POEG_OutputDisable(&g_poeg0_ctrl);
    }
}

/**
 * Microseconds since start-up, wrapping at 2^32 (71.6 minutes) so that unsigned differences stay correct.
 *
 * Counted in carrier periods by the ADC scan-end interrupt (50 us steps at 20 kHz), i.e. by the same timer that
 * runs the current loop. It used to come from the debug unit's cycle counter (DWT->CYCCNT), which has two
 * faults: it wraps every 21.5 s at 200 MHz, and the debug probe switches it off when a debug session closes.
 * Found on the bench 2026-11-22: with the console detached every main-loop timer (telemetry, heartbeat, encoder
 * polling) stood still while the interrupt-driven control carried on.
 */
uint32_t AG_HAL_TimeUs(void)
{
    return s_time_us;
}

void AG_HAL_IsrTime(float *last_us, float *max_us, uint32_t *overruns, bool reset)
{
    /* The timer runs from the trough to its period value in half a carrier period. */
    float us_per_count = (0.5f * 1.0e6f / (float) AG_PWM_FREQUENCY_HZ) / (float) R_GPT1->GTPR;
    if (last_us != NULL)  { *last_us = us_per_count * (float) g_isr_exit_counts; }
    if (max_us != NULL)   { *max_us  = us_per_count * (float) g_isr_exit_counts_max; }
    if (overruns != NULL) { *overruns = g_isr_overruns; }
    if (reset)
    {
        g_isr_exit_counts_max = 0u;
        g_isr_overruns        = 0u;
    }
}

void AG_HAL_DelayMs(uint32_t ms)
{
    R_BSP_SoftwareDelay(ms, BSP_DELAY_UNITS_MILLISECONDS);
}

size_t AG_HAL_UartWrite(const uint8_t *data, size_t len)
{
    /* Mirror to the debug-probe console; dropped silently when no host is reading. */
    (void) Rtt_Write(data, len);

    size_t n = 0u;
    while ((n < len) && (Ring_Free(s_tx_head, s_tx_tail) > 0u))
    {
        s_tx[s_tx_head] = data[n++];
        s_tx_head = (s_tx_head + 1u) % UART_RING;
    }
    Uart_KickTx();
    return n;
}

size_t AG_HAL_UartRead(uint8_t *data, size_t len)
{
    size_t n = 0u;
    while ((n < len) && (s_rx_tail != s_rx_head))
    {
        data[n++] = s_rx[s_rx_tail];
        s_rx_tail = (s_rx_tail + 1u) % UART_RING;
    }
    if (n < len)
    {
        n += Rtt_Read(&data[n], len - n);   /* commands typed into the debug-probe console */
    }
    return n;
}

size_t AG_HAL_UartTxFree(void)
{
    return Ring_Free(s_tx_head, s_tx_tail);
}

void AG_HAL_LedSet(uint8_t index, bool on)
{
    bsp_io_port_pin_t pin = (index == 0u) ? AG_PIN_LED1 : AG_PIN_LED2;
    R_IOPORT_PinWrite(&g_ioport_ctrl, pin, on ? BSP_IO_LEVEL_HIGH : BSP_IO_LEVEL_LOW);
}

bool AG_HAL_ButtonPressed(void)
{
    bsp_io_level_t level = BSP_IO_LEVEL_HIGH;
    (void) R_IOPORT_PinRead(&g_ioport_ctrl, AG_PIN_SW1, &level);
    return (level == BSP_IO_LEVEL_LOW);
}

void AG_HAL_DebugDac(uint8_t channel, float value_0_to_1)
{
    if (value_0_to_1 < 0.0f) { value_0_to_1 = 0.0f; }
    if (value_0_to_1 > 1.0f) { value_0_to_1 = 1.0f; }
    uint16_t code = (uint16_t) (value_0_to_1 * 4095.0f);
    (void) R_DAC_Write((channel == 0u) ? &g_dac0_ctrl : &g_dac1_ctrl, code);
}

uint32_t AG_HAL_EnterCritical(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}

void AG_HAL_ExitCritical(uint32_t key)
{
    __set_PRIMASK(key);
}

/* Reference shaft encoder (validation only). Built in with AG_ENCODER_AS5600; otherwise "not fitted". */
bool AG_HAL_RefAngleRead(float *angle_rad)
{
#if defined(AG_ENCODER_QUAD_CPR)
    /* Incremental encoder: the count modulo one revolution, as an angle in 0..2pi. Only differences matter to
     * the caller (it unwraps), so the arbitrary zero of the counter is harmless. */
    int32_t count = EncoderQuad_Count();
    int32_t cpr   = (int32_t) (AG_ENCODER_QUAD_CPR);
    int32_t m     = count % cpr;
    if (m < 0) { m += cpr; }
    *angle_rad = (float) m * (6.28318530717959f / (float) cpr);
    return true;
#elif defined(AG_ENCODER_AS5600)
    uint16_t raw = 0u;
    if (!As5600_ReadRaw(&raw))
    {
        return false;
    }
    *angle_rad = (float) raw * (6.28318530717959f / 4096.0f);
    return true;
#else
    (void) angle_rad;
    return false;
#endif
}

size_t AG_HAL_RefAngleDiag(char *buf, size_t cap)
{
#if defined(AG_ENCODER_QUAD_CPR)
    return EncoderQuad_Diag(buf, cap, (uint32_t) (AG_ENCODER_QUAD_CPR));
#elif defined(AG_ENCODER_AS5600)
    return As5600_Diag(buf, cap);
#else
    if (cap > 0u) { buf[0] = '\0'; }
    return 0u;
#endif
}

uint16_t AG_HAL_RefRawCount(void)
{
#if defined(AG_ENCODER_QUAD_CPR)
    return (uint16_t) R_GPT5->GTCNT;     /* the hardware counter itself: no shared state with the main loop */
#else
    return 0u;
#endif
}

uint32_t AG_HAL_RefAngleStatus(void)
{
#if defined(AG_ENCODER_QUAD_CPR)
    return AG_HAL_REF_PRESENT | AG_HAL_REF_MAGNET_OK;   /* an incremental encoder cannot report either; assumed */
#elif defined(AG_ENCODER_AS5600)
    if (!As5600_Present())
    {
        return 0u;
    }
    uint8_t  st    = As5600_Status();
    uint32_t flags = AG_HAL_REF_PRESENT;
    if (st & 0x10u) { flags |= AG_HAL_REF_MAGNET_WEAK; }
    if (st & 0x08u) { flags |= AG_HAL_REF_MAGNET_STRONG; }
    if ((st & 0x20u) && !(st & 0x18u)) { flags |= AG_HAL_REF_MAGNET_OK; }
    return flags;
#else
    return 0u;
#endif
}

void AG_HAL_WatchdogKick(void)
{
    /* The IWDT is left stopped in the option bytes during bring-up (bsp_mcu_ofs_cfg.h). */
}
