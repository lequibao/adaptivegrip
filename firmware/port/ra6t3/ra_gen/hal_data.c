/* AdaptiveGrip FPB-RA6T3: FSP module instances (hand written to the RASC conventions). */
#include "hal_data.h"

/* ------------------------------------------------------------------------------------------------ GPT PWM */

/* GPT1: carries the A/D start request at the carrier trough (counter just past zero while counting up). */
static const gpt_extended_pwm_cfg_t g_gpt_u_pwm_extend =
{
    .trough_ipl             = (BSP_IRQ_DISABLED),
    .trough_irq             = FSP_INVALID_VECTOR,
    .poeg_link              = GPT_POEG_LINK_POEG0,
#if AG_DEFAULT_MOTOR_TYPE == 1
    .output_disable         = (gpt_output_disable_t) (GPT_OUTPUT_DISABLE_DEAD_TIME_ERROR | GPT_OUTPUT_DISABLE_GTIOCA_GTIOCB_HIGH),
    .dead_time_count_up     = AG_DEAD_TIME_COUNTS,
    .dead_time_count_down   = AG_DEAD_TIME_COUNTS,
#else
    .output_disable         = GPT_OUTPUT_DISABLE_NONE,   /* independent half-bridge inputs: both high is legal */
    .dead_time_count_up     = 0,
    .dead_time_count_down   = 0,
#endif
    .adc_trigger            = GPT_ADC_TRIGGER_UP_COUNT_START_ADC_A,
    .adc_a_compare_match    = 4,
    .adc_b_compare_match    = 0,
    .interrupt_skip_source  = GPT_INTERRUPT_SKIP_SOURCE_NONE,
    .interrupt_skip_count   = GPT_INTERRUPT_SKIP_COUNT_0,
    .interrupt_skip_adc     = GPT_INTERRUPT_SKIP_ADC_NONE,
    .gtioca_disable_setting = GPT_GTIOC_DISABLE_LEVEL_LOW,
    .gtiocb_disable_setting = GPT_GTIOC_DISABLE_LEVEL_LOW,
};

static const gpt_extended_pwm_cfg_t g_gpt_vw_pwm_extend =
{
    .trough_ipl             = (BSP_IRQ_DISABLED),
    .trough_irq             = FSP_INVALID_VECTOR,
    .poeg_link              = GPT_POEG_LINK_POEG0,
#if AG_DEFAULT_MOTOR_TYPE == 1
    .output_disable         = (gpt_output_disable_t) (GPT_OUTPUT_DISABLE_DEAD_TIME_ERROR | GPT_OUTPUT_DISABLE_GTIOCA_GTIOCB_HIGH),
    .dead_time_count_up     = AG_DEAD_TIME_COUNTS,
    .dead_time_count_down   = AG_DEAD_TIME_COUNTS,
#else
    .output_disable         = GPT_OUTPUT_DISABLE_NONE,
    .dead_time_count_up     = 0,
    .dead_time_count_down   = 0,
#endif
    .adc_trigger            = GPT_ADC_TRIGGER_NONE,
    .adc_a_compare_match    = 0,
    .adc_b_compare_match    = 0,
    .interrupt_skip_source  = GPT_INTERRUPT_SKIP_SOURCE_NONE,
    .interrupt_skip_count   = GPT_INTERRUPT_SKIP_COUNT_0,
    .interrupt_skip_adc     = GPT_INTERRUPT_SKIP_ADC_NONE,
    .gtioca_disable_setting = GPT_GTIOC_DISABLE_LEVEL_LOW,
    .gtiocb_disable_setting = GPT_GTIOC_DISABLE_LEVEL_LOW,
};

#define AG_GPT_EXTEND(pwm_ext)                                                     \
    {                                                                              \
        .gtioca = { .output_enabled = true, .stop_level = GPT_PIN_LEVEL_LOW },     \
        .gtiocb = { .output_enabled = true, .stop_level = GPT_PIN_LEVEL_LOW },     \
        .start_source     = (gpt_source_t) (GPT_SOURCE_NONE),                      \
        .stop_source      = (gpt_source_t) (GPT_SOURCE_NONE),                      \
        .clear_source     = (gpt_source_t) (GPT_SOURCE_NONE),                      \
        .count_up_source  = (gpt_source_t) (GPT_SOURCE_NONE),                      \
        .count_down_source= (gpt_source_t) (GPT_SOURCE_NONE),                      \
        .capture_a_source = (gpt_source_t) (GPT_SOURCE_NONE),                      \
        .capture_b_source = (gpt_source_t) (GPT_SOURCE_NONE),                      \
        .capture_filter_gtioca = GPT_CAPTURE_FILTER_NONE,                          \
        .capture_filter_gtiocb = GPT_CAPTURE_FILTER_NONE,                          \
        .capture_a_ipl = (BSP_IRQ_DISABLED), .capture_a_irq = FSP_INVALID_VECTOR,  \
        .capture_b_ipl = (BSP_IRQ_DISABLED), .capture_b_irq = FSP_INVALID_VECTOR,  \
        .compare_match_value = { 0 }, .compare_match_status = 0,                   \
        .p_pwm_cfg = (pwm_ext),                                                    \
        .gtior_setting.gtior = 0U,                                                 \
    }

static const gpt_extended_cfg_t g_gpt_u_extend = AG_GPT_EXTEND(&g_gpt_u_pwm_extend);
static const gpt_extended_cfg_t g_gpt_v_extend = AG_GPT_EXTEND(&g_gpt_vw_pwm_extend);
static const gpt_extended_cfg_t g_gpt_w_extend = AG_GPT_EXTEND(&g_gpt_vw_pwm_extend);

#define AG_GPT_TIMER_CFG(ch, ext)                                 \
    {                                                             \
        .mode              = TIMER_MODE_TRIANGLE_WAVE_SYMMETRIC_PWM, \
        .period_counts     = AG_PWM_PERIOD_COUNTS,                \
        .duty_cycle_counts = AG_PWM_PERIOD_COUNTS / 2U,           \
        .source_div        = TIMER_SOURCE_DIV_1,                  \
        .channel           = (ch),                                \
        .p_callback        = NULL,                                \
        .p_context         = NULL,                                \
        .p_extend          = (ext),                               \
        .cycle_end_ipl     = (BSP_IRQ_DISABLED),                  \
        .cycle_end_irq     = FSP_INVALID_VECTOR,                  \
    }

gpt_instance_ctrl_t g_gpt_u_ctrl;
const timer_cfg_t   g_gpt_u_cfg = AG_GPT_TIMER_CFG(1, &g_gpt_u_extend);
const timer_instance_t g_gpt_u = { .p_ctrl = &g_gpt_u_ctrl, .p_cfg = &g_gpt_u_cfg, .p_api = &g_timer_on_gpt };

gpt_instance_ctrl_t g_gpt_v_ctrl;
const timer_cfg_t   g_gpt_v_cfg = AG_GPT_TIMER_CFG(2, &g_gpt_v_extend);
const timer_instance_t g_gpt_v = { .p_ctrl = &g_gpt_v_ctrl, .p_cfg = &g_gpt_v_cfg, .p_api = &g_timer_on_gpt };

gpt_instance_ctrl_t g_gpt_w_ctrl;
const timer_cfg_t   g_gpt_w_cfg = AG_GPT_TIMER_CFG(4, &g_gpt_w_extend);
const timer_instance_t g_gpt_w = { .p_ctrl = &g_gpt_w_ctrl, .p_cfg = &g_gpt_w_cfg, .p_api = &g_timer_on_gpt };

gpt_three_phase_instance_ctrl_t g_three_phase_ctrl;
const three_phase_cfg_t g_three_phase_cfg =
{
    .buffer_mode      = THREE_PHASE_BUFFER_MODE_SINGLE,
    .p_timer_instance = { &g_gpt_u, &g_gpt_v, &g_gpt_w },
    .callback_ch      = THREE_PHASE_CHANNEL_U,
    .channel_mask     = (1U << 1) | (1U << 2) | (1U << 4),
    .p_context        = NULL,
    .p_extend         = NULL,
};
const three_phase_instance_t g_three_phase =
{
    .p_ctrl = &g_three_phase_ctrl, .p_cfg = &g_three_phase_cfg, .p_api = &g_gpt_three_phase_on_gpt_three_phase
};

/* ------------------------------------------------------------------------------------------------ ADC0 */

static const adc_extended_cfg_t g_adc0_cfg_extend =
{
    .add_average_count   = ADC_ADD_OFF,
    .clearing            = ADC_CLEAR_AFTER_READ_OFF,
    /* The RA6T3 ADC has no direct GTADTRA input (TRSA 0x11..0x1C are RA6T1 codes and never fire here, verified on
     * the board 2026-11-22): the GPT1 A/D start request A reaches the converter through the ELC link below. */
    .trigger             = ADC_START_SOURCE_ELC_AD0,
    .trigger_group_b     = ADC_START_SOURCE_DISABLED,
    .double_trigger_mode = ADC_DOUBLE_TRIGGER_DISABLED,
    .adc_vref_control    = ADC_VREF_CONTROL_VREFH,
    .enable_adbuf        = 0,
    .window_a_irq        = FSP_INVALID_VECTOR,
    .window_a_ipl        = (BSP_IRQ_DISABLED),
    .window_b_irq        = FSP_INVALID_VECTOR,
    .window_b_ipl        = (BSP_IRQ_DISABLED),
};

adc_instance_ctrl_t g_adc0_ctrl;
const adc_cfg_t g_adc0_cfg =
{
    .unit           = 0,
    .mode           = ADC_MODE_SINGLE_SCAN,
    .resolution     = ADC_RESOLUTION_12_BIT,
    .alignment      = (adc_alignment_t) ADC_ALIGNMENT_RIGHT,
    .trigger        = ADC_TRIGGER_SYNC_ELC,
    .p_callback     = adc0_callback,
    .p_context      = NULL,
    .p_extend       = &g_adc0_cfg_extend,
    .scan_end_irq   = VECTOR_NUMBER_ADC0_SCAN_END,
    .scan_end_ipl   = (2),
    .scan_end_b_irq = FSP_INVALID_VECTOR,
    .scan_end_b_ipl = (BSP_IRQ_DISABLED),
    .scan_end_c_irq = FSP_INVALID_VECTOR,
    .scan_end_c_ipl = (BSP_IRQ_DISABLED),
};

const adc_channel_cfg_t g_adc0_channel_cfg =
{
    .scan_mask          = ADC_MASK_CHANNEL_0 | ADC_MASK_CHANNEL_1 | ADC_MASK_CHANNEL_2 | ADC_MASK_CHANNEL_4 | ADC_MASK_CHANNEL_5,
    .scan_mask_group_b  = 0,
    .priority_group_a   = ADC_GROUP_A_PRIORITY_OFF,
    .add_mask           = 0,
    .sample_hold_mask   = ADC_MASK_CHANNEL_0 | ADC_MASK_CHANNEL_1 | ADC_MASK_CHANNEL_2,  /* simultaneous shunts */
    .sample_hold_states = ADC_SAMPLE_STATE_HOLD_COUNT_DEFAULT,
    .p_window_cfg       = NULL,
};

const adc_instance_t g_adc0 = { .p_ctrl = &g_adc0_ctrl, .p_cfg = &g_adc0_cfg, .p_channel_cfg = &g_adc0_channel_cfg, .p_api = &g_adc_on_adc };

/* ------------------------------------------------------------------------------------------------ POEG0 */

poeg_instance_ctrl_t g_poeg0_ctrl;
const poeg_cfg_t g_poeg0_cfg =
{
    .trigger      = (poeg_trigger_t) (POEG_TRIGGER_PIN),       /* GTETRGA = driver nFAULT */
    .polarity     = POEG_GTETRG_POLARITY_ACTIVE_LOW,
    .noise_filter = POEG_GTETRG_NOISE_FILTER_CLK_SOURCE_DIV_32,
    .p_callback   = NULL,
    .p_context    = NULL,
    .unit         = 0,
    .channel      = 0,
    .irq          = FSP_INVALID_VECTOR,
    .ipl          = (BSP_IRQ_DISABLED),
};
const poeg_instance_t g_poeg0 = { .p_ctrl = &g_poeg0_ctrl, .p_cfg = &g_poeg0_cfg, .p_api = &g_poeg_on_poeg };

/* ------------------------------------------------------------------------------------------------ SCI0 UART */

baud_setting_t g_uart0_baud_setting;   /* filled at run time by R_SCI_UART_BaudCalculate() */

static const sci_uart_extended_cfg_t g_uart0_cfg_extend =
{
    .clock            = SCI_UART_CLOCK_INT,
    .rx_edge_start    = SCI_UART_START_BIT_FALLING_EDGE,
    .noise_cancel     = SCI_UART_NOISE_CANCELLATION_DISABLE,
    .rx_fifo_trigger  = SCI_UART_RX_FIFO_TRIGGER_MAX,
    .p_baud_setting   = &g_uart0_baud_setting,
    .flow_control     = SCI_UART_FLOW_CONTROL_RTS,
    .flow_control_pin = (bsp_io_port_pin_t) UINT16_MAX,
    .rs485_setting    = { .enable = SCI_UART_RS485_DISABLE, .polarity = SCI_UART_RS485_DE_POLARITY_HIGH, .de_control_pin = (bsp_io_port_pin_t) UINT16_MAX },
};

sci_uart_instance_ctrl_t g_uart0_ctrl;
const uart_cfg_t g_uart0_cfg =
{
    .channel       = 0,
    .data_bits     = UART_DATA_BITS_8,
    .parity        = UART_PARITY_OFF,
    .stop_bits     = UART_STOP_BITS_1,
    .p_callback    = uart0_callback,
    .p_context     = NULL,
    .p_extend      = &g_uart0_cfg_extend,
    .p_transfer_tx = NULL,
    .p_transfer_rx = NULL,
    .rxi_ipl       = (10),
    .txi_ipl       = (10),
    .tei_ipl       = (10),
    .eri_ipl       = (10),
    .rxi_irq       = VECTOR_NUMBER_SCI0_RXI,
    .txi_irq       = VECTOR_NUMBER_SCI0_TXI,
    .tei_irq       = VECTOR_NUMBER_SCI0_TEI,
    .eri_irq       = VECTOR_NUMBER_SCI0_ERI,
};
const uart_instance_t g_uart0 = { .p_ctrl = &g_uart0_ctrl, .p_cfg = &g_uart0_cfg, .p_api = &g_uart_on_sci };

/* ------------------------------------------------------------------------------------------------ AGT0 tick */

static const agt_extended_cfg_t g_agt_tick_extend =
{
    .count_source            = AGT_CLOCK_PCLKB,
    .agto                    = AGT_PIN_CFG_DISABLED,
    .agtoab_settings_b.agtoa = AGT_PIN_CFG_DISABLED,
    .agtoab_settings_b.agtob = AGT_PIN_CFG_DISABLED,
    .measurement_mode        = AGT_MEASURE_DISABLED,
    .agtio_filter            = AGT_AGTIO_FILTER_NONE,
    .enable_pin              = AGT_ENABLE_PIN_NOT_USED,
    .trigger_edge            = AGT_TRIGGER_EDGE_RISING,
    .counter_bit_width       = AGT_COUNTER_BIT_WIDTH_16,
};

agt_instance_ctrl_t g_agt_tick_ctrl;
const timer_cfg_t g_agt_tick_cfg =
{
    .mode              = TIMER_MODE_PERIODIC,
    .period_counts     = (uint32_t) (AG_PCLKB_HZ / AG_TICK_HZ),   /* 50000 counts = 1 ms */
    .duty_cycle_counts = 0,
    .source_div        = TIMER_SOURCE_DIV_1,
    .channel           = 0,
    .p_callback        = agt_tick_callback,
    .p_context         = NULL,
    .p_extend          = &g_agt_tick_extend,
    .cycle_end_ipl     = (6),
    .cycle_end_irq     = VECTOR_NUMBER_AGT0_INT,
};
const timer_instance_t g_agt_tick = { .p_ctrl = &g_agt_tick_ctrl, .p_cfg = &g_agt_tick_cfg, .p_api = &g_timer_on_agt };

/* ------------------------------------------------------------------------------------------------ ELC */

elc_instance_ctrl_t g_elc_ctrl;
/* GPT1 A/D start request A (GTADTRA compare match while counting up, just past the carrier trough) starts ADC0.
 * Every other link stays at ELC_EVENT_NONE (0). R_ELC_Enable() must follow R_ELC_Open(). */
const elc_cfg_t g_elc_cfg =
{
    .link     = { [ELC_PERIPHERAL_ADC0] = ELC_EVENT_GPT1_AD_TRIG_A },
    .p_extend = NULL,
};
const elc_instance_t g_elc = { .p_ctrl = &g_elc_ctrl, .p_cfg = &g_elc_cfg, .p_api = &g_elc_on_elc };

/* ------------------------------------------------------------------------------------------------ DAC */

static const dac_extended_cfg_t g_dac_extend =
{
    .enable_charge_pump       = 0,
    .data_format              = DAC_DATA_FORMAT_FLUSH_RIGHT,
    .output_amplifier_enabled = 0,
    .internal_output_enabled  = false,
    .ref_volt_sel             = DAC_VREF_AVCC0_AVSS0,
};
dac_instance_ctrl_t g_dac0_ctrl;
const dac_cfg_t g_dac0_cfg = { .channel = 0, .ad_da_synchronized = false, .p_extend = &g_dac_extend };
const dac_instance_t g_dac0 = { .p_ctrl = &g_dac0_ctrl, .p_cfg = &g_dac0_cfg, .p_api = &g_dac_on_dac };
dac_instance_ctrl_t g_dac1_ctrl;
const dac_cfg_t g_dac1_cfg = { .channel = 1, .ad_da_synchronized = false, .p_extend = &g_dac_extend };
const dac_instance_t g_dac1 = { .p_ctrl = &g_dac1_ctrl, .p_cfg = &g_dac1_cfg, .p_api = &g_dac_on_dac };

/* ------------------------------------------------------------------------------------------------ SW1 IRQ9 */

icu_instance_ctrl_t g_sw1_irq_ctrl;
const external_irq_cfg_t g_sw1_irq_cfg =
{
    .channel          = 9,
    .trigger          = EXTERNAL_IRQ_TRIG_FALLING,
    .filter_enable    = true,
    .clock_source_div = EXTERNAL_IRQ_CLOCK_SOURCE_DIV_64,
    .p_callback       = sw1_irq_callback,
    .p_context        = NULL,
    .p_extend         = NULL,
    .ipl              = (12),
    .irq              = VECTOR_NUMBER_ICU_IRQ9,
};
const external_irq_instance_t g_sw1_irq = { .p_ctrl = &g_sw1_irq_ctrl, .p_cfg = &g_sw1_irq_cfg, .p_api = &g_external_irq_on_icu };

void g_hal_init(void)
{
    g_common_init();
}
