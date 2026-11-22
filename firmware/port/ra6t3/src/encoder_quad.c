/**
 * @file encoder_quad.c
 * @brief See encoder_quad.h.
 */
#include "hal_data.h"
#include "encoder_quad.h"

/* Phase counting, four counts per line: every edge of A and of B counts, direction from the other input. */
#define QUAD_UP    ((gpt_source_t) (GPT_SOURCE_GTIOCA_RISING_WHILE_GTIOCB_LOW   | GPT_SOURCE_GTIOCA_FALLING_WHILE_GTIOCB_HIGH | \
                                    GPT_SOURCE_GTIOCB_RISING_WHILE_GTIOCA_HIGH  | GPT_SOURCE_GTIOCB_FALLING_WHILE_GTIOCA_LOW))
#define QUAD_DOWN  ((gpt_source_t) (GPT_SOURCE_GTIOCA_RISING_WHILE_GTIOCB_HIGH  | GPT_SOURCE_GTIOCA_FALLING_WHILE_GTIOCB_LOW  | \
                                    GPT_SOURCE_GTIOCB_RISING_WHILE_GTIOCA_LOW   | GPT_SOURCE_GTIOCB_FALLING_WHILE_GTIOCA_HIGH))

static const gpt_extended_cfg_t s_extend =
{
    .gtioca = { .output_enabled = false, .stop_level = GPT_PIN_LEVEL_LOW },
    .gtiocb = { .output_enabled = false, .stop_level = GPT_PIN_LEVEL_LOW },
    .start_source      = (gpt_source_t) (GPT_SOURCE_NONE),
    .stop_source       = (gpt_source_t) (GPT_SOURCE_NONE),
    .clear_source      = (gpt_source_t) (GPT_SOURCE_NONE),
    .count_up_source   = QUAD_UP,
    .count_down_source = QUAD_DOWN,
    .capture_a_source  = (gpt_source_t) (GPT_SOURCE_NONE),
    .capture_b_source  = (gpt_source_t) (GPT_SOURCE_NONE),
    .capture_filter_gtioca = GPT_CAPTURE_FILTER_PCLKD_DIV_1,     /* 3 samples at 100 MHz: rejects sub-30 ns spikes */
    .capture_filter_gtiocb = GPT_CAPTURE_FILTER_PCLKD_DIV_1,
    .capture_a_ipl = (BSP_IRQ_DISABLED), .capture_a_irq = FSP_INVALID_VECTOR,
    .capture_b_ipl = (BSP_IRQ_DISABLED), .capture_b_irq = FSP_INVALID_VECTOR,
    .compare_match_value = { 0 }, .compare_match_status = 0,
    .p_pwm_cfg = NULL,
    .gtior_setting.gtior = 0U,
};

static const timer_cfg_t s_cfg =
{
    .mode              = TIMER_MODE_PERIODIC,
    .period_counts     = 0x10000U,                 /* free-running 16-bit counter */
    .duty_cycle_counts = 0U,
    .source_div        = TIMER_SOURCE_DIV_1,
    .channel           = 5,
    .p_callback        = NULL,
    .p_context         = NULL,
    .p_extend          = &s_extend,
    .cycle_end_ipl     = (BSP_IRQ_DISABLED),
    .cycle_end_irq     = FSP_INVALID_VECTOR,
};

static gpt_instance_ctrl_t s_ctrl;
static uint16_t s_last;
static int32_t  s_count;
static bool     s_open;

void EncoderQuad_Init(void)
{
    s_open  = (FSP_SUCCESS == R_GPT_Open(&s_ctrl, &s_cfg)) && (FSP_SUCCESS == R_GPT_Start(&s_ctrl));
    s_last  = (uint16_t) R_GPT5->GTCNT;
    s_count = 0;
}

int32_t EncoderQuad_Count(void)
{
    uint16_t now = (uint16_t) R_GPT5->GTCNT;
    s_count += (int16_t) (uint16_t) (now - s_last);     /* modulo-65536 difference, valid up to half a wrap */
    s_last   = now;
    return s_count;
}

uint8_t EncoderQuad_Levels(void)
{
    return (uint8_t) (((R_PORT1->PIDR >> 1) & 1u) | (((R_PORT1->PIDR >> 0) & 1u) << 1));
}

static size_t Put(char *buf, size_t cap, size_t len, const char *text)
{
    while ((*text != 0) && (len + 1u < cap))
    {
        buf[len++] = *text++;
    }
    buf[len] = 0;
    return len;
}

static size_t PutInt(char *buf, size_t cap, size_t len, int32_t value)
{
    char text[12];
    uint8_t n = 0u;
    uint32_t mag = (value < 0) ? (uint32_t) (-(int64_t) value) : (uint32_t) value;
    do { text[n++] = (char) ('0' + (mag % 10u)); mag /= 10u; } while ((mag != 0u) && (n < 11u));
    if ((value < 0) && (len + 1u < cap)) { buf[len++] = '-'; }
    while ((n > 0u) && (len + 1u < cap)) { buf[len++] = text[--n]; }
    buf[len] = 0;
    return len;
}

size_t EncoderQuad_Diag(char *buf, size_t cap, uint32_t counts_per_rev)
{
    size_t len = 0u;
    if (cap == 0u) { return 0u; }
    buf[0] = 0;
    uint8_t levels = EncoderQuad_Levels();
    len = Put(buf, cap, len, s_open ? "quadrature on GPT5 (A=P101 B=P100): count=" : "quadrature timer NOT open: count=");
    len = PutInt(buf, cap, len, EncoderQuad_Count());
    len = Put(buf, cap, len, " A=");
    len = PutInt(buf, cap, len, levels & 1u);
    len = Put(buf, cap, len, " B=");
    len = PutInt(buf, cap, len, (levels >> 1) & 1u);
    len = Put(buf, cap, len, " counts_per_rev=");
    len = PutInt(buf, cap, len, (int32_t) counts_per_rev);
    return len;
}
