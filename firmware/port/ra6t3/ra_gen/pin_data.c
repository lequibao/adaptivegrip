/* AdaptiveGrip FPB-RA6T3 pin configuration table (hand written to the FSP r_ioport conventions). */
#include "bsp_api.h"
#include "r_ioport.h"
#include "bsp_pin_cfg.h"

/* Every GTIOCnA/B output used here (channels 1, 2 and 4) is in the GPT1 pin function group (PSEL 3); only
 * GTETRGA on P105 is in the GPT0 group (PSEL 2). Checked against the FSP pin mapping (PinCfgR7FA6T3xxxxFM.xml)
 * after P205 was found dead on the bench with the GPT0 group, 2026-11-22. */
static const ioport_pin_cfg_t g_bsp_pin_cfg_data[] =
{
    /* analog */
    { .pin = AG_PIN_ADC_IU_IA, .pin_cfg = IOPORT_CFG_ANALOG_ENABLE },
    { .pin = AG_PIN_ADC_IV_IB, .pin_cfg = IOPORT_CFG_ANALOG_ENABLE },
    { .pin = AG_PIN_ADC_IW,    .pin_cfg = IOPORT_CFG_ANALOG_ENABLE },
    { .pin = AG_PIN_ADC_VBUS,  .pin_cfg = IOPORT_CFG_ANALOG_ENABLE },
    { .pin = AG_PIN_ADC_AUX,   .pin_cfg = IOPORT_CFG_ANALOG_ENABLE },
    { .pin = AG_PIN_DAC0,      .pin_cfg = IOPORT_CFG_ANALOG_ENABLE },
    { .pin = AG_PIN_DAC1,      .pin_cfg = IOPORT_CFG_ANALOG_ENABLE },

    /* PWM outputs. The driver has one PWM input per phase and its own dead time (DRV8316 in 3x mode), so only
     * the three high-side signals leave the MCU: the low-side pins stay unconfigured (Hi-Z). The timers still
     * run in complementary mode; the dead time only shifts the unused low-side edges. */
    { .pin = AG_PIN_PWM_UH_A1, .pin_cfg = IOPORT_CFG_PERIPHERAL_PIN | IOPORT_PERIPHERAL_GPT1 | IOPORT_CFG_DRIVE_HIGH },
    { .pin = AG_PIN_PWM_VH_B1, .pin_cfg = IOPORT_CFG_PERIPHERAL_PIN | IOPORT_PERIPHERAL_GPT1 | IOPORT_CFG_DRIVE_HIGH },
    { .pin = AG_PIN_PWM_WH,    .pin_cfg = IOPORT_CFG_PERIPHERAL_PIN | IOPORT_PERIPHERAL_GPT1 | IOPORT_CFG_DRIVE_HIGH },

    /* power stage control */
    { .pin = AG_PIN_DRV_ENABLE, .pin_cfg = IOPORT_CFG_PORT_DIRECTION_OUTPUT | IOPORT_CFG_PORT_OUTPUT_LOW },
    { .pin = AG_PIN_DRV_NFAULT, .pin_cfg = IOPORT_CFG_PERIPHERAL_PIN | IOPORT_PERIPHERAL_GPT0 | IOPORT_CFG_PULLUP_ENABLE }, /* GTETRGA */

#if defined(AG_ENCODER_QUAD_CPR)
    /* Incremental reference encoder: A on P101 (GTIOC5A), B on P100 (GTIOC5B), counted by GPT5. The encoder
     * drives both lines push-pull, so no pull-ups. */
    { .pin = BSP_IO_PORT_01_PIN_01, .pin_cfg = IOPORT_CFG_PERIPHERAL_PIN | IOPORT_PERIPHERAL_GPT1 },
    { .pin = BSP_IO_PORT_01_PIN_00, .pin_cfg = IOPORT_CFG_PERIPHERAL_PIN | IOPORT_PERIPHERAL_GPT1 },
#endif

    /* board */
    { .pin = AG_PIN_LED1,      .pin_cfg = IOPORT_CFG_PORT_DIRECTION_OUTPUT | IOPORT_CFG_PORT_OUTPUT_LOW },
    { .pin = AG_PIN_LED2,      .pin_cfg = IOPORT_CFG_PORT_DIRECTION_OUTPUT | IOPORT_CFG_PORT_OUTPUT_LOW },
    { .pin = AG_PIN_SW1,       .pin_cfg = IOPORT_CFG_PORT_DIRECTION_INPUT | IOPORT_CFG_IRQ_ENABLE },

    /* debug port */
    { .pin = BSP_IO_PORT_01_PIN_08, .pin_cfg = IOPORT_CFG_PERIPHERAL_PIN | IOPORT_PERIPHERAL_DEBUG | IOPORT_CFG_DRIVE_HIGH }, /* SWDIO */
    { .pin = BSP_IO_PORT_03_PIN_00, .pin_cfg = IOPORT_CFG_PERIPHERAL_PIN | IOPORT_PERIPHERAL_DEBUG | IOPORT_CFG_DRIVE_HIGH }, /* SWCLK */
};

const ioport_cfg_t g_bsp_pin_cfg =
{
    .number_of_pins = sizeof(g_bsp_pin_cfg_data) / sizeof(g_bsp_pin_cfg_data[0]),
    .p_pin_cfg_data = &g_bsp_pin_cfg_data[0],
    .p_extend       = NULL,
};
