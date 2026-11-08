/* AdaptiveGrip FPB-RA6T3: interrupt vector table (hand written to the RASC conventions). */
#include "bsp_api.h"

/* Do not build these data structures if no interrupts are being allocated by the user. */
#if VECTOR_DATA_IRQ_COUNT > 0
BSP_DONT_REMOVE const fsp_vector_t g_vector_table[BSP_ICU_VECTOR_MAX_ENTRIES] BSP_PLACE_IN_SECTION(BSP_SECTION_APPLICATION_VECTORS) =
{
    [0] = adc_scan_end_isr,  /* ADC0 SCAN END (End of A/D scanning operation) */
    [1] = sci_uart_rxi_isr,  /* SCI0 RXI (Receive data full) */
    [2] = sci_uart_txi_isr,  /* SCI0 TXI (Transmit data empty) */
    [3] = sci_uart_tei_isr,  /* SCI0 TEI (Transmit end) */
    [4] = sci_uart_eri_isr,  /* SCI0 ERI (Receive error) */
    [5] = agt_int_isr,       /* AGT0 INT (AGT interrupt) */
    [6] = poeg_event_isr,    /* POEG0 EVENT (Port Output disable 0 interrupt) */
    [7] = r_icu_isr,         /* ICU IRQ9 (External pin interrupt 9) */
};
#if BSP_FEATURE_ICU_HAS_IELSR
const bsp_interrupt_event_t g_interrupt_event_link_select[BSP_ICU_VECTOR_MAX_ENTRIES] =
{
    [0] = BSP_PRV_VECT_ENUM(EVENT_ADC0_SCAN_END, GROUP0),
    [1] = BSP_PRV_VECT_ENUM(EVENT_SCI0_RXI, GROUP1),
    [2] = BSP_PRV_VECT_ENUM(EVENT_SCI0_TXI, GROUP2),
    [3] = BSP_PRV_VECT_ENUM(EVENT_SCI0_TEI, GROUP3),
    [4] = BSP_PRV_VECT_ENUM(EVENT_SCI0_ERI, GROUP4),
    [5] = BSP_PRV_VECT_ENUM(EVENT_AGT0_INT, GROUP5),
    [6] = BSP_PRV_VECT_ENUM(EVENT_POEG0_EVENT, GROUP6),
    [7] = BSP_PRV_VECT_ENUM(EVENT_ICU_IRQ9, GROUP7),
};
#endif
#endif
