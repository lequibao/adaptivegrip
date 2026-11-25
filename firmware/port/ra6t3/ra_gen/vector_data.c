/* AdaptiveGrip FPB-RA6T3: interrupt vector table (hand written to the RASC conventions). */
#include "bsp_api.h"

/* Do not build these data structures if no interrupts are being allocated by the user. */
#if VECTOR_DATA_IRQ_COUNT > 0
BSP_DONT_REMOVE const fsp_vector_t g_vector_table[BSP_ICU_VECTOR_MAX_ENTRIES] BSP_PLACE_IN_SECTION(BSP_SECTION_APPLICATION_VECTORS) =
{
    [0] = adc_scan_end_isr,  /* ADC0 SCAN END (End of A/D scanning operation) */
    [1] = agt_int_isr,       /* AGT0 INT (AGT interrupt) */
    [2] = poeg_event_isr,    /* POEG0 EVENT (Port Output disable 0 interrupt) */
    [3] = r_icu_isr,         /* ICU IRQ9 (External pin interrupt 9) */
};
#if BSP_FEATURE_ICU_HAS_IELSR
const bsp_interrupt_event_t g_interrupt_event_link_select[BSP_ICU_VECTOR_MAX_ENTRIES] =
{
    [0] = BSP_PRV_VECT_ENUM(EVENT_ADC0_SCAN_END, GROUP0),
    [1] = BSP_PRV_VECT_ENUM(EVENT_AGT0_INT, GROUP1),
    [2] = BSP_PRV_VECT_ENUM(EVENT_POEG0_EVENT, GROUP2),
    [3] = BSP_PRV_VECT_ENUM(EVENT_ICU_IRQ9, GROUP3),
};
#endif
#endif
