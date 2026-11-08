/* AdaptiveGrip FPB-RA6T3: interrupt vector allocation (hand written to the RASC conventions). */
#ifndef VECTOR_DATA_H
#define VECTOR_DATA_H

#ifdef __cplusplus
extern "C" {
#endif

/* Number of interrupts allocated */
#ifndef VECTOR_DATA_IRQ_COUNT
#define VECTOR_DATA_IRQ_COUNT    (8)
#endif

/* ISR prototypes */
void adc_scan_end_isr(void);
void sci_uart_rxi_isr(void);
void sci_uart_txi_isr(void);
void sci_uart_tei_isr(void);
void sci_uart_eri_isr(void);
void agt_int_isr(void);
void poeg_event_isr(void);
void r_icu_isr(void);

/* Vector table allocations */
#define VECTOR_NUMBER_ADC0_SCAN_END ((IRQn_Type) 0) /* ADC0 SCAN END (End of A/D scanning operation) */
#define ADC0_SCAN_END_IRQn          ((IRQn_Type) 0)
#define VECTOR_NUMBER_SCI0_RXI      ((IRQn_Type) 1) /* SCI0 RXI (Receive data full) */
#define SCI0_RXI_IRQn               ((IRQn_Type) 1)
#define VECTOR_NUMBER_SCI0_TXI      ((IRQn_Type) 2) /* SCI0 TXI (Transmit data empty) */
#define SCI0_TXI_IRQn               ((IRQn_Type) 2)
#define VECTOR_NUMBER_SCI0_TEI      ((IRQn_Type) 3) /* SCI0 TEI (Transmit end) */
#define SCI0_TEI_IRQn               ((IRQn_Type) 3)
#define VECTOR_NUMBER_SCI0_ERI      ((IRQn_Type) 4) /* SCI0 ERI (Receive error) */
#define SCI0_ERI_IRQn               ((IRQn_Type) 4)
#define VECTOR_NUMBER_AGT0_INT      ((IRQn_Type) 5) /* AGT0 INT (AGT interrupt) */
#define AGT0_INT_IRQn               ((IRQn_Type) 5)
#define VECTOR_NUMBER_POEG0_EVENT   ((IRQn_Type) 6) /* POEG0 EVENT (Port Output disable 0 interrupt) */
#define POEG0_EVENT_IRQn            ((IRQn_Type) 6)
#define VECTOR_NUMBER_ICU_IRQ9      ((IRQn_Type) 7) /* ICU IRQ9 (External pin interrupt 9) */
#define ICU_IRQ9_IRQn               ((IRQn_Type) 7)

#ifdef __cplusplus
}
#endif

#endif /* VECTOR_DATA_H */
