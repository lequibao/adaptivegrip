/* AdaptiveGrip FPB-RA6T3 pin assignment (hand written; see docs/hardware.md for the wiring table). */
#ifndef BSP_PIN_CFG_H_
#define BSP_PIN_CFG_H_

#include "r_ioport.h"

/* Analog: current shunts into the PGA-capable channels (Arduino A0..A2), PGA ground reference on A4 */
#define AG_PIN_ADC_IU_IA        (BSP_IO_PORT_00_PIN_00)   /* AN000: BLDC U shunt / stepper phase A shunt (A0) */
#define AG_PIN_ADC_IV_IB        (BSP_IO_PORT_00_PIN_01)   /* AN001: BLDC V shunt / stepper phase B shunt (A1) */
#define AG_PIN_ADC_IW           (BSP_IO_PORT_00_PIN_02)   /* AN002: BLDC W shunt (A2) */
#define AG_PIN_PGAVSS           (BSP_IO_PORT_00_PIN_03)   /* PGAVSS000: shunt ground (Kelvin) (A4) */
#define AG_PIN_ADC_VBUS         (BSP_IO_PORT_00_PIN_04)   /* AN004: bus voltage divider (A3) */
#define AG_PIN_ADC_AUX          (BSP_IO_PORT_00_PIN_05)   /* AN005: spare analog (Pmod1-8) */

/* PWM: GPT1 (U / bridge A), GPT2 (V / bridge B), GPT4 (W, BLDC only) */
#define AG_PIN_PWM_UH_A1        (BSP_IO_PORT_04_PIN_09)   /* GTIOC1A  (D5)  */
#define AG_PIN_PWM_UL_A2        (BSP_IO_PORT_04_PIN_08)   /* GTIOC1B  (D3)  */
#define AG_PIN_PWM_VH_B1        (BSP_IO_PORT_01_PIN_13)   /* GTIOC2A  (D6)  */
#define AG_PIN_PWM_VL_B2        (BSP_IO_PORT_01_PIN_02)   /* GTIOC2B  (Pmod2-4) */
#define AG_PIN_PWM_WH           (BSP_IO_PORT_02_PIN_05)   /* GTIOC4A  (Pmod2-7) */
#define AG_PIN_PWM_WL           (BSP_IO_PORT_03_PIN_01)   /* GTIOC4B  (D10) */

/* Power stage control */
#define AG_PIN_DRV_ENABLE       (BSP_IO_PORT_05_PIN_00)   /* D4: gate driver enable (active high) */
#define AG_PIN_DRV_NFAULT       (BSP_IO_PORT_01_PIN_05)   /* D2: GTETRGA -> POEG0 (active low) */

/* Debug UART (SCI0 on Arduino D0/D1; the FPB-RA6T3 debugger has no virtual COM port) */
#define AG_PIN_UART_RX          (BSP_IO_PORT_04_PIN_10)   /* RXD0 (D0) */
#define AG_PIN_UART_TX          (BSP_IO_PORT_04_PIN_11)   /* TXD0 (D1) */

/* Board */
#define AG_PIN_LED1             (BSP_IO_PORT_02_PIN_07)
#define AG_PIN_LED2             (BSP_IO_PORT_02_PIN_06)
#define AG_PIN_SW1              (BSP_IO_PORT_03_PIN_04)   /* IRQ9 */
#define AG_PIN_DAC0             (BSP_IO_PORT_00_PIN_14)   /* DA0 (Pmod2-10) debug */
#define AG_PIN_DAC1             (BSP_IO_PORT_00_PIN_15)   /* DA1 (Pmod2-9)  debug */

extern const ioport_cfg_t g_bsp_pin_cfg;

#endif /* BSP_PIN_CFG_H_ */
