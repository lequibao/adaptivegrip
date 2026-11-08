/* AdaptiveGrip FPB-RA6T3: FSP module instances (hand written to the RASC conventions). */
#ifndef HAL_DATA_H_
#define HAL_DATA_H_

#include <stdint.h>
#include "bsp_api.h"
#include "common_data.h"
#include "r_gpt.h"
#include "r_timer_api.h"
#include "r_gpt_three_phase.h"
#include "r_three_phase_api.h"
#include "r_adc.h"
#include "r_adc_api.h"
#include "r_poeg.h"
#include "r_poeg_api.h"
#include "r_sci_uart.h"
#include "r_uart_api.h"
#include "r_agt.h"
#include "r_elc.h"
#include "r_elc_api.h"
#include "r_dac.h"
#include "r_dac_api.h"
#include "r_icu.h"
#include "r_external_irq_api.h"

FSP_HEADER

/* Carrier: PCLKD 100 MHz, triangle wave -> period_counts is half a period. 20 kHz -> 2500 counts. */
#ifndef AG_PWM_FREQUENCY_HZ
#define AG_PWM_FREQUENCY_HZ      (20000U)
#endif
#define AG_PWM_PERIOD_COUNTS     (AG_PCLKD_HZ / (2U * AG_PWM_FREQUENCY_HZ))
#ifndef AG_DEAD_TIME_NS
#define AG_DEAD_TIME_NS          (500U)
#endif
#define AG_DEAD_TIME_COUNTS      ((AG_DEAD_TIME_NS * (AG_PCLKD_HZ / 1000000U)) / 1000U)
#define AG_TICK_HZ               (1000U)

/* PWM timers: U = GPT1 (stepper bridge A), V = GPT2 (stepper bridge B), W = GPT4 (BLDC only) */
extern gpt_instance_ctrl_t  g_gpt_u_ctrl;
extern const timer_cfg_t    g_gpt_u_cfg;
extern const timer_instance_t g_gpt_u;
extern gpt_instance_ctrl_t  g_gpt_v_ctrl;
extern const timer_cfg_t    g_gpt_v_cfg;
extern const timer_instance_t g_gpt_v;
extern gpt_instance_ctrl_t  g_gpt_w_ctrl;
extern const timer_cfg_t    g_gpt_w_cfg;
extern const timer_instance_t g_gpt_w;
extern gpt_three_phase_instance_ctrl_t g_three_phase_ctrl;
extern const three_phase_cfg_t         g_three_phase_cfg;
extern const three_phase_instance_t    g_three_phase;

/* Current / bus voltage acquisition */
extern adc_instance_ctrl_t     g_adc0_ctrl;
extern const adc_cfg_t         g_adc0_cfg;
extern const adc_channel_cfg_t g_adc0_channel_cfg;
extern const adc_instance_t    g_adc0;
void adc0_callback(adc_callback_args_t *p_args);

/* Output enable / emergency stop */
extern poeg_instance_ctrl_t g_poeg0_ctrl;
extern const poeg_cfg_t     g_poeg0_cfg;
extern const poeg_instance_t g_poeg0;

/* Telemetry / command UART (SCI0) */
extern sci_uart_instance_ctrl_t g_uart0_ctrl;
extern const uart_cfg_t         g_uart0_cfg;
extern baud_setting_t           g_uart0_baud_setting;
extern const uart_instance_t    g_uart0;
void uart0_callback(uart_callback_args_t *p_args);

/* 1 kHz tick */
extern agt_instance_ctrl_t  g_agt_tick_ctrl;
extern const timer_cfg_t    g_agt_tick_cfg;
extern const timer_instance_t g_agt_tick;
void agt_tick_callback(timer_callback_args_t *p_args);

/* Event link controller (opened for completeness, no links needed: the GPT A/D start request is wired directly) */
extern elc_instance_ctrl_t g_elc_ctrl;
extern const elc_cfg_t     g_elc_cfg;
extern const elc_instance_t g_elc;

/* Debug DACs */
extern dac_instance_ctrl_t g_dac0_ctrl;
extern const dac_cfg_t     g_dac0_cfg;
extern const dac_instance_t g_dac0;
extern dac_instance_ctrl_t g_dac1_ctrl;
extern const dac_cfg_t     g_dac1_cfg;
extern const dac_instance_t g_dac1;

/* User switch */
extern icu_instance_ctrl_t         g_sw1_irq_ctrl;
extern const external_irq_cfg_t    g_sw1_irq_cfg;
extern const external_irq_instance_t g_sw1_irq;
void sw1_irq_callback(external_irq_callback_args_t *p_args);

void hal_entry(void);
void g_hal_init(void);

FSP_FOOTER

#endif /* HAL_DATA_H_ */
