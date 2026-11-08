/* Clock configuration for the FPB-RA6T3 (R7FA6T3BB3CFM), hand written to the FSP 6.6.0 BSP conventions.
 * Matches the Renesas quickstart project for this board: HOCO 20 MHz -> PLL /2 x20 = 200 MHz -> ICLK 200 MHz,
 * PCLKA 100 MHz, PCLKB 50 MHz, PCLKC 50 MHz, PCLKD 100 MHz (GPT/ADC clock), FCLK 50 MHz.
 * No main crystal is fitted on the FPB-RA6T3; a 32.768 kHz sub-clock is. */
#ifndef BSP_CLOCK_CFG_H_
#define BSP_CLOCK_CFG_H_

#define BSP_CFG_CLOCKS_SECURE           (0)
#define BSP_CFG_CLOCKS_OVERRIDE         (0)
#define BSP_CFG_XTAL_HZ                 (20000000)                        /* not populated: kept for completeness */
#define BSP_CFG_PLL_SOURCE              (BSP_CLOCKS_SOURCE_CLOCK_HOCO)
#define BSP_CFG_HOCO_FREQUENCY          (2)                               /* 20 MHz */
#define BSP_CFG_PLL_DIV                 (BSP_CLOCKS_PLL_DIV_2)
#define BSP_CFG_PLL_MUL                 BSP_CLOCKS_PLL_MUL(20U, 0U)       /* x20.0 -> 200 MHz */
#define BSP_CFG_CLOCK_SOURCE            (BSP_CLOCKS_SOURCE_CLOCK_PLL)
#define BSP_CFG_CLKOUT_SOURCE           (BSP_CLOCKS_CLOCK_DISABLED)
#define BSP_CFG_UCK_SOURCE              (BSP_CLOCKS_CLOCK_DISABLED)
#define BSP_CFG_CANFDCLK_SOURCE         (BSP_CLOCKS_CLOCK_DISABLED)
#define BSP_CFG_I3CCLK_SOURCE           (BSP_CLOCKS_CLOCK_DISABLED)
#define BSP_CFG_ICLK_DIV                (BSP_CLOCKS_SYS_CLOCK_DIV_1)      /* 200 MHz */
#define BSP_CFG_PCLKA_DIV               (BSP_CLOCKS_SYS_CLOCK_DIV_2)      /* 100 MHz */
#define BSP_CFG_PCLKB_DIV               (BSP_CLOCKS_SYS_CLOCK_DIV_4)      /*  50 MHz */
#define BSP_CFG_PCLKC_DIV               (BSP_CLOCKS_SYS_CLOCK_DIV_4)      /*  50 MHz */
#define BSP_CFG_PCLKD_DIV               (BSP_CLOCKS_SYS_CLOCK_DIV_2)      /* 100 MHz: GPT, ADC */
#define BSP_CFG_FCLK_DIV                (BSP_CLOCKS_SYS_CLOCK_DIV_4)      /*  50 MHz */
#define BSP_CFG_CLKOUT_DIV              (BSP_CLOCKS_SYS_CLOCK_DIV_1)
#define BSP_CFG_UCK_DIV                 (BSP_CLOCKS_USB_CLOCK_DIV_5)
#define BSP_CFG_CANFDCLK_DIV            (BSP_CLOCKS_CANFD_CLOCK_DIV_6)
#define BSP_CFG_I3CCLK_DIV              (BSP_CLOCKS_I3C_CLOCK_DIV_1)

/* Derived values used by the port (keep in sync with the dividers above). */
#define AG_PCLKD_HZ                     (100000000UL)
#define AG_PCLKB_HZ                     (50000000UL)
#define AG_ICLK_HZ                      (200000000UL)

#endif /* BSP_CLOCK_CFG_H_ */
