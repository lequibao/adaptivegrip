/**
 * @file hal_entry.c
 * @brief FSP entry point for the FPB-RA6T3 port: initialises the AdaptiveGrip application and runs its loop.
 *
 * main() (ra_gen/main.c) opens the pins and calls hal_entry(). Everything hardware specific that the portable
 * core needs is implemented in hal_ra6t3.c behind the ag_hal.h contract.
 */
#include "hal_data.h"
#include "app.h"

FSP_CPP_HEADER
void R_BSP_WarmStart(bsp_warm_start_event_t event);
FSP_CPP_FOOTER

void hal_entry(void)
{
    App_Init();
    for (;;)
    {
        App_Step();
    }
}

/**
 * Called by the BSP at several points during start-up. Pins are configured once the C runtime is up.
 */
void R_BSP_WarmStart(bsp_warm_start_event_t event)
{
    if (BSP_WARM_START_RESET == event)
    {
#if BSP_FEATURE_FLASH_LP_VERSION != 0
        /* Enable reading from data flash (tDSTOP is covered by the rest of the start-up). */
        R_FACI_LP->DFLCTL = 1U;
#endif
    }

    if (BSP_WARM_START_POST_C == event)
    {
        R_IOPORT_Open(&g_ioport_ctrl, &g_bsp_pin_cfg);
    }
}
