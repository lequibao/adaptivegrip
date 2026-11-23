/**
 * @file hal_host.h
 * @brief Host implementation of ag_hal.h driving the simulated plant (sim_motor.c). Test helpers included.
 */
#ifndef AG_HAL_HOST_H
#define AG_HAL_HOST_H

#include "hal/ag_hal.h"
#include "sim_motor.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Attach the plant model before AG_HAL_Init() (the application calls Init). */
void HostHal_AttachSim(sim_motor_t *sim);
/** Reference encoder on the simulated shaft: fitted or not, and its counting direction (+1 / -1). */
void HostHal_SetRefAngle(bool fitted, float direction);
/** Set the microsecond clock (to test what happens when it wraps at 2^32). */
void HostHal_SetTimeUs(uint32_t time_us);
/** User button level seen by the application. */
void HostHal_SetButton(bool pressed);
/** State of a board LED as the application last set it. */
bool HostHal_Led(uint8_t index);
/** Run N PWM periods: plant step -> ADC frame -> current ISR (per divider) -> tick ISR (per tick period). */
void HostHal_RunPeriods(uint32_t periods);
/** Run for a number of simulated milliseconds. */
void HostHal_RunMs(uint32_t ms);
/** Inject bytes into the UART receive path (commands). */
void HostHal_InjectRx(const char *text);
/** Drain the UART transmit buffer into @p out (returns bytes copied). */
size_t HostHal_ReadTx(char *out, size_t cap);
/** Test controls. */
void HostHal_SetDriverFault(bool fault);
bool HostHal_Killed(void);
bool HostHal_OutputsEnabled(void);
const float *HostHal_Duties(uint8_t *count);
void HostHal_SetHwOvercurrent(bool trip);
uint32_t HostHal_IsrCount(void);

#ifdef __cplusplus
}
#endif

#endif /* AG_HAL_HOST_H */
