/**
 * @file fault_manager.h
 * @brief Latching fault register shared by the motor and gripper layers. Raising a fault that is marked
 *        "kill" forces the power stage off through the HAL immediately (ISR safe).
 */
#ifndef AG_FAULT_MANAGER_H
#define AG_FAULT_MANAGER_H

#include "ag_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Faults that must switch the power stage off immediately when raised. */
#define AG_FAULT_KILL_MASK ( AG_FAULT_OVERCURRENT_SW | AG_FAULT_OVERCURRENT_HW | AG_FAULT_SHUNT_POWER | \
                             AG_FAULT_CURRENT_DURATION | AG_FAULT_OVERSPEED | AG_FAULT_DRIVER | AG_FAULT_VBUS | \
                             AG_FAULT_WATCHDOG | AG_FAULT_ADC_TIMEOUT | AG_FAULT_CONFIG )

void     Fault_Init(void);
/** Latch @p flags. Kill-class faults disable the power stage before returning. Returns the new register. */
uint32_t Fault_Raise(uint32_t flags);
uint32_t Fault_Get(void);
bool     Fault_Any(void);
/** Clear all latched faults. Returns false (nothing cleared) if a kill-class fault is still present at the HAL. */
bool     Fault_Clear(void);
/** Total number of faults raised since boot (for telemetry / engineering log). */
uint32_t Fault_Count(void);
/** Name of the lowest set bit in @p flags. */
const char *Fault_Name(uint32_t flags);

#ifdef __cplusplus
}
#endif

#endif /* AG_FAULT_MANAGER_H */
