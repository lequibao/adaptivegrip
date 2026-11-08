/**
 * @file fault_manager.c
 * @brief See fault_manager.h.
 */
#include "system/fault_manager.h"
#include "hal/ag_hal.h"

static volatile uint32_t s_faults;
static volatile uint32_t s_count;

void Fault_Init(void)
{
    s_faults = 0u;
    s_count  = 0u;
}

uint32_t Fault_Raise(uint32_t flags)
{
    if (flags == 0u)
    {
        return s_faults;
    }
    if ((flags & AG_FAULT_KILL_MASK) != 0u)
    {
        AG_HAL_PwmKill();
    }
    uint32_t key = AG_HAL_EnterCritical();
    uint32_t new_bits = flags & ~s_faults;
    s_faults |= flags;
    if (new_bits != 0u)
    {
        s_count++;
    }
    uint32_t result = s_faults;
    AG_HAL_ExitCritical(key);
    return result;
}

uint32_t Fault_Get(void)
{
    return s_faults;
}

bool Fault_Any(void)
{
    return s_faults != 0u;
}

bool Fault_Clear(void)
{
    if (AG_HAL_DriverFault())
    {
        return false; /* the external driver still reports a fault */
    }
    AG_HAL_ClearHwTrip();
    uint32_t key = AG_HAL_EnterCritical();
    s_faults = 0u;
    AG_HAL_ExitCritical(key);
    return true;
}

uint32_t Fault_Count(void)
{
    return s_count;
}

const char *Fault_Name(uint32_t flags)
{
    if (flags & AG_FAULT_OVERCURRENT_SW)   return "overcurrent_sw";
    if (flags & AG_FAULT_OVERCURRENT_HW)   return "overcurrent_hw";
    if (flags & AG_FAULT_SHUNT_POWER)      return "shunt_power";
    if (flags & AG_FAULT_CURRENT_DURATION) return "current_duration";
    if (flags & AG_FAULT_OVERDUTY)         return "overduty";
    if (flags & AG_FAULT_OVERSPEED)        return "overspeed";
    if (flags & AG_FAULT_FINGER_LIMIT)     return "finger_limit";
    if (flags & AG_FAULT_GRIP_TIMEOUT)     return "grip_timeout";
    if (flags & AG_FAULT_DRIVER)           return "driver";
    if (flags & AG_FAULT_VBUS)             return "vbus";
    if (flags & AG_FAULT_LOSS_OF_SYNC)     return "loss_of_sync";
    if (flags & AG_FAULT_OBSERVER)         return "observer";
    if (flags & AG_FAULT_OFFSET_CAL)       return "offset_cal";
    if (flags & AG_FAULT_CONFIG)           return "config";
    if (flags & AG_FAULT_WATCHDOG)         return "watchdog";
    if (flags & AG_FAULT_ADC_TIMEOUT)      return "adc_timeout";
    return "none";
}
