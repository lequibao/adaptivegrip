/**
 * @file ag_hal.h
 * @brief Hardware abstraction contract between the portable AdaptiveGrip core and a board port.
 *
 * Two ports exist:
 *   - firmware/port/ra6t3 : Renesas FPB-RA6T3 using FSP (GPT three-phase PWM, ADC12 with sample-and-hold,
 *                           POEG, SCI UART, AGT tick).
 *   - firmware/port/host  : simulation of the power stage and motor for unit/integration tests on a PC.
 *
 * Timing model
 * ------------
 * The PWM carrier is centre aligned. At every carrier trough (all low-side switches conducting) the port
 * triggers an ADC scan of the shunt channels and the bus voltage. When the scan completes the port calls the
 * registered ag_hal_current_isr_t with the raw frame. The core runs the current loop inside that callback and
 * writes new duties with AG_HAL_PwmSetDuties(), which the port latches into the double-buffered compare
 * registers so they take effect at the next reload. A slower periodic tick (ag_hal_tick_isr_t, typically
 * 1 kHz) drives motion profiles and the gripper state machine.
 */
#ifndef AG_HAL_H
#define AG_HAL_H

#include "ag_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define AG_HAL_MAX_SENSE_CHANNELS 4u
#define AG_HAL_MAX_PWM_OUTPUTS    6u

/** Raw ADC frame delivered once per PWM period (or per N periods when decimated by the port). */
typedef struct
{
    uint16_t raw[AG_HAL_MAX_SENSE_CHANNELS]; /**< Shunt channels in configuration order. */
    uint16_t vbus_raw;                       /**< Bus voltage divider sample (0 when not wired). */
    uint16_t aux_raw;                        /**< Spare analog (potentiometer / temperature). */
    uint32_t timestamp_us;
    uint8_t  channel_count;
    bool     hw_overcurrent;                 /**< Comparator/POEG tripped since the last frame. */
} ag_hal_adc_frame_t;

typedef void (*ag_hal_current_isr_t)(const ag_hal_adc_frame_t *frame, void *ctx);
typedef void (*ag_hal_tick_isr_t)(void *ctx);

/** Which power-stage topology the port must drive. */
typedef enum
{
    AG_HAL_PWM_THREE_PHASE = 0, /**< 3 complementary half-bridges (duty[0..2]), hardware dead time. */
    AG_HAL_PWM_DUAL_HBRIDGE = 1 /**< 4 half-bridges (duty[0..3]) = two H-bridges A(0,1) and B(2,3). */
} ag_hal_pwm_topology_t;

/** Where in the carrier period the shunt channels are sampled. */
typedef enum
{
    AG_HAL_SAMPLE_TROUGH  = 0, /**< Counter trough: all low-side switches conducting (per-leg and in-line shunts). */
    AG_HAL_SAMPLE_QUARTER = 1  /**< Quarter period: centre of the active diagonal of a locked anti-phase H-bridge. */
} ag_hal_sample_point_t;

typedef struct
{
    ag_hal_pwm_topology_t topology;
    ag_hal_sample_point_t sample_point;
    uint32_t pwm_frequency_hz;
    float    dead_time_ns;
    uint8_t  current_loop_divider;  /**< Deliver one frame every N PWM periods. */
    uint8_t  sense_channel_count;
    uint32_t tick_hz;               /**< Rate of the slow tick callback. */
    ag_hal_current_isr_t current_isr;
    void    *current_ctx;
    ag_hal_tick_isr_t    tick_isr;
    void    *tick_ctx;
    float    vbus_divider_ratio;    /**< Vbus = raw/full_scale * vref * ratio. 0 when no divider is wired. */
    float    adc_reference_v;
} ag_hal_init_t;

/** Bring up clocks/pins/timers. PWM outputs stay in the safe (all off) state. */
bool     AG_HAL_Init(const ag_hal_init_t *init);

/** Enable/disable the power stage: gate-driver enable pin and PWM output enable. Disable is immediate. */
void     AG_HAL_PwmEnable(bool enable);
bool     AG_HAL_PwmIsEnabled(void);

/** Latch new half-bridge duties (0.0 .. 1.0 = high side on fraction). Applied at the next carrier reload. */
void     AG_HAL_PwmSetDuties(const float *duty, uint8_t count);

/** Emergency: force all outputs to the safe state through the hardware path (POEG) and disable the driver. */
void     AG_HAL_PwmKill(void);

/** True while the external driver reports a fault (active-low nFAULT pin). */
bool     AG_HAL_DriverFault(void);

/** Clear a hardware over-current latch (POEG) after the core decided it is safe. */
void     AG_HAL_ClearHwTrip(void);

/** Monotonic microsecond time. */
uint32_t AG_HAL_TimeUs(void);
/** How long after its trigger the current-loop interrupt returned, in microseconds: the last one and the
 *  longest since the last reset of the figure. The period is 1e6 / PWM frequency; an interrupt that takes
 *  longer than that starves everything else. @p overruns counts periods in which it was still running when
 *  the next trigger came. Zeros where the port does not measure it. */
void     AG_HAL_IsrTime(float *last_us, float *max_us, uint32_t *overruns, bool reset);
void     AG_HAL_DelayMs(uint32_t ms);

/** Non-blocking UART (telemetry and command). Return the number of bytes accepted / read. */
size_t   AG_HAL_UartWrite(const uint8_t *data, size_t len);
size_t   AG_HAL_UartRead(uint8_t *data, size_t len);
size_t   AG_HAL_UartTxFree(void);

/** Board user I/O. */
void     AG_HAL_LedSet(uint8_t index, bool on);
bool     AG_HAL_ButtonPressed(void);

/** Optional DAC for observer debugging (no-op when not available). */
void     AG_HAL_DebugDac(uint8_t channel, float value_0_to_1);

/** Short critical section for copying shared snapshots between ISR and main loop. */
uint32_t AG_HAL_EnterCritical(void);
void     AG_HAL_ExitCritical(uint32_t key);

/** Status bits of the optional reference angle sensor. */
#define AG_HAL_REF_PRESENT       (1u << 0)   /**< Sensor answered on its bus. */
#define AG_HAL_REF_MAGNET_OK     (1u << 1)   /**< Magnet detected, field strength in range. */
#define AG_HAL_REF_MAGNET_WEAK   (1u << 2)
#define AG_HAL_REF_MAGNET_STRONG (1u << 3)

/**
 * Optional shaft encoder used as ground truth for validation only (see system/ref_angle.h); never for control.
 * Reads the mechanical shaft angle in rad, 0..2pi. Returns false when no sensor is fitted or the read failed.
 * May block for the bus transaction (well under a millisecond): main-loop context only.
 */
bool     AG_HAL_RefAngleRead(float *angle_rad);
uint32_t AG_HAL_RefAngleStatus(void);
/** Raw count of the reference encoder (wraps at 2^16, 0 when none is fitted). Unlike AG_HAL_RefAngleRead this
 *  has no state and may be called from the control interrupt; only differences between calls mean anything. */
uint16_t AG_HAL_RefRawCount(void);
/** Bring-up aid: a one-line description of what the port finds on the sensor's bus (0 = nothing to say).
 *  May block for tens of milliseconds; call it with the stage disabled. */
size_t   AG_HAL_RefAngleDiag(char *buf, size_t cap);

/** Kick the watchdog (no-op on ports without one). */
void     AG_HAL_WatchdogKick(void);

#ifdef __cplusplus
}
#endif

#endif /* AG_HAL_H */
