/**
 * @file contact_trace.h
 * @brief Black box for contact events: the fast-loop signals around each contact latch, several events deep.
 *
 * The contact reflex decides within a couple of milliseconds from signals that the 20 Hz telemetry never shows.
 * This keeps, for each of the first CTRACE_SLOTS latches after a clear, a window of those signals (load-angle
 * estimate, back-EMF ratio, debounce counter, hit flags), the applied field position and the raw count of the
 * reference encoder, so that what the estimator believed can be laid next to what the rotor did. Read over SWD
 * with tools/contact_dump.py (symbol g_contact_trace); `ctrace` / `ctrace clear` on the console.
 *
 * Recording starts when the reflex is armed, runs in a ring at one sample every CTRACE_DECIMATION control
 * periods, continues for CTRACE_POST samples after the latch and then freezes that slot. Arming that ends
 * without a latch (nothing touched) leaves no trace. Cost: 12 bytes per sample, about 12 KB of RAM in total.
 */
#ifndef AG_CONTACT_TRACE_H
#define AG_CONTACT_TRACE_H

#include "ag_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define CTRACE_MAGIC       0x43545231u   /* "CTR1" */
#define CTRACE_SLOTS       4u
#define CTRACE_LEN         256u
#define CTRACE_DECIMATION  8u            /* 2.5 kHz at a 20 kHz control loop: 102 ms per slot */
#define CTRACE_POST        24u           /* samples kept after the latch (9.6 ms) */

/* flags */
#define CTRACE_F_DELTA_VALID  0x01u
#define CTRACE_F_RATIO_VALID  0x02u
#define CTRACE_F_LOAD_HIT     0x04u
#define CTRACE_F_STALL_HIT    0x08u
#define CTRACE_F_LATCHED      0x10u
#define CTRACE_F_RISE_ACTIVE  0x20u

typedef struct
{
    int16_t  delta_mrad;    /**< Fast load-angle estimate, signed as the estimator gives it, mrad electrical. */
    int16_t  ratio_milli;   /**< Fast back-EMF ratio x 1000. */
    uint16_t enc_raw;       /**< Raw reference-encoder count (wraps; differences are what matter). */
    int16_t  field_mrad;    /**< Applied field position, mechanical mrad, modulo 65.536 rad (differences matter). */
    uint16_t reflex;        /**< Debounce counter of the contact reflex. */
    uint8_t  flags;
    uint8_t  spare;
} ctrace_sample_t;

typedef struct
{
    uint32_t t_latch_us;    /**< AG_HAL_TimeUs() at the latch. */
    uint16_t next;          /**< Ring index of the next write = oldest sample once the ring has wrapped. */
    uint16_t count;         /**< Valid samples in the ring (up to CTRACE_LEN). */
    uint16_t latch_index;   /**< Ring index of the first sample taken after the latch. */
    int8_t   direction;     /**< +1 / -1: sign of the commanded speed. */
    uint8_t  done;          /**< 1 when the slot is frozen. */
    ctrace_sample_t s[CTRACE_LEN];
} ctrace_slot_t;

typedef struct
{
    /* Fixed header, read by the host tool. */
    uint32_t magic;
    uint32_t used;              /**< Frozen slots. */
    uint32_t sample_period_us;
    uint32_t slots;
    uint32_t length;
    ctrace_slot_t slot[CTRACE_SLOTS];
    /* Working state. */
    uint8_t  state;             /**< 0 idle, 1 recording, 2 after the latch. */
    uint8_t  divider;
    uint16_t post;
} contact_trace_t;

extern contact_trace_t g_contact_trace;

void ContactTrace_Init(float control_period_s);
void ContactTrace_Clear(void);

/** Start recording into the next free slot (no effect when all are used or a slot is being finished). */
void ContactTrace_Arm(void);
/** Give up the current recording unless the latch has already happened. */
void ContactTrace_Disarm(void);
/** Mark the latch; the slot freezes CTRACE_POST samples later. */
void ContactTrace_Latch(uint32_t time_us, float direction);
/** Call once per control period; decimates internally. */
void ContactTrace_Sample(float delta_rad, float ratio, float field_mech_rad, uint16_t enc_raw, uint16_t reflex,
                         uint8_t flags);

#ifdef __cplusplus
}
#endif

#endif /* AG_CONTACT_TRACE_H */
