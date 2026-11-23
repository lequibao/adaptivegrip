/**
 * @file contact_trace.c
 * @brief See contact_trace.h.
 */
#include <string.h>
#include "motor/contact_trace.h"

contact_trace_t g_contact_trace;

static int16_t ToI16(float v)
{
    if (v > 32767.0f)  { return 32767; }
    if (v < -32768.0f) { return -32768; }
    return (int16_t) v;
}

void ContactTrace_Init(float control_period_s)
{
    memset(&g_contact_trace, 0, sizeof(g_contact_trace));
    g_contact_trace.magic            = CTRACE_MAGIC;
    g_contact_trace.sample_period_us = (uint32_t) (control_period_s * (float) CTRACE_DECIMATION * 1.0e6f + 0.5f);
    g_contact_trace.slots            = CTRACE_SLOTS;
    g_contact_trace.length           = CTRACE_LEN;
}

void ContactTrace_Clear(void)
{
    uint32_t period = g_contact_trace.sample_period_us;
    memset(&g_contact_trace, 0, sizeof(g_contact_trace));
    g_contact_trace.magic            = CTRACE_MAGIC;
    g_contact_trace.sample_period_us = period;
    g_contact_trace.slots            = CTRACE_SLOTS;
    g_contact_trace.length           = CTRACE_LEN;
}

void ContactTrace_Arm(void)
{
    contact_trace_t *ct = &g_contact_trace;
    if ((ct->state != 0u) || (ct->used >= CTRACE_SLOTS))
    {
        return;
    }
    ctrace_slot_t *slot = &ct->slot[ct->used];
    slot->next        = 0u;
    slot->count       = 0u;
    slot->latch_index = 0u;
    slot->done        = 0u;
    ct->divider       = 0u;
    ct->state         = 1u;
}

void ContactTrace_Disarm(void)
{
    if (g_contact_trace.state == 1u)
    {
        g_contact_trace.state = 0u;      /* nothing latched: the slot is simply reused next time */
    }
}

void ContactTrace_Latch(uint32_t time_us, float direction)
{
    contact_trace_t *ct = &g_contact_trace;
    ct->last_valid = 0u;                 /* a latch that is not recorded must not inherit the previous slot */
    if (ct->state != 1u)
    {
        return;
    }
    ctrace_slot_t *slot = &ct->slot[ct->used];
    slot->t_latch_us  = time_us;
    slot->latch_index = slot->next;
    slot->direction   = (direction < 0.0f) ? -1 : 1;
    slot->result      = 0u;
    ct->last_slot     = (uint8_t) ct->used;
    ct->last_valid    = 1u;
    ct->post          = CTRACE_POST;
    ct->state         = 2u;
}

void ContactTrace_Result(bool rise_valid, float travel_rad, float delta0_rad, float delta1_rad, float raw_rad_per_a,
                         float object_rad_per_a, uint8_t object_class)
{
    contact_trace_t *ct = &g_contact_trace;
    if ((ct->last_valid == 0u) || (ct->last_slot >= CTRACE_SLOTS))
    {
        return;
    }
    /* Header fields only: the control interrupt writes the samples of this slot, never these. */
    ctrace_slot_t *slot = &ct->slot[ct->last_slot];
    slot->travel_rad       = travel_rad;
    slot->delta0_rad       = delta0_rad;
    slot->delta1_rad       = delta1_rad;
    slot->raw_rad_per_a    = raw_rad_per_a;
    slot->object_rad_per_a = object_rad_per_a;
    slot->object_class     = object_class;
    slot->result           = (uint8_t) (CTRACE_R_REPORTED | (rise_valid ? CTRACE_R_RISE_VALID : 0u));
    ct->last_valid         = 0u;
}

void ContactTrace_Sample(float delta_rad, float ratio, float field_mech_rad, uint16_t enc_raw, uint16_t reflex,
                         uint8_t flags)
{
    contact_trace_t *ct = &g_contact_trace;
    if (ct->state == 0u)
    {
        return;
    }
    if (++ct->divider < CTRACE_DECIMATION)
    {
        return;
    }
    ct->divider = 0u;

    ctrace_slot_t   *slot = &ct->slot[ct->used];
    ctrace_sample_t *s    = &slot->s[slot->next];
    s->delta_mrad  = ToI16(delta_rad * 1000.0f);
    s->ratio_milli = ToI16(ratio * 1000.0f);
    s->enc_raw     = enc_raw;
    /* Modulo 2^16 mrad on purpose: only differences between neighbouring samples are used. */
    s->field_mrad  = (int16_t) (uint16_t) (int32_t) (field_mech_rad * 1000.0f);
    s->reflex      = reflex;
    s->flags       = (uint8_t) (flags | ((ct->state == 2u) ? CTRACE_F_LATCHED : 0u));
    s->spare       = 0u;
    slot->next = (uint16_t) ((slot->next + 1u) % CTRACE_LEN);
    if (slot->count < CTRACE_LEN)
    {
        slot->count++;
    }

    if (ct->state == 2u)
    {
        if (ct->post > 0u)
        {
            ct->post--;
        }
        if (ct->post == 0u)
        {
            slot->done = 1u;
            ct->used++;
            ct->state = 0u;
        }
    }
}
