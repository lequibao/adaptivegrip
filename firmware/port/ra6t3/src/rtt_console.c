/**
 * @file rtt_console.c
 * @brief See rtt_console.h.
 */
#include <string.h>
#include "rtt_console.h"

#define RTT_UP_SIZE    2048u   /* ~0.5 s of 20 Hz telemetry; the probe drains it every few milliseconds */
#define RTT_DOWN_SIZE  128u    /* one command line */

/* Ring buffer descriptor shared with the probe. For the up buffer the target owns wr_off and the host owns
 * rd_off; for the down buffer it is the other way round. One slot is always left empty (wr == rd means empty). */
typedef struct
{
    const char       *name;
    char             *buffer;
    uint32_t          size;
    volatile uint32_t wr_off;
    volatile uint32_t rd_off;
    uint32_t          flags;     /* 0 = skip when full (never block the control loop) */
} rtt_ring_t;

/* Control block: the probe finds it by scanning RAM for the 16-byte identifier. */
typedef struct
{
    char       id[16];
    int32_t    max_up;
    int32_t    max_down;
    rtt_ring_t up[1];
    rtt_ring_t down[1];
} rtt_cb_t;

static char s_up_buffer[RTT_UP_SIZE];
static char s_down_buffer[RTT_DOWN_SIZE];

/* Named like SEGGER's own symbol so tools that look it up in the ELF find it as well. */
rtt_cb_t _SEGGER_RTT;

void Rtt_Init(void)
{
    rtt_cb_t *cb = &_SEGGER_RTT;

    cb->max_up   = 1;
    cb->max_down = 1;

    cb->up[0].name   = "Terminal";
    cb->up[0].buffer = s_up_buffer;
    cb->up[0].size   = RTT_UP_SIZE;
    cb->up[0].wr_off = 0u;
    cb->up[0].rd_off = 0u;
    cb->up[0].flags  = 0u;

    cb->down[0].name   = "Terminal";
    cb->down[0].buffer = s_down_buffer;
    cb->down[0].size   = RTT_DOWN_SIZE;
    cb->down[0].wr_off = 0u;
    cb->down[0].rd_off = 0u;
    cb->down[0].flags  = 0u;

    /* The identifier is written last and assembled at run time: the block only becomes visible to the probe
     * once it is complete, and the literal "SEGGER RTT" never sits contiguously in the image. */
    static const char tag_a[] = "SEGGER";
    static const char tag_b[] = "RTT";
    memset(cb->id, 0, sizeof(cb->id));
    memcpy(&cb->id[7], tag_b, sizeof(tag_b) - 1u);
    cb->id[6] = ' ';
    memcpy(&cb->id[0], tag_a, sizeof(tag_a) - 1u);
}

size_t Rtt_Write(const uint8_t *data, size_t len)
{
    rtt_ring_t *ring = &_SEGGER_RTT.up[0];
    uint32_t wr = ring->wr_off;
    uint32_t rd = ring->rd_off;
    if (rd >= ring->size)
    {
        return 0u;                    /* host wrote nonsense; ignore rather than index out of range */
    }
    uint32_t free_bytes = (rd > wr) ? (rd - wr - 1u) : (ring->size - 1u - wr + rd);
    if (len > free_bytes)
    {
        return 0u;                    /* all or nothing: never emit half a telemetry line */
    }
    for (size_t i = 0; i < len; i++)
    {
        ring->buffer[wr] = (char) data[i];
        wr++;
        if (wr == ring->size) { wr = 0u; }
    }
    ring->wr_off = wr;                /* publish after the data is in place */
    return len;
}

size_t Rtt_WriteFree(void)
{
    const rtt_ring_t *ring = &_SEGGER_RTT.up[0];
    uint32_t wr = ring->wr_off;
    uint32_t rd = ring->rd_off;
    if (rd >= ring->size)
    {
        return 0u;
    }
    return (rd > wr) ? (rd - wr - 1u) : (ring->size - 1u - wr + rd);
}

size_t Rtt_Read(uint8_t *data, size_t len)
{
    rtt_ring_t *ring = &_SEGGER_RTT.down[0];
    uint32_t rd = ring->rd_off;
    uint32_t wr = ring->wr_off;
    if (wr >= ring->size)
    {
        return 0u;
    }
    size_t n = 0u;
    while ((n < len) && (rd != wr))
    {
        data[n++] = (uint8_t) ring->buffer[rd];
        rd++;
        if (rd == ring->size) { rd = 0u; }
    }
    ring->rd_off = rd;
    return n;
}
