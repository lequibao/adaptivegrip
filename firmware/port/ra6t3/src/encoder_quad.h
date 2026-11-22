/**
 * @file encoder_quad.h
 * @brief Incremental (A/B quadrature) shaft encoder on GPT5 in phase-counting mode: P101 = GTIOC5A, P100 = GTIOC5B.
 *
 * The encoder on the 2804 kit in use turned out to drive push-pull A/B signals on the pins its board labels
 * SDA/SCL (plus an index on Z), not to answer on I2C. The timer counts all four edges in hardware, so no interrupt
 * and no sampling rate limit are involved. Like every reference encoder here it is ground truth for validation
 * only and never an input to the control loops.
 */
#ifndef ENCODER_QUAD_H
#define ENCODER_QUAD_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

void    EncoderQuad_Init(void);

/** Signed edge count since start-up (4 counts per encoder line). Call at least every 32000 counts. */
int32_t EncoderQuad_Count(void);

/** Current level of the two inputs: bit0 = A (P101), bit1 = B (P100). */
uint8_t EncoderQuad_Levels(void);

/** One-line description for bring-up (count, levels, counts per revolution in use). Returns the length. */
size_t  EncoderQuad_Diag(char *buf, size_t cap, uint32_t counts_per_rev);

#endif /* ENCODER_QUAD_H */
