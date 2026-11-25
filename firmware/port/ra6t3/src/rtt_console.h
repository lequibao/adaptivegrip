/**
 * @file rtt_console.h
 * @brief Console over the debug probe (SEGGER RTT wire format).
 *
 * The FPB-RA6T3 debugger has no virtual COM port. RTT needs nothing but the SWD connection that is already there: the probe reads and
 * writes two ring buffers in target RAM while the CPU runs. This is a minimal, self-contained implementation
 * of the control block layout that J-Link RTT Viewer / RTT Client / the telnet port (19021) understand:
 * one up channel (target -> host) and one down channel (host -> target), both channel 0, "Terminal".
 *
 * Writes never block: with no host attached the up buffer fills once and further output is dropped.
 * All calls must come from one execution context (the main loop).
 */
#ifndef RTT_CONSOLE_H
#define RTT_CONSOLE_H

#include <stddef.h>
#include <stdint.h>

void   Rtt_Init(void);
size_t Rtt_Write(const uint8_t *data, size_t len);
/** Bytes the up buffer can take now. With no host reading it fills once and stays at 0. */
size_t Rtt_WriteFree(void);
size_t Rtt_Read(uint8_t *data, size_t len);

#endif /* RTT_CONSOLE_H */
