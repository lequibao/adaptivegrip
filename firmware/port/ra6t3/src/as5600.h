/**
 * @file as5600.h
 * @brief AS5600 magnetic shaft encoder on a software I2C bus (FPB-RA6T3 Arduino SDA/SCL pins: P101 / P100).
 *
 * Used only as the reference angle behind AG_HAL_RefAngleRead(): ground truth for validating the sensorless
 * estimates, never an input to the control loops. Bit-banged so that no hardware I2C driver, interrupt or pin
 * function is involved; one angle read takes about 0.45 ms of main-loop time at 100 kHz.
 */
#ifndef AS5600_H
#define AS5600_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/** Release both lines and look for the sensor. */
void As5600_Init(void);

/** 12-bit raw angle (0..4095). False when the sensor does not answer; a later call probes again. */
bool As5600_ReadRaw(uint16_t *raw);

/** STATUS register bits as last read: 0x20 magnet detected, 0x10 too weak, 0x08 too strong; 0 if absent. */
uint8_t As5600_Status(void);
bool    As5600_Present(void);

/** Bus scan for bring-up: line levels and every acknowledging address, with the two pins both ways round.
 *  Writes a NUL-terminated line into @p buf, returns its length. Blocks for about 50 ms. */
size_t  As5600_Diag(char *buf, size_t cap);

#endif /* AS5600_H */
