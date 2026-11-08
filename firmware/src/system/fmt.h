/**
 * @file fmt.h
 * @brief Tiny allocation-free text formatting (no printf float support needed with newlib-nano).
 */
#ifndef AG_FMT_H
#define AG_FMT_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    char  *buf;
    size_t cap;
    size_t len;
    bool   overflow;
} fmt_t;

void   Fmt_Init(fmt_t *f, char *buf, size_t cap);
void   Fmt_Str(fmt_t *f, const char *s);
void   Fmt_Char(fmt_t *f, char c);
void   Fmt_Int(fmt_t *f, int32_t v);
void   Fmt_UInt(fmt_t *f, uint32_t v);
void   Fmt_Hex(fmt_t *f, uint32_t v);
/** Fixed decimals, rounded; handles sign; "nan"/"inf" for non-finite values. */
void   Fmt_Float(fmt_t *f, float v, uint8_t decimals);
/** Parse a decimal float ("-1.25e-3" accepted). Returns false when the text is not a number. */
bool   Fmt_ParseFloat(const char *s, float *out);
bool   Fmt_ParseInt(const char *s, int32_t *out);

#ifdef __cplusplus
}
#endif

#endif /* AG_FMT_H */
