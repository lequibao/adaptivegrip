/**
 * @file fmt.c
 * @brief See fmt.h.
 */
#include <math.h>
#include "system/fmt.h"

void Fmt_Init(fmt_t *f, char *buf, size_t cap)
{
    f->buf = buf;
    f->cap = cap;
    f->len = 0u;
    f->overflow = false;
    if (cap > 0u)
    {
        buf[0] = '\0';
    }
}

void Fmt_Char(fmt_t *f, char c)
{
    if (f->len + 1u < f->cap)
    {
        f->buf[f->len++] = c;
        f->buf[f->len]   = '\0';
    }
    else
    {
        f->overflow = true;
    }
}

void Fmt_Str(fmt_t *f, const char *s)
{
    while (*s != '\0')
    {
        Fmt_Char(f, *s++);
    }
}

void Fmt_UInt(fmt_t *f, uint32_t v)
{
    char tmp[11];
    uint8_t n = 0u;
    do
    {
        tmp[n++] = (char) ('0' + (v % 10u));
        v /= 10u;
    } while (v != 0u);
    while (n > 0u)
    {
        Fmt_Char(f, tmp[--n]);
    }
}

void Fmt_Int(fmt_t *f, int32_t v)
{
    if (v < 0)
    {
        Fmt_Char(f, '-');
        Fmt_UInt(f, (uint32_t) (-(v + 1)) + 1u);
    }
    else
    {
        Fmt_UInt(f, (uint32_t) v);
    }
}

void Fmt_Hex(fmt_t *f, uint32_t v)
{
    static const char digits[] = "0123456789abcdef";
    Fmt_Str(f, "0x");
    bool started = false;
    for (int shift = 28; shift >= 0; shift -= 4)
    {
        uint32_t d = (v >> shift) & 0xFu;
        if (d != 0u || started || shift == 0)
        {
            Fmt_Char(f, digits[d]);
            started = true;
        }
    }
}

void Fmt_Float(fmt_t *f, float v, uint8_t decimals)
{
    if (isnan(v))
    {
        Fmt_Str(f, "nan");
        return;
    }
    if (isinf(v))
    {
        Fmt_Str(f, (v < 0.0f) ? "-inf" : "inf");
        return;
    }
    if (decimals > 6u)
    {
        decimals = 6u;
    }
    if (v < 0.0f)
    {
        Fmt_Char(f, '-');
        v = -v;
    }
    float scale = 1.0f;
    for (uint8_t i = 0; i < decimals; i++)
    {
        scale *= 10.0f;
    }
    /* Clamp to what fits an unsigned 32-bit integer after scaling. */
    if (v * scale > 4.0e9f)
    {
        Fmt_Str(f, "big");
        return;
    }
    uint32_t scaled = (uint32_t) (v * scale + 0.5f);
    uint32_t ipart  = scaled / (uint32_t) scale;
    uint32_t fpart  = scaled - ipart * (uint32_t) scale;
    Fmt_UInt(f, ipart);
    if (decimals > 0u)
    {
        Fmt_Char(f, '.');
        uint32_t div = (uint32_t) scale / 10u;
        while (div > 0u)
        {
            Fmt_Char(f, (char) ('0' + (fpart / div) % 10u));
            div /= 10u;
        }
    }
}

bool Fmt_ParseFloat(const char *s, float *out)
{
    if (s == NULL || *s == '\0')
    {
        return false;
    }
    float sign = 1.0f;
    if (*s == '-') { sign = -1.0f; s++; }
    else if (*s == '+') { s++; }

    bool digits = false;
    float value = 0.0f;
    while (*s >= '0' && *s <= '9')
    {
        value = value * 10.0f + (float) (*s - '0');
        s++;
        digits = true;
    }
    if (*s == '.')
    {
        s++;
        float place = 0.1f;
        while (*s >= '0' && *s <= '9')
        {
            value += (float) (*s - '0') * place;
            place *= 0.1f;
            s++;
            digits = true;
        }
    }
    if (!digits)
    {
        return false;
    }
    if (*s == 'e' || *s == 'E')
    {
        s++;
        int esign = 1;
        if (*s == '-') { esign = -1; s++; }
        else if (*s == '+') { s++; }
        int e = 0;
        bool edigits = false;
        while (*s >= '0' && *s <= '9')
        {
            e = e * 10 + (*s - '0');
            s++;
            edigits = true;
        }
        if (!edigits)
        {
            return false;
        }
        value *= powf(10.0f, (float) (esign * e));
    }
    if (*s != '\0')
    {
        return false;
    }
    *out = sign * value;
    return true;
}

bool Fmt_ParseInt(const char *s, int32_t *out)
{
    float v;
    if (!Fmt_ParseFloat(s, &v))
    {
        return false;
    }
    *out = (int32_t) v;
    return true;
}
