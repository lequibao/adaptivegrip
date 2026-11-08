#include "ag_test.h"
#include "system/fmt.h"

void Test_Fmt(void)
{
    TEST_SUITE("fmt");
    char buf[64];
    fmt_t f;

    Fmt_Init(&f, buf, sizeof(buf));
    Fmt_Float(&f, 1.2345f, 2);
    CHECK(strcmp(buf, "1.23") == 0);

    Fmt_Init(&f, buf, sizeof(buf));
    Fmt_Float(&f, -0.5f, 3);
    CHECK(strcmp(buf, "-0.500") == 0);

    Fmt_Init(&f, buf, sizeof(buf));
    Fmt_Float(&f, 0.999f, 2);
    CHECK(strcmp(buf, "1.00") == 0);

    Fmt_Init(&f, buf, sizeof(buf));
    Fmt_Float(&f, 123.0f, 0);
    CHECK(strcmp(buf, "123") == 0);

    Fmt_Init(&f, buf, sizeof(buf));
    Fmt_Int(&f, -42);
    Fmt_Char(&f, ' ');
    Fmt_Hex(&f, 0x1A5u);
    CHECK(strcmp(buf, "-42 0x1a5") == 0);

    /* overflow is flagged, not written past the buffer */
    char small[6];
    Fmt_Init(&f, small, sizeof(small));
    Fmt_Str(&f, "0123456789");
    CHECK(f.overflow);
    CHECK(strlen(small) == 5u);

    float v;
    CHECK(Fmt_ParseFloat("1.5", &v) && fabsf(v - 1.5f) < 1e-6f);
    CHECK(Fmt_ParseFloat("-2e-3", &v) && fabsf(v + 0.002f) < 1e-7f);
    CHECK(Fmt_ParseFloat("+.25", &v) && fabsf(v - 0.25f) < 1e-6f);
    CHECK(!Fmt_ParseFloat("abc", &v));
    CHECK(!Fmt_ParseFloat("1.2x", &v));
    CHECK(!Fmt_ParseFloat("", &v));
}
