#include "ag_test.h"
#include "math/ag_math.h"

void Test_Math(void)
{
    TEST_SUITE("math");

    /* wrapping */
    CHECK_NEAR(AG_WrapPi(3.5f * AG_PI), -0.5f * AG_PI, 1e-5);
    CHECK_NEAR(AG_WrapPi(-3.5f * AG_PI), 0.5f * AG_PI, 1e-5);
    CHECK_NEAR(AG_WrapTwoPi(-0.5f), AG_TWO_PI - 0.5f, 1e-5);

    /* Clarke / inverse Clarke round trip (balanced) */
    ag_phase_currents_t i = { 1.0f, -0.3f, -0.7f };
    ag_vec2_t ab = AG_Clarke3(&i);
    ag_phase_currents_t back = AG_InvClarke(ab);
    CHECK_NEAR(back.a, i.a, 1e-5);
    CHECK_NEAR(back.b, i.b, 1e-5);
    CHECK_NEAR(back.c, i.c, 1e-5);
    ag_vec2_t ab2 = AG_Clarke2(i.a, i.b);
    CHECK_NEAR(ab2.x, ab.x, 1e-5);
    CHECK_NEAR(ab2.y, ab.y, 1e-5);

    /* Park / inverse Park */
    float s, c;
    AG_SinCos(0.7f, &s, &c);
    ag_vec2_t dq = AG_Park(ab, s, c);
    ag_vec2_t ab3 = AG_InvPark(dq, s, c);
    CHECK_NEAR(ab3.x, ab.x, 1e-5);
    CHECK_NEAR(ab3.y, ab.y, 1e-5);
    /* A vector at angle theta projects fully on d. */
    ag_vec2_t v = { cosf(0.7f) * 2.0f, sinf(0.7f) * 2.0f };
    ag_vec2_t vdq = AG_Park(v, s, c);
    CHECK_NEAR(vdq.x, 2.0f, 1e-5);
    CHECK_NEAR(vdq.y, 0.0f, 1e-5);

    /* SVPWM: zero voltage -> 50 %, balanced set keeps mid duty 0.5 */
    float d[3];
    float m = AG_SVPWM(0.0f, 0.0f, 0.0f, 12.0f, 0.05f, 0.95f, d);
    CHECK_NEAR(d[0], 0.5f, 1e-6);
    CHECK_NEAR(m, 0.0f, 1e-6);
    m = AG_SVPWM(3.0f, -1.5f, -1.5f, 12.0f, 0.05f, 0.95f, d);
    CHECK_NEAR(d[0] - d[1], 4.5f / 12.0f, 1e-5);     /* line-line voltage preserved */
    CHECK_NEAR(m, 3.0f * AG_SQRT3 / 12.0f, 1e-5);
    CHECK(d[0] <= 0.95f && d[1] >= 0.05f);
    /* Saturation reported */
    m = AG_SVPWM(10.0f, -5.0f, -5.0f, 12.0f, 0.05f, 0.95f, d);
    CHECK(m > 1.0f);

    /* voltage vector limit: d priority */
    ag_vec2_t big = { 5.0f, 10.0f };
    ag_vec2_t lim = AG_LimitVoltageVector(big, 12.0f, 1.0f);
    float vmax = 12.0f * AG_INV_SQRT3;
    CHECK_NEAR(sqrtf(lim.x * lim.x + lim.y * lim.y), vmax, 1e-4);
    CHECK_NEAR(lim.x, 5.0f, 1e-5);

    /* H-bridge duties */
    float d1, d2;
    AG_HBridgeDuties(6.0f, 12.0f, 0.05f, 0.95f, &d1, &d2);
    CHECK_NEAR(d1, 0.75f, 1e-6);
    CHECK_NEAR(d2, 0.25f, 1e-6);
    AG_HBridgeDuties(-30.0f, 12.0f, 0.05f, 0.95f, &d1, &d2);
    CHECK_NEAR(d1, 0.05f, 1e-6);
    CHECK_NEAR(d2, 0.95f, 1e-6);

    /* PI anti-windup: saturated output must not grow the integrator */
    ag_pi_t pi;
    AG_PI_Init(&pi, 1.0f, 100.0f, -1.0f, 1.0f, 1e-3f);
    for (int k = 0; k < 1000; k++) { AG_PI_Update(&pi, 10.0f); }
    CHECK(pi.integrator <= 1.0f + 1e-6f);
    float out = AG_PI_Update(&pi, -0.5f);
    CHECK(out < 1.0f);

    /* LPF converges */
    ag_lpf_t f;
    AG_LPF_Init(&f, 10.0f, 1e-3f);
    float y = 0.0f;
    for (int k = 0; k < 2000; k++) { y = AG_LPF_Update(&f, 1.0f); }
    CHECK_NEAR(y, 1.0f, 1e-3);

    /* Ramp */
    ag_ramp_t r;
    AG_Ramp_Init(&r, 1.0f, 0.0f, 0.1f);
    CHECK_NEAR(AG_Ramp_Update(&r, 1.0f), 0.1f, 1e-6);
    for (int k = 0; k < 20; k++) { AG_Ramp_Update(&r, 1.0f); }
    CHECK_NEAR(r.state, 1.0f, 1e-6);

    /* Trapezoidal profile reaches target, respects vmax */
    ag_profile_t p;
    AG_Profile_Init(&p, 0.0f, 2.0f, 10.0f, 1e-3f);
    float vmax_seen = 0.0f;
    int steps = 0;
    while (!AG_Profile_Step(&p, 3.0f) && steps < 100000)
    {
        vmax_seen = AG_Max(vmax_seen, AG_Abs(p.vel));
        steps++;
    }
    CHECK_NEAR(p.pos, 3.0f, 1e-4);
    CHECK(vmax_seen <= 2.0f + 1e-3f);
    CHECK(steps > 1000 && steps < 3000);   /* ~1.7 s for 3 rad at 2 rad/s, 10 rad/s^2 */
    /* negative direction */
    AG_Profile_Init(&p, 0.0f, 2.0f, 10.0f, 1e-3f);
    steps = 0;
    while (!AG_Profile_Step(&p, -1.0f) && steps < 100000) { steps++; }
    CHECK_NEAR(p.pos, -1.0f, 1e-4);
    /* velocity run */
    AG_Profile_Init(&p, 0.0f, 2.0f, 10.0f, 1e-3f);
    for (int k = 0; k < 1000; k++) { AG_Profile_Run(&p, 1.0f); }
    CHECK_NEAR(p.vel, 1.0f, 1e-5);
    CHECK(p.pos > 0.9f && p.pos < 1.0f);
}
