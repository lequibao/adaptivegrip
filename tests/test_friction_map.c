/**
 * Friction map: the table by itself, and the whole application on a simulated mechanism whose friction comes and
 * goes with position (a screw that binds once per turn; printed gears do the same more gently).
 */
#include "ag_test.h"
#include "app.h"
#include "system/fault_manager.h"
#include "hal_host.h"
#include "motor/friction_map.h"

static sim_motor_t s_sim;
static char s_tx[8192];

static void Drain(void) { HostHal_ReadTx(s_tx, sizeof(s_tx)); }

static gripper_state_t RunUntilState(gripper_state_t target, uint32_t max_ms)
{
    for (uint32_t t = 0; t < max_ms; t += 5u)
    {
        HostHal_RunMs(5); App_Step(); Drain();
        if (g_app.gripper.state == target) { return target; }
    }
    return g_app.gripper.state;
}

static void Cmd(const char *s) { Drain(); Command_Execute(&g_app.command, s); }

/* ---- the table by itself ------------------------------------------------------------------------------------ */
static void TableTest(void)
{
    static friction_map_t fm;
    float base = -1.0f;
    FrictionMap_Clear(&fm);
    CHECK(!fm.valid);
    CHECK(!FrictionMap_Lookup(&fm, 1.0f, &base));

    /* Learn a ramp 0.1 + 0.05 x over 2 <= x < 30 rad from the origin (the first two radians have no usable
     * estimate, as during the acceleration), with a hole between 10 and 11 rad. Travel 32 rad: 0.05 rad a bin. */
    FrictionMap_LearnStart(&fm, 5.0f, 1.0f, 32.0f);
    CHECK(fm.learning && !fm.valid);
    for (float x = 2.0f; x < 30.0f; x += 0.001f)
    {
        if ((x >= 10.0f) && (x < 11.0f)) { continue; }
        FrictionMap_LearnSample(&fm, 5.0f + x, 0.1f + 0.05f * x);
    }
    CHECK(!FrictionMap_Lookup(&fm, 12.0f, &base));          /* not while learning */
    CHECK(FrictionMap_LearnFinish(&fm, 100u));
    CHECK(fm.valid && !fm.learning);
    CHECK(FrictionMap_Lookup(&fm, 5.0f + 20.0f, &base));
    CHECK_NEAR(base, 0.1f + 0.05f * 20.0f, 0.003);
    CHECK(FrictionMap_Lookup(&fm, 5.0f + 3.33f, &base));
    CHECK_NEAR(base, 0.1f + 0.05f * 3.33f, 0.003);
    CHECK(FrictionMap_Lookup(&fm, 5.0f + 10.5f, &base));    /* the hole takes the line between its neighbours */
    CHECK_NEAR(base, 0.1f + 0.05f * 10.5f, 0.005);
    CHECK(!FrictionMap_Lookup(&fm, 5.0f + 1.0f, &base));    /* before anything was learned */
    CHECK(!FrictionMap_Lookup(&fm, 5.0f + 31.0f, &base));   /* and after */
    CHECK(!FrictionMap_Lookup(&fm, 4.0f, &base));           /* behind the origin */

    /* Too little seen: nothing is kept. */
    FrictionMap_LearnStart(&fm, 0.0f, 1.0f, 32.0f);
    for (float x = 2.0f; x < 3.0f; x += 0.001f) { FrictionMap_LearnSample(&fm, x, 0.2f); }
    CHECK(!FrictionMap_LearnFinish(&fm, 100u));
    CHECK(!fm.valid);

    /* Learned in the other direction: positions run downwards from the origin. */
    FrictionMap_LearnStart(&fm, 0.0f, -1.0f, 32.0f);
    for (float x = 1.0f; x < 31.0f; x += 0.001f) { FrictionMap_LearnSample(&fm, -x, 0.3f); }
    CHECK(FrictionMap_LearnFinish(&fm, 100u));
    CHECK(FrictionMap_Lookup(&fm, -15.0f, &base));
    CHECK_NEAR(base, 0.3f, 0.002);
    CHECK(!FrictionMap_Lookup(&fm, +15.0f, &base));

    FrictionMap_LearnStart(&fm, 0.0f, 1.0f, 32.0f);         /* aborted: nothing kept */
    for (float x = 1.0f; x < 31.0f; x += 0.001f) { FrictionMap_LearnSample(&fm, x, 0.3f); }
    FrictionMap_LearnAbort(&fm);
    CHECK(!fm.valid && !fm.learning);
}

/* ---- the application on a mechanism with a friction bump ----------------------------------------------------- */
#define BUMP_PERIOD 0.40f

/* Knobs for the runs below: the two settings that decide when a started measurement is dropped, and the
 * direction of rotation that closes (-1 mirrors the plant: stop and objects change sides). */
static float s_dir       = 1.0f;
static float s_drop_frac = 0.5f;
static float s_lpf_hz    = 160.0f;

static void SetupBumpApp(bool with_map)
{
    App_Init();
    Sim_ReferenceMotor(&g_app.cfg);
    g_app.cfg.motor.kt_nm_per_a = 0.165f;
    g_app.cfg.motor.params_verified = true;
    g_app.cfg.motor.flux_linkage_wb = 0.0f;
    g_app.cfg.control.observer_gamma = 0.0f;
    g_app.cfg.current_sense.shunt_power_rating_w = 1.0f;
    g_app.cfg.mechanics.geometry_verified = true;
    g_app.cfg.mechanics.finger_max_angle_rad = 1.5f;
    g_app.cfg.limits.max_finger_angle_rad = 1.6f;
    g_app.cfg.grip.hold_after_contact         = true;
    g_app.cfg.grip.compliance_probe_enabled   = false;
    g_app.cfg.grip.dynamic_compliance_enabled = true;
    g_app.cfg.grip.friction_map_enabled       = with_map ? 1.0f : 0.0f;
    g_app.cfg.grip.friction_map_auto_learn    = with_map ? 1.0f : 0.0f;
    g_app.cfg.grip.rise_excess_drop_frac      = s_drop_frac;
    g_app.cfg.mechanics.closing_direction     = s_dir;
    g_app.cfg.grip.rise_excess_lpf_hz         = s_lpf_hz;
    Config_Derive(&g_app.cfg);
    Motor_Init(&g_app.motor, &g_app.cfg, 0.0f);
    Fault_Init();

    sim_params_t p;
    Sim_ReferenceParams(&p, &g_app.cfg);
    p.object_present  = false;
    p.stop_present    = true;
    p.stop_angle      = -0.25f * s_dir;
    /* Running friction that rises from 0.01 to 0.05 Nm and back over half of every 0.4 rad: the load angle by
     * itself swings between about 0 and 0.6 rad, against a stop level of 1.0. The screw vise tried first did
     * the same once per screw turn (0.15 to 0.5 rad against 0.8). */
    p.detent_nm       = 0.0f;      /* the slow, position-dependent friction is what is under test here */
    p.bump_nm         = 0.040f;
    p.bump_period_rad = BUMP_PERIOD;
    p.bump_phase_rad  = 0.0f;
    Sim_Init(&s_sim, &g_app.cfg, &p);
    HostHal_AttachSim(&s_sim);
}

typedef struct { ag_object_class_t cls; float reading; float stop_at; bool no_object; bool valid; } grip_t;

/* One close on an object of stiffness k whose surface is @p angle from the plant's zero on the closing side,
 * then release. The stop position is reported the same way. */
static grip_t GripOnce(float k, float angle)
{
    grip_t r;
    memset(&r, 0, sizeof(r));
    s_sim.p.object_present = (k > 0.0f);
    s_sim.p.object_k       = k;
    s_sim.p.object_angle   = s_dir * angle;
    /* A spring with little damping: the plant's default damper alone would put 0.06 Nm on the rotor at the
     * instant of touching, more than half of what the motor has, whatever the stiffness. */
    s_sim.p.object_c       = 0.002f;
    Cmd("close");
    gripper_state_t st = RunUntilState(GRIPPER_HOLD, 6000);
    CHECK_MSG(st == GRIPPER_HOLD, "state=%s msg=%s", Gripper_StateName(st), g_app.gripper.status.message);
    for (int n = 0; n < 40; n++) { HostHal_RunMs(5); App_Step(); Drain(); }
    const gripper_status_t *gs = Gripper_Status(&g_app.gripper);
    r.cls       = gs->object_class;
    r.reading   = gs->compliance.relative_compliance;
    r.valid     = gs->compliance.valid;
    r.no_object = gs->no_object;
    r.stop_at   = s_dir * s_sim.theta_m;
    Cmd("release");
    CHECK(RunUntilState(GRIPPER_OPEN, 6000) == GRIPPER_OPEN);
    s_sim.p.object_present = false;
    return r;
}

/* Enable, home, and with a map the learning pass. Returns with the gripper open. */
static void StartUp(bool with_map)
{
    SetupBumpApp(with_map);
    Cmd("enable");
    CHECK(RunUntilState(GRIPPER_OPEN, 2000) == GRIPPER_OPEN);
    Cmd("home");
    CHECK(RunUntilState(GRIPPER_HOMING, 50) == GRIPPER_HOMING);
    CHECK(RunUntilState(GRIPPER_OPEN, 4000) == GRIPPER_OPEN);
    if (!with_map)
    {
        return;
    }
    /* The first close is the learning pass: it runs to the end, learns and opens again by itself. */
    CHECK(!Motor_FrictionMapValid(&g_app.motor));
    Cmd("close");
    CHECK(RunUntilState(GRIPPER_APPROACH, 50) == GRIPPER_APPROACH);
    CHECK(g_app.gripper.learning);
    CHECK_MSG(strstr(g_app.gripper.status.message, "learning") != NULL, "msg=%s", g_app.gripper.status.message);
    bool saw_hold = false;
    gripper_state_t st = GRIPPER_APPROACH;
    for (uint32_t t = 0; t < 8000u && st != GRIPPER_OPEN; t += 5u)
    {
        HostHal_RunMs(5); App_Step(); Drain();
        st = g_app.gripper.state;
        if (st == GRIPPER_HOLD) { saw_hold = true; }
    }
    CHECK_MSG(st == GRIPPER_OPEN, "state=%s msg=%s", Gripper_StateName(st), g_app.gripper.status.message);
    CHECK(!saw_hold);
    CHECK(Motor_FrictionMapValid(&g_app.motor));
    CHECK(!g_app.gripper.learning);
}

typedef struct { float soft_lo, soft_hi, rigid_hi, squeeze_lo, squeeze_hi; int soft_ok, rigid_ok; } bump_result_t;

/* A soft and a stiff object, each met at four places within the friction period. */
static bump_result_t BumpRun(bool with_map)
{
    bump_result_t out = { 1.0e9f, 0.0f, 0.0f, 1.0e9f, 0.0f, 0, 0 };
    StartUp(with_map);
    if (with_map)
    {
        const friction_map_t *fm = &g_app.motor.fmap;
        float lo = 10.0f, hi = -10.0f;
        for (int32_t k = fm->first; k <= fm->last; k++)
        {
            float v = 0.001f * (float) fm->base_mrad[k];
            if (v < lo) { lo = v; }
            if (v > hi) { hi = v; }
        }
        /* The bump is in the map, and the map holds nothing absurd. */
        CHECK_MSG((hi - lo) > 0.3f, "learned level %g..%g", (double) lo, (double) hi);
        CHECK_MSG((hi < 0.8f) && (lo > -0.2f), "learned level %g..%g", (double) lo, (double) hi);
        CHECK_MSG(fm->learned > AG_FRICTION_MAP_BINS / 2u, "%u bins learned", (unsigned) fm->learned);
    }

    /* An empty close still runs to the end. */
    grip_t e = GripOnce(0.0f, 0.0f);
    CHECK_MSG(e.no_object, "an empty close stopped at %g rad", (double) e.stop_at);

    for (int n = 0; n < 4; n++)
    {
        float angle = 0.60f + 0.25f * BUMP_PERIOD * (float) n;
        grip_t soft  = GripOnce(0.3f, angle);
        grip_t rigid = GripOnce(60.0f, angle);
        float squeeze = soft.stop_at - angle;                /* how far the soft object was pressed in */
        if (soft.cls == AG_OBJECT_SOFT)   { out.soft_ok++; }
        if (rigid.cls == AG_OBJECT_RIGID) { out.rigid_ok++; }
        if (soft.reading < out.soft_lo)   { out.soft_lo = soft.reading; }
        if (soft.reading > out.soft_hi)   { out.soft_hi = soft.reading; }
        if (rigid.reading > out.rigid_hi) { out.rigid_hi = rigid.reading; }
        if (squeeze < out.squeeze_lo)     { out.squeeze_lo = squeeze; }
        if (squeeze > out.squeeze_hi)     { out.squeeze_hi = squeeze; }
        CHECK(!soft.no_object && !rigid.no_object);
        CHECK_MSG(fabsf(rigid.stop_at - angle) < 0.02f, "stiff object at %g, stopped at %g", (double) angle, (double) rigid.stop_at);
    }
    return out;
}

static void BumpTest(void)
{
    bump_result_t plain = BumpRun(false);
    bump_result_t mapped = BumpRun(true);

    /* With the map every verdict is right wherever in the friction period the object is met, and the two kinds
     * are far apart. */
    CHECK_MSG(mapped.soft_ok == 4, "soft object classed soft %d times of 4 (readings %g..%g)", mapped.soft_ok,
              (double) mapped.soft_lo, (double) mapped.soft_hi);
    CHECK_MSG(mapped.rigid_ok == 4, "stiff object classed rigid %d times of 4 (largest reading %g)", mapped.rigid_ok,
              (double) mapped.rigid_hi);
    CHECK_MSG(mapped.soft_lo > 2.0f * g_app.cfg.grip.compliance_soft_threshold, "smallest soft reading %g against a limit of %g",
              (double) mapped.soft_lo, (double) g_app.cfg.grip.compliance_soft_threshold);
    CHECK_MSG(mapped.rigid_hi < g_app.cfg.grip.compliance_rigid_threshold, "largest stiff reading %g", (double) mapped.rigid_hi);
    /* The soft object is pressed in by about the same amount wherever it is met; without the map that depends
     * on where the bump happens to be (it is stopped early on the rising side, late elsewhere). */
    CHECK_MSG(mapped.squeeze_hi < 1.5f * mapped.squeeze_lo, "squeeze with the map %g..%g rad", (double) mapped.squeeze_lo,
              (double) mapped.squeeze_hi);
    CHECK_MSG((plain.squeeze_hi / plain.squeeze_lo) > (mapped.squeeze_hi / mapped.squeeze_lo),
              "squeeze without the map %g..%g, with it %g..%g", (double) plain.squeeze_lo, (double) plain.squeeze_hi,
              (double) mapped.squeeze_lo, (double) mapped.squeeze_hi);
    /* Without it the same soft object comes out closer to the limit somewhere in the period. */
    CHECK_MSG(plain.soft_lo < mapped.soft_lo, "smallest soft reading without the map %g, with it %g",
              (double) plain.soft_lo, (double) mapped.soft_lo);
}

/**
 * The settings the geared finger uses [bench 2026-11-25]: a slower average, and a started measurement dropped
 * only when that average is back on the learned level. On the bench the estimate ripples by 0.1 rad while the
 * gears turn and a sponge holds the excess near the start level for 3 rad of travel; every dip restarted the
 * window and the sponge read like a block. The plant here has no such ripple (its detent torque is tied to
 * the rotor and upsets the learning pass itself), so this only shows that the verdicts on the friction bump
 * stay right with these settings; the case for them is the replay of the bench traces in the log.
 */
static void SteadyWindowTest(float dir)
{
    s_dir       = dir;
    s_drop_frac = 1.0f;
    s_lpf_hz    = 50.0f;
    bump_result_t steady = BumpRun(true);
    s_dir       = 1.0f;
    s_drop_frac = 0.5f;
    s_lpf_hz    = 160.0f;
    CHECK_MSG(steady.soft_ok == 4, "soft object classed soft %d times of 4 (readings %g..%g)", steady.soft_ok,
              (double) steady.soft_lo, (double) steady.soft_hi);
    CHECK_MSG(steady.rigid_ok == 4, "stiff object classed rigid %d times of 4 (largest reading %g)", steady.rigid_ok,
              (double) steady.rigid_hi);
    /* Mirrored, the objects meet the friction bump at other places and the smallest soft reading is 0.23 rad/A
     * instead of 0.3 and more: still well clear of the limit of 0.15. */
    CHECK_MSG(steady.soft_lo > 1.3f * g_app.cfg.grip.compliance_soft_threshold, "smallest soft reading %g",
              (double) steady.soft_lo);
}

/* ---- when a map is learned, kept and dropped ------------------------------------------------------------------- */
static void RulesTest(void)
{
    /* Learning with something in the jaws: stopped, nothing held, nothing learned, opened again. */
    SetupBumpApp(true);
    Cmd("enable");
    CHECK(RunUntilState(GRIPPER_OPEN, 2000) == GRIPPER_OPEN);
    Cmd("home");
    CHECK(RunUntilState(GRIPPER_OPEN, 4000) == GRIPPER_OPEN);
    s_sim.p.object_present = true;
    s_sim.p.object_k       = 60.0f;
    s_sim.p.object_angle   = 0.70f;
    s_sim.p.object_c       = 0.002f;
    HostHal_RunMs(100); App_Step(); Drain();
    float theta_start = s_sim.theta_m;
    Cmd("close");
    CHECK(RunUntilState(GRIPPER_APPROACH, 50) == GRIPPER_APPROACH);
    CHECK(g_app.gripper.learning);
    bool  saw_hold = false, saw_release = false;
    float theta_max = theta_start;
    gripper_state_t st = GRIPPER_APPROACH;
    for (uint32_t t = 0; t < 8000u && st != GRIPPER_OPEN; t += 5u)
    {
        HostHal_RunMs(5); App_Step(); Drain();
        st = g_app.gripper.state;
        if ((st == GRIPPER_HOLD) || (st == GRIPPER_CONTACT)) { saw_hold = true; }
        if (st == GRIPPER_RELEASE) { saw_release = true; }
        if (s_sim.theta_m > theta_max) { theta_max = s_sim.theta_m; }
    }
    /* It stopped on the object, held nothing, and went back to where it started by itself. */
    CHECK_MSG(st == GRIPPER_OPEN, "state=%s msg=%s", Gripper_StateName(st), g_app.gripper.status.message);
    CHECK(saw_release && !saw_hold);
    CHECK_MSG(fabsf(theta_max - 0.70f) < 0.03f, "went as far as %g, object at 0.70", (double) theta_max);
    CHECK_MSG(fabsf(s_sim.theta_m - theta_start) < 0.05f, "back at %g, started at %g", (double) s_sim.theta_m, (double) theta_start);
    CHECK(!Motor_FrictionMapValid(&g_app.motor));
    CHECK(!Motor_FrictionMapLearning(&g_app.motor));
    CHECK(Gripper_Status(&g_app.gripper)->object_class == AG_OBJECT_UNKNOWN);
    /* The next close, jaws empty, learns. */
    s_sim.p.object_present = false;
    Cmd("close");
    CHECK(RunUntilState(GRIPPER_APPROACH, 50) == GRIPPER_APPROACH);
    CHECK(g_app.gripper.learning);
    CHECK(RunUntilState(GRIPPER_OPEN, 8000) == GRIPPER_OPEN);
    CHECK(Motor_FrictionMapValid(&g_app.motor));

    /* `fmap` says what it holds. */
    char tx[1024];
    Drain();
    Command_Execute(&g_app.command, "fmap");
    size_t n = HostHal_ReadTx(tx, sizeof(tx) - 1u);
    tx[n] = '\0';
    CHECK_MSG(strstr(tx, "ok fmap on=1 auto=1 valid=1") != NULL, "tx=%.160s", tx);
    CHECK_MSG(strstr(tx, " max=") != NULL, "tx=%.160s", tx);

    /* A close at another current is another move: the map is dropped and that close learns again. */
    Cmd("set approach_i 0.5");
    Cmd("close");
    CHECK(RunUntilState(GRIPPER_APPROACH, 50) == GRIPPER_APPROACH);
    CHECK(g_app.gripper.learning);
    CHECK(RunUntilState(GRIPPER_OPEN, 8000) == GRIPPER_OPEN);
    CHECK(Motor_FrictionMapValid(&g_app.motor));
    Cmd("close");                                        /* same settings: an ordinary close */
    CHECK(RunUntilState(GRIPPER_APPROACH, 50) == GRIPPER_APPROACH);
    CHECK(!g_app.gripper.learning);
    CHECK(RunUntilState(GRIPPER_HOLD, 6000) == GRIPPER_HOLD);
    CHECK(Gripper_Status(&g_app.gripper)->no_object);
    Cmd("release");
    CHECK(RunUntilState(GRIPPER_OPEN, 6000) == GRIPPER_OPEN);

    /* `learn` asks for a new pass; it is refused anywhere but open. */
    Cmd("learn");
    CHECK(!Motor_FrictionMapValid(&g_app.motor));
    Cmd("close");
    CHECK(RunUntilState(GRIPPER_APPROACH, 50) == GRIPPER_APPROACH);
    CHECK(g_app.gripper.learning);
    Drain();
    Command_Execute(&g_app.command, "learn");
    n = HostHal_ReadTx(tx, sizeof(tx) - 1u);
    tx[n] = '\0';
    CHECK_MSG(strstr(tx, "err learn") != NULL, "tx=%.120s", tx);
    CHECK(RunUntilState(GRIPPER_OPEN, 8000) == GRIPPER_OPEN);
    CHECK(Motor_FrictionMapValid(&g_app.motor));

    /* Disabling the stage lets the rotor go: the map goes with it. */
    Cmd("disable");
    CHECK(RunUntilState(GRIPPER_DISABLED, 200) == GRIPPER_DISABLED);
    CHECK(!Motor_FrictionMapValid(&g_app.motor));
    Cmd("enable");
    CHECK(RunUntilState(GRIPPER_OPEN, 2000) == GRIPPER_OPEN);
    CHECK(!Motor_FrictionMapValid(&g_app.motor));

    /* Switched off, nothing is learned and a close is an ordinary close. */
    Cmd("set fmap 0");
    Cmd("home");
    CHECK(RunUntilState(GRIPPER_OPEN, 4000) == GRIPPER_OPEN);
    Cmd("close");
    CHECK(RunUntilState(GRIPPER_APPROACH, 50) == GRIPPER_APPROACH);
    CHECK(!g_app.gripper.learning);
    CHECK(RunUntilState(GRIPPER_HOLD, 6000) == GRIPPER_HOLD);
    CHECK(!Motor_FrictionMapValid(&g_app.motor));
    CHECK(Fault_Get() == 0u);
}

/* ---- home of the session ------------------------------------------------------------------------------------------ */
/* A mechanism that holds the rotor while the stage is off (mechanics.session_home): the first enable after a
 * reset defines home; an enable after a fault in the middle of the travel keeps that home, brings the jaw back
 * to it and keeps the friction map. Without the option the position found at each enable is the new home. */
static void SessionHomeTest(bool session_home)
{
    SetupBumpApp(true);
    g_app.cfg.mechanics.session_home = session_home ? 1.0f : 0.0f;
    s_sim.p.bump_phase_rad = 0.5f * BUMP_PERIOD;               /* no homing here: the jaw starts between two peaks */
    Cmd("enable");
    CHECK(RunUntilState(GRIPPER_OPEN, 2000) == GRIPPER_OPEN);
    for (int n = 0; n < 40; n++) { HostHal_RunMs(5); App_Step(); Drain(); }
    float theta_home = s_sim.theta_m;
    CHECK(g_app.gripper.session_home_set);

    Cmd("close");                                              /* learning pass, opens again by itself */
    CHECK(RunUntilState(GRIPPER_APPROACH, 50) == GRIPPER_APPROACH);
    CHECK(RunUntilState(GRIPPER_OPEN, 8000) == GRIPPER_OPEN);
    CHECK(Motor_FrictionMapValid(&g_app.motor));
    CHECK_MSG(fabsf(s_sim.theta_m - theta_home) < 0.05f, "back at %g, home %g", (double) s_sim.theta_m, (double) theta_home);

    Cmd("close");                                              /* runs to the end and holds there */
    CHECK(RunUntilState(GRIPPER_HOLD, 6000) == GRIPPER_HOLD);
    float theta_closed = s_sim.theta_m;
    CHECK(theta_closed - theta_home > 1.0f);

    HostHal_SetHwOvercurrent(true);                            /* the stage trips with the jaw closed */
    HostHal_RunMs(20);
    App_Step();
    CHECK(g_app.gripper.state == GRIPPER_FAULT);
    HostHal_SetHwOvercurrent(false);
    Cmd("clear_fault");
    CHECK(RunUntilState(GRIPPER_DISABLED, 200) == GRIPPER_DISABLED);
    CHECK(Motor_FrictionMapValid(&g_app.motor) == session_home);

    Cmd("enable");
    bool saw_release = false;
    gripper_state_t st = GRIPPER_DISABLED;
    for (uint32_t t = 0; t < 8000u && st != GRIPPER_OPEN; t += 5u)
    {
        HostHal_RunMs(5); App_Step(); Drain();
        st = g_app.gripper.state;
        if (st == GRIPPER_RELEASE) { saw_release = true; }
    }
    CHECK(st == GRIPPER_OPEN);
    for (int n = 0; n < 40; n++) { HostHal_RunMs(5); App_Step(); Drain(); }
    float finger = Gripper_FingerAngle(&g_app.gripper, g_app.gripper.ms.mech_angle_cmd_rad);
    if (session_home)
    {
        /* Home is where the first enable put it; the jaw went back there and the map is still good. */
        CHECK(saw_release);
        CHECK_MSG(fabsf(s_sim.theta_m - theta_home) < 0.05f, "jaw at %g, home %g", (double) s_sim.theta_m, (double) theta_home);
        CHECK_MSG(fabsf(finger) < 0.01f, "finger angle %g at home", (double) finger);
        CHECK(Motor_FrictionMapValid(&g_app.motor));
        Cmd("close");
        CHECK(RunUntilState(GRIPPER_APPROACH, 50) == GRIPPER_APPROACH);
        CHECK(!g_app.gripper.learning);
        CHECK(RunUntilState(GRIPPER_HOLD, 6000) == GRIPPER_HOLD);
        CHECK(Gripper_Status(&g_app.gripper)->no_object);
        CHECK_MSG(fabsf(s_sim.theta_m - theta_closed) < 0.05f, "closed at %g, before %g", (double) s_sim.theta_m, (double) theta_closed);
        Cmd("release");
        CHECK(RunUntilState(GRIPPER_OPEN, 6000) == GRIPPER_OPEN);

            /* `jog` moves the jaw and calls the new place home; the map goes, since it no longer lines up. */
        float before = s_sim.theta_m;
        Cmd("jog 0.3");
        CHECK(RunUntilState(GRIPPER_RELEASE, 50) == GRIPPER_RELEASE);
        CHECK(RunUntilState(GRIPPER_OPEN, 6000) == GRIPPER_OPEN);
        for (int n = 0; n < 40; n++) { HostHal_RunMs(5); App_Step(); Drain(); }
        CHECK_MSG(fabsf((s_sim.theta_m - before) - 0.3f) < 0.03f, "moved %g for a jog of 0.3", (double) (s_sim.theta_m - before));
        CHECK_MSG(fabsf(Gripper_FingerAngle(&g_app.gripper, g_app.gripper.ms.mech_angle_cmd_rad)) < 0.01f, "finger %g",
                  (double) Gripper_FingerAngle(&g_app.gripper, g_app.gripper.ms.mech_angle_cmd_rad));
        CHECK(!Motor_FrictionMapValid(&g_app.motor));
        Cmd("jog -0.3");
        CHECK(RunUntilState(GRIPPER_OPEN, 6000) == GRIPPER_OPEN);
        for (int n = 0; n < 40; n++) { HostHal_RunMs(5); App_Step(); Drain(); }
        CHECK_MSG(fabsf(s_sim.theta_m - before) < 0.03f, "back at %g, was %g", (double) s_sim.theta_m, (double) before);
        Drain();
        Command_Execute(&g_app.command, "jog 99");
        {
            char tx[256];
            size_t n = HostHal_ReadTx(tx, sizeof(tx) - 1u);
            tx[n] = '\0';
            CHECK_MSG(strstr(tx, "err jog") != NULL, "tx=%.100s", tx);
        }
        Cmd("close");                                          /* home moved: this close learns again */
        CHECK(RunUntilState(GRIPPER_APPROACH, 50) == GRIPPER_APPROACH);
        CHECK(g_app.gripper.learning);
        CHECK(RunUntilState(GRIPPER_OPEN, 8000) == GRIPPER_OPEN);
        CHECK(Motor_FrictionMapValid(&g_app.motor));

        /* Disabled and enabled again at home: nothing moves. */
        Cmd("disable");
        CHECK(RunUntilState(GRIPPER_DISABLED, 200) == GRIPPER_DISABLED);
        Cmd("enable");
        saw_release = false;
        st = GRIPPER_DISABLED;
        for (uint32_t t = 0; t < 4000u && st != GRIPPER_OPEN; t += 5u)
        {
            HostHal_RunMs(5); App_Step(); Drain();
            st = g_app.gripper.state;
            if (st == GRIPPER_RELEASE) { saw_release = true; }
        }
        CHECK(st == GRIPPER_OPEN);
        CHECK(!saw_release);
        CHECK_MSG(strstr(g_app.gripper.status.message, "kept") != NULL, "msg=%s", g_app.gripper.status.message);
        CHECK(Motor_FrictionMapValid(&g_app.motor));
    }
    else
    {
        /* The old rule: the jaw stays closed and that place is called open from now on. */
        CHECK(!saw_release);
        CHECK_MSG(fabsf(s_sim.theta_m - theta_closed) < 0.05f, "jaw at %g", (double) s_sim.theta_m);
        CHECK_MSG(fabsf(finger) < 0.01f, "finger angle %g", (double) finger);
        CHECK(!Motor_FrictionMapValid(&g_app.motor));
    }
    CHECK(Fault_Get() == 0u);
}

void Test_FrictionMap(void)
{
    TEST_SUITE("session home: kept across a fault");
    SessionHomeTest(true);
    TEST_SUITE("session home: off, every enable is a new home");
    SessionHomeTest(false);
    TEST_SUITE("friction_map: the table");
    TableTest();
    TEST_SUITE("friction_map: soft and stiff objects on a mechanism with a friction bump");
    BumpTest();
    TEST_SUITE("friction_map: window dropped only back on the learned level");
    SteadyWindowTest(1.0f);
    TEST_SUITE("friction_map: the same on a mechanism that closes with negative rotation");
    SteadyWindowTest(-1.0f);
    TEST_SUITE("friction_map: when the map is learned, kept and dropped");
    RulesTest();
}
