/**
 * Full application on the simulated plant: enable, home against the stop, close onto an object, detect contact,
 * grip, probe compliance, hold, release; fault path through the command interface.
 */
#include "ag_test.h"
#include "app.h"
#include "system/fault_manager.h"
#include "hal_host.h"
#include "motor/contact_trace.h"

static sim_motor_t s_sim;

static void SetupApp(float object_k, bool object_present)
{
    App_Init();
    /* Make the plant known to the firmware the way a characterised motor would be. */
    g_app.cfg.motor.kt_nm_per_a = 0.165f;
    g_app.cfg.motor.params_verified = true;
    g_app.cfg.motor.flux_linkage_wb = 0.0f;
    g_app.cfg.control.observer_gamma = 0.0f;
    g_app.cfg.current_sense.shunt_power_rating_w = 1.0f;
    g_app.cfg.mechanics.geometry_verified = true;
    g_app.cfg.mechanics.finger_max_angle_rad = 1.5f;
    g_app.cfg.limits.max_finger_angle_rad = 1.6f;
    Config_Derive(&g_app.cfg);
    Motor_Init(&g_app.motor, &g_app.cfg, 0.0f);   /* re-init with the new constants */
    Fault_Init();

    sim_params_t p;
    Sim_DefaultParams(&p, &g_app.cfg);
    p.object_present = object_present;
    p.object_angle   = 0.8f;           /* motor rad from the stop side */
    p.object_k       = object_k;
    p.stop_present   = true;
    p.stop_angle     = -0.25f;
    Sim_Init(&s_sim, &g_app.cfg, &p);
    HostHal_AttachSim(&s_sim);
}

static char s_tx[8192];

static void Drain(void)
{
    HostHal_ReadTx(s_tx, sizeof(s_tx));
}

static gripper_state_t RunUntilState(gripper_state_t target, uint32_t max_ms)
{
    for (uint32_t t = 0; t < max_ms; t += 5u)
    {
        HostHal_RunMs(5);
        App_Step();
        Drain();
        if (g_app.gripper.state == target)
        {
            return target;
        }
    }
    return g_app.gripper.state;
}

static void Cmd(const char *s)
{
    Drain();
    Command_Execute(&g_app.command, s);
}

static void CycleTest(float object_k, ag_object_class_t expected_class, bool check_class, float contact_tol)
{
    SetupApp(object_k, true);
    char tx[4096];

    Cmd("enable");
    CHECK(RunUntilState(GRIPPER_OPEN, 2000) == GRIPPER_OPEN);
    CHECK(Fault_Get() == 0u);
    CHECK(!g_app.gripper.homed);

    Cmd("home");
    CHECK(RunUntilState(GRIPPER_HOMING, 50) == GRIPPER_HOMING);
    CHECK(RunUntilState(GRIPPER_OPEN, 4000) == GRIPPER_OPEN);
    CHECK_MSG(g_app.gripper.homed, "msg=%s", g_app.gripper.status.message);
    /* The stop is at -0.25 rad; after homing the motor angle reference is zero there (within a load angle). */
    CHECK_NEAR(s_sim.theta_m, -0.25f + g_app.cfg.grip.homing_backoff_rad, 0.08);
    /* Frame offset between the firmware's motor angle and the plant (static, unloaded: rotor on the field). */
    HostHal_RunMs(200);
    App_Step();
    float frame_offset = g_app.gripper.ms.mech_angle_cmd_rad - s_sim.theta_m;
    float object_finger_angle = Gripper_FingerAngle(&g_app.gripper, 0.8f + frame_offset);

    Cmd("close");
    CHECK(RunUntilState(GRIPPER_APPROACH, 50) == GRIPPER_APPROACH);
    gripper_state_t st = RunUntilState(GRIPPER_CONTACT, 3000);
    CHECK_MSG(st == GRIPPER_CONTACT || st == GRIPPER_GRIP || st == GRIPPER_HOLD, "state=%s msg=%s", Gripper_StateName(st), g_app.gripper.status.message);
    CHECK(!g_app.gripper.status.no_object);
    /* Contact position within tolerance of the real object surface (a soft object yields before it shows). */
    float contact_err = g_app.gripper.status.contact_finger_angle_rad - object_finger_angle;
    CHECK_MSG(contact_err > -0.06f && contact_err < contact_tol,
              "contact at %g, object at %g (sim rotor at %g, offset %g)", (double) g_app.gripper.status.contact_finger_angle_rad,
              (double) object_finger_angle, (double) s_sim.theta_m, (double) frame_offset);

    st = RunUntilState(GRIPPER_HOLD, 3000);
    CHECK_MSG(st == GRIPPER_HOLD, "state=%s msg=%s", Gripper_StateName(st), g_app.gripper.status.message);
    HostHal_RunMs(300);
    App_Step();
    /* The grip must come to rest: HOLD with no re-load pending for a full second. On the bench (2026-11-22) the
     * compliance probe ran again after every re-load, its current step asked for another re-load, and HOLD and
     * GRIP alternated for ever. */
    uint32_t rest_ms = 0u;
    for (uint32_t t = 0; t < 8000u && rest_ms < 1000u; t += 5u)
    {
        HostHal_RunMs(5); App_Step(); Drain();
        rest_ms = ((g_app.gripper.state == GRIPPER_HOLD) && !g_app.gripper.reload_requested) ? rest_ms + 5u : 0u;
    }
    CHECK_MSG(rest_ms >= 1000u, "never settled in HOLD: state=%s msg=%s", Gripper_StateName(g_app.gripper.state),
              g_app.gripper.status.message);
    const gripper_status_t *gs = Gripper_Status(&g_app.gripper);
    CHECK(gs->hold_current_a > 0.0f);
    CHECK(s_sim.object_force_proxy > 0.0f);
    CHECK(fabsf(s_sim.omega_m) < 0.3f);
    if (check_class)
    {
        CHECK_MSG(gs->object_class == expected_class, "class=%s rel=%g measured=%g kf=%g vs_vec=%g delta_e=%g probe_delta=%g tracked=%g true_delta=%g steps=%u",
                  Compliance_ClassName(gs->object_class), (double) gs->compliance.relative_compliance,
                  (double) gs->compliance.measured_compliance, (double) gs->compliance.field_stiffness,
                  (double) g_app.gripper.comp.vs_vector, (double) g_app.gripper.comp.delta_e_rad,
                  (double) g_app.gripper.comp.delta_t, (double) gs->load_angle_est_rad,
                  (double) Sim_LoadAngle(&s_sim, g_app.gripper.ms.angle_cmd_rad), (unsigned) gs->load_steps);
    }
    /* The standstill tracker must agree with the plant's load angle within the seed uncertainty (~0.45 rad e). */
    CHECK_MSG(fabsf(gs->load_angle_est_rad - Sim_LoadAngle(&s_sim, g_app.gripper.ms.angle_cmd_rad)) < 0.45f,
              "tracked=%g true=%g steps=%u", (double) gs->load_angle_est_rad,
              (double) Sim_LoadAngle(&s_sim, g_app.gripper.ms.angle_cmd_rad), (unsigned) gs->load_steps);
    CHECK(gs->force.source == AG_FORCE_SOURCE_ESTIMATED || gs->force.source == AG_FORCE_SOURCE_NONE);
    CHECK_MSG(Fault_Get() == 0u, "faults=0x%lx", (unsigned long) Fault_Get());

    /* Different current -> different force (MVP item 8). */
    float f_lo = s_sim.object_force_proxy;
    /* A current change on a compliant object triggers a re-load (GRIP) that may chain once; wait until the
     * gripper has been in HOLD with nothing pending for 500 ms. */
    Cmd("set_current 1.2");
    uint32_t settled_ms = 0u;
    for (uint32_t t = 0; t < 12000u && settled_ms < 500u; t += 5u)
    {
        HostHal_RunMs(5); App_Step(); Drain();
        settled_ms = ((g_app.gripper.state == GRIPPER_HOLD) && !g_app.gripper.reload_requested) ? settled_ms + 5u : 0u;
    }
    CHECK_MSG(settled_ms >= 500u, "state=%s msg=%s steps=%u", Gripper_StateName(g_app.gripper.state),
              g_app.gripper.status.message, (unsigned) gs->load_steps);
    CHECK_MSG(s_sim.object_force_proxy > f_lo * 1.1f, "f_lo=%g f_hi=%g state=%s msg=%s tracked=%g true=%g steps=%u", (double) f_lo,
              (double) s_sim.object_force_proxy, Gripper_StateName(g_app.gripper.state), g_app.gripper.status.message,
              (double) gs->load_angle_est_rad, (double) Sim_LoadAngle(&s_sim, g_app.gripper.ms.angle_cmd_rad), (unsigned) gs->load_steps);
    CHECK_NEAR(gs->hold_current_a, 1.2f, 1e-3);
    Cmd("status");
    size_t n = HostHal_ReadTx(tx, sizeof(tx));
    CHECK_MSG(n > 0u && strstr(tx, "state=HOLD") != NULL, "tx=%.120s", tx);

    Cmd("release");
    CHECK(RunUntilState(GRIPPER_RELEASE, 50) == GRIPPER_RELEASE);
    CHECK(RunUntilState(GRIPPER_OPEN, 4000) == GRIPPER_OPEN);
    CHECK(s_sim.object_force_proxy == 0.0f);
    /* open angle is relative to the home stop at sim -0.25 */
    CHECK_MSG(fabsf(s_sim.theta_m - (g_app.cfg.grip.open_angle_rad - 0.25f)) < 0.08f, "theta=%g msg=%s",
              (double) s_sim.theta_m, g_app.gripper.status.message);
    CHECK(Fault_Get() == 0u);
}

/**
 * Hold-after-contact with the object judged from the load rise during the approach (the mode used on motors whose
 * flux is too small for the standstill tracker): no GRIP phase at all, HOLD is reached and kept, the class comes
 * out right for a stiff and for a yielding object.
 */
static float DynamicModeTest(float object_k, ag_object_class_t expected_class)
{
    SetupApp(object_k, true);
    g_app.cfg.grip.hold_after_contact         = true;
    g_app.cfg.grip.compliance_probe_enabled   = false;
    g_app.cfg.grip.dynamic_compliance_enabled = true;
    /* Direct drive at 3 rad/s: a stiff object still reads about 0.08 rad/A, because the field keeps moving for
     * the few milliseconds the estimator needs to see the stall. The band between the classes is narrow
     * here; behind a reduction the object's travel at the motor grows with the ratio and the floor does not. */
    g_app.cfg.grip.compliance_rigid_threshold = 0.12f;
    g_app.cfg.grip.compliance_soft_threshold  = 0.15f;

    Cmd("enable");
    CHECK(RunUntilState(GRIPPER_OPEN, 2000) == GRIPPER_OPEN);
    Cmd("home");
    CHECK(RunUntilState(GRIPPER_HOMING, 50) == GRIPPER_HOMING);
    CHECK(RunUntilState(GRIPPER_OPEN, 4000) == GRIPPER_OPEN);
    CHECK(g_app.gripper.homed);

    Cmd("close");
    bool saw_grip = false;
    bool saw_contact = false;
    uint32_t hold_ms = 0u;
    for (uint32_t t = 0; t < 6000u && hold_ms < 1500u; t += 5u)
    {
        HostHal_RunMs(5); App_Step(); Drain();
        if (g_app.gripper.state == GRIPPER_GRIP)    { saw_grip = true; }
        if (g_app.gripper.state == GRIPPER_CONTACT) { saw_contact = true; }
        hold_ms = (g_app.gripper.state == GRIPPER_HOLD) ? hold_ms + 5u : 0u;
    }
    const gripper_status_t *gs = Gripper_Status(&g_app.gripper);
    CHECK_MSG(hold_ms >= 1500u, "state=%s msg=%s", Gripper_StateName(g_app.gripper.state), gs->message);
    CHECK(saw_contact);
    CHECK(!saw_grip);                               /* no quasi-static loading, no probe */
    CHECK(!gs->no_object);
    CHECK(!g_app.gripper.reload_requested);
    CHECK_MSG(gs->compliance.valid, "rise not captured: travel=%g d0=%g d1=%g", (double) g_app.motor.latch_rise_travel_rad,
              (double) g_app.motor.latch_rise_delta0, (double) g_app.motor.latch_rise_delta1);
    CHECK_MSG(gs->object_class == expected_class, "class=%s relative=%g rad/A (field travel %g rad, d0=%g d1=%g)",
              Compliance_ClassName(gs->object_class), (double) gs->compliance.relative_compliance,
              (double) g_app.motor.latch_rise_travel_rad, (double) g_app.motor.latch_rise_delta0,
              (double) g_app.motor.latch_rise_delta1);
    CHECK(s_sim.object_force_proxy > 0.0f);         /* the object is being pressed */

    /* The contact trace kept this event: a frozen slot whose ring wrapped (the approach lasts longer than the
     * window), exactly CTRACE_POST samples after the latch, a hit flag just before it, and an encoder count that
     * was moving before the latch. The homing latch against the stop took the slot before it. */
    CHECK(g_contact_trace.magic == CTRACE_MAGIC);
    CHECK_MSG(g_contact_trace.used == 2u, "used=%u", (unsigned) g_contact_trace.used);
    if (g_contact_trace.used >= 1u)
    {
        const ctrace_slot_t *slot = &g_contact_trace.slot[g_contact_trace.used - 1u];
        CHECK(slot->done == 1u);
        CHECK(slot->count == CTRACE_LEN);
        CHECK(slot->direction == 1);
        uint32_t latched = 0u;
        bool hit_before = false;
        for (uint32_t k = 0; k < CTRACE_LEN; k++)
        {
            if (slot->s[k].flags & CTRACE_F_LATCHED) { latched++; }
        }
        for (uint32_t back = 1u; back <= 8u; back++)
        {
            const ctrace_sample_t *sample = &slot->s[(slot->latch_index + CTRACE_LEN - back) % CTRACE_LEN];
            if (sample->flags & (CTRACE_F_LOAD_HIT | CTRACE_F_STALL_HIT)) { hit_before = true; }
        }
        CHECK_MSG(latched == CTRACE_POST, "latched samples %u", (unsigned) latched);
        CHECK(hit_before);
        const ctrace_sample_t *oldest = &slot->s[slot->next];
        const ctrace_sample_t *at     = &slot->s[slot->latch_index];
        CHECK((int16_t) (uint16_t) (at->enc_raw - oldest->enc_raw) != 0);
        CHECK((int16_t) (uint16_t) (at->field_mrad - oldest->field_mrad) > 0);
    }
    CHECK(fabsf(s_sim.omega_m) < 0.3f);
    CHECK_NEAR(gs->hold_current_a, Adaptive_HoldCurrent(&g_app.cfg, gs->object_class), 1e-3);
    CHECK_MSG(Fault_Get() == 0u, "faults=0x%lx", (unsigned long) Fault_Get());

    Cmd("release");
    CHECK(RunUntilState(GRIPPER_OPEN, 4000) == GRIPPER_OPEN);
    return gs->compliance.relative_compliance;
}

/* Press the user button for 100 ms, then let go for 100 ms. */
static void PressButton(void)
{
    HostHal_SetButton(true);
    for (int k = 0; k < 20; k++) { HostHal_RunMs(5); App_Step(); Drain(); }
    HostHal_SetButton(false);
    for (int k = 0; k < 20; k++) { HostHal_RunMs(5); App_Step(); Drain(); }
}

/* One-button operation: enable, close, release, and fault clearing, each on one press. */
static void ButtonTest(void)
{
    SetupApp(60.0f, true);
    CHECK(g_app.gripper.state == GRIPPER_DISABLED);

    /* Contact bounce shorter than the debounce time does nothing. */
    HostHal_SetButton(true);
    for (int k = 0; k < 3; k++) { HostHal_RunMs(5); App_Step(); }
    HostHal_SetButton(false);
    for (int k = 0; k < 20; k++) { HostHal_RunMs(5); App_Step(); }
    CHECK(g_app.gripper.state == GRIPPER_DISABLED);

    PressButton();                                             /* DISABLED -> enable */
    CHECK(RunUntilState(GRIPPER_OPEN, 2000) == GRIPPER_OPEN);

    /* Holding the button down is one press, not a stream of them. */
    HostHal_SetButton(true);
    for (int k = 0; k < 200; k++) { HostHal_RunMs(5); App_Step(); Drain(); }
    CHECK(g_app.gripper.state == GRIPPER_APPROACH || g_app.gripper.state == GRIPPER_CONTACT ||
          g_app.gripper.state == GRIPPER_GRIP || g_app.gripper.state == GRIPPER_HOLD);   /* OPEN -> close, once */
    HostHal_SetButton(false);
    for (int k = 0; k < 20; k++) { HostHal_RunMs(5); App_Step(); Drain(); }   /* released for longer than the debounce */
    CHECK(RunUntilState(GRIPPER_HOLD, 6000) == GRIPPER_HOLD);
    /* LED1 is steady while closing or gripping: sampled over half a second it never goes dark. */
    bool led_dark = false;
    for (int k = 0; k < 100; k++) { HostHal_RunMs(5); App_Step(); Drain(); if (!HostHal_Led(0u)) { led_dark = true; } }
    CHECK(g_app.gripper.state == GRIPPER_HOLD || g_app.gripper.state == GRIPPER_GRIP);
    CHECK(!led_dark);

    /* Something in the way of the return move: the rotor must be stopped there, not ground past. The speed
     * floor is raised so that the "fast enough for the back-EMF" clause is false, as it is on the bench motor;
     * the reflex must then be armed by the time fallback. */
    g_app.cfg.motor.bemf_speed_floor_rad_s = 0.8f * g_app.cfg.grip.release_speed_rad_s * (float) g_app.cfg.motor.pole_pairs;
    s_sim.p.stop_angle = s_sim.theta_m - 0.35f;
    PressButton();                                             /* HOLD -> release */
    CHECK_MSG(g_app.gripper.state == GRIPPER_RELEASE || g_app.gripper.state == GRIPPER_OPEN, "state=%s msg=%s button=%d", Gripper_StateName(g_app.gripper.state), g_app.gripper.status.message, (int) g_app.button_state);
    CHECK(RunUntilState(GRIPPER_OPEN, 4000) == GRIPPER_OPEN);
    CHECK_MSG(strstr(g_app.gripper.status.message, "blocked") != NULL, "msg=%s", g_app.gripper.status.message);
    /* Stopped at the obstacle with the field still on the rotor: no pole was slipped. */
    CHECK_MSG(fabsf(s_sim.theta_m - s_sim.p.stop_angle) < 0.1f, "rotor %g, obstacle %g", (double) s_sim.theta_m, (double) s_sim.p.stop_angle);
    CHECK_MSG(fabsf(Sim_LoadAngle(&s_sim, g_app.gripper.ms.angle_cmd_rad)) < 2.6f, "load angle %g (a slipped pole would pass pi)",
              (double) Sim_LoadAngle(&s_sim, g_app.gripper.ms.angle_cmd_rad));
    bool led_seen_dark = false;                                 /* open again: LED1 is a heartbeat, not steady */
    for (int k = 0; k < 100; k++) { HostHal_RunMs(5); App_Step(); Drain(); if (!HostHal_Led(0u)) { led_seen_dark = true; } }
    CHECK(led_seen_dark);

    HostHal_SetHwOvercurrent(true);                            /* a fault ... */
    HostHal_RunMs(20);
    App_Step();
    CHECK(g_app.gripper.state == GRIPPER_FAULT);
    HostHal_SetHwOvercurrent(false);
    PressButton();                                             /* ... is cleared by a press */
    CHECK(RunUntilState(GRIPPER_DISABLED, 200) == GRIPPER_DISABLED);
    CHECK(Fault_Get() == 0u);
}

void Test_GripperSim(void)
{
    TEST_SUITE("gripper_sim: one-button operation");
    ButtonTest();
    TEST_SUITE("gripper_sim: hold after contact, object judged during the approach");
    float c_rigid = DynamicModeTest(60.0f, AG_OBJECT_RIGID);
    float c_soft  = DynamicModeTest(0.3f, AG_OBJECT_SOFT);
    CHECK_MSG(c_soft > 2.0f * c_rigid, "soft %g rad/A is not clearly above rigid %g rad/A", (double) c_soft, (double) c_rigid);

    TEST_SUITE("gripper_sim: rigid object");
    CycleTest(60.0f, AG_OBJECT_RIGID, true, 0.12f);
    TEST_SUITE("gripper_sim: soft object");
    CycleTest(0.3f, AG_OBJECT_SOFT, true, 0.40f);   /* a soft object yields ~0.2 rad before the load angle shows */

    TEST_SUITE("gripper_sim: no object / fault path");
    SetupApp(0.0f, false);
    Cmd("enable");
    CHECK(RunUntilState(GRIPPER_OPEN, 2000) == GRIPPER_OPEN);
    Cmd("home");
    CHECK(RunUntilState(GRIPPER_OPEN, 4000) == GRIPPER_OPEN);
    Cmd("close");
    gripper_state_t st = RunUntilState(GRIPPER_HOLD, 6000);
    CHECK_MSG(st == GRIPPER_HOLD, "state=%s msg=%s", Gripper_StateName(st), g_app.gripper.status.message);
    CHECK(g_app.gripper.status.no_object);

    /* Hardware over-current trip while holding -> FAULT, stage killed, clear_fault returns to DISABLED. */
    HostHal_SetHwOvercurrent(true);
    HostHal_RunMs(20);
    App_Step();
    CHECK(g_app.gripper.state == GRIPPER_FAULT);
    CHECK(HostHal_Killed());
    HostHal_SetHwOvercurrent(false);
    Cmd("clear_fault");
    CHECK(RunUntilState(GRIPPER_DISABLED, 100) == GRIPPER_DISABLED);
    CHECK(Fault_Get() == 0u);

    /* Command interface sanity */
    char tx[2048];
    HostHal_ReadTx(tx, sizeof(tx));
    Cmd("set_force 2");                           /* 2 N * 0.05 m / 0.165 Nm/A = 0.61 A */
    HostHal_ReadTx(tx, sizeof(tx));
    CHECK_MSG(strncmp(tx, "ok", 2) == 0, "tx=%.80s", tx);   /* Kt and geometry are 'verified' in this test */
    CHECK_NEAR(g_app.gripper.status.user_current_a, 0.606f, 0.01);
    Cmd("bogus");
    HostHal_ReadTx(tx, sizeof(tx));
    CHECK(strncmp(tx, "err", 3) == 0);
    Cmd("set motor_kt 0.2");
    HostHal_ReadTx(tx, sizeof(tx));
    CHECK(strncmp(tx, "ok", 2) == 0);
    CHECK_NEAR(g_app.cfg.motor.kt_nm_per_a, 0.2f, 1e-6);
    CHECK_NEAR(g_app.cfg.motor.flux_linkage_wb, 0.2f / 50.0f, 1e-6);
}
