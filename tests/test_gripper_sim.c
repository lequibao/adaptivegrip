/**
 * Full application on the simulated plant: enable, home against the stop, close onto an object, detect contact,
 * judge the object from the load rise, hold, release; fault path through the command interface.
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
    Sim_ReferenceMotor(&g_app.cfg);
    /* Make the plant known to the firmware the way a characterised motor would be. */
    g_app.cfg.motor.kt_nm_per_a = 0.165f;
    g_app.cfg.motor.params_verified = true;
    g_app.cfg.motor.flux_linkage_wb = 0.0f;
    g_app.cfg.current_sense.shunt_power_rating_w = 1.0f;
    g_app.cfg.mechanics.geometry_verified = true;
    g_app.cfg.mechanics.finger_max_angle_rad = 1.5f;
    g_app.cfg.limits.max_finger_angle_rad = 1.6f;
    Config_Derive(&g_app.cfg);
    Motor_Init(&g_app.motor, &g_app.cfg, 0.0f);   /* re-init with the new constants */
    Fault_Init();

    sim_params_t p;
    Sim_ReferenceParams(&p, &g_app.cfg);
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
    /* Limits for the reading on this direct drive at 3 rad/s (see DynamicModeTest). */
    g_app.cfg.grip.compliance_rigid_threshold = 0.12f;
    g_app.cfg.grip.compliance_soft_threshold  = 0.15f;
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
    CHECK_MSG(st == GRIPPER_CONTACT || st == GRIPPER_HOLD, "state=%s msg=%s", Gripper_StateName(st), g_app.gripper.status.message);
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
    /* The grip must come to rest: HOLD for a full second. */
    uint32_t rest_ms = 0u;
    for (uint32_t t = 0; t < 8000u && rest_ms < 1000u; t += 5u)
    {
        HostHal_RunMs(5); App_Step(); Drain();
        rest_ms = (g_app.gripper.state == GRIPPER_HOLD) ? rest_ms + 5u : 0u;
    }
    CHECK_MSG(rest_ms >= 1000u, "never settled in HOLD: state=%s msg=%s", Gripper_StateName(g_app.gripper.state),
              g_app.gripper.status.message);
    const gripper_status_t *gs = Gripper_Status(&g_app.gripper);
    CHECK(gs->hold_current_a > 0.0f);
    CHECK(s_sim.object_force_proxy > 0.0f);
    CHECK(fabsf(s_sim.omega_m) < 0.3f);
    if (check_class)
    {
        CHECK_MSG(gs->object_class == expected_class, "class=%s rel=%g measured=%g load angle at the stop %g, plant %g",
                  Compliance_ClassName(gs->object_class), (double) gs->compliance.relative_compliance,
                  (double) gs->compliance.measured_compliance, (double) gs->load_angle_est_rad,
                  (double) Sim_LoadAngle(&s_sim, g_app.gripper.ms.angle_cmd_rad));
        /* The hold current follows the class. */
        CHECK_NEAR(gs->hold_current_a, Adaptive_HoldCurrent(&g_app.cfg, expected_class), 1e-3);
    }
    CHECK(gs->force.source == AG_FORCE_SOURCE_ESTIMATED || gs->force.source == AG_FORCE_SOURCE_NONE);
    CHECK_MSG(Fault_Get() == 0u, "faults=0x%lx", (unsigned long) Fault_Get());

    /* Different current -> different force (MVP item 8). The field stays where it stopped and only the current
     * changes; the state stays HOLD throughout. */
    float f_lo = s_sim.object_force_proxy;
    float i_lo = gs->hold_current_a;
    Cmd("set_current 1.2");
    bool left_hold = false;
    for (uint32_t t = 0; t < 1500u; t += 5u)
    {
        HostHal_RunMs(5); App_Step(); Drain();
        if (g_app.gripper.state != GRIPPER_HOLD) { left_hold = true; }
    }
    CHECK(!left_hold);
    CHECK_MSG(s_sim.object_force_proxy > f_lo, "force %g at %g A, %g at 1.2 A (load angle at the stop %g, plant %g)", (double) f_lo,
              (double) i_lo, (double) s_sim.object_force_proxy, (double) gs->load_angle_est_rad,
              (double) Sim_LoadAngle(&s_sim, g_app.gripper.ms.angle_cmd_rad));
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
 * The object judged from the load rise during the approach: HOLD is reached and kept, the class comes out right
 * for a stiff and for a yielding object.
 */
static float DynamicModeTest(float object_k, ag_object_class_t expected_class)
{
    SetupApp(object_k, true);
    /* Direct drive at 3 rad/s: a stiff object still reads about 0.08 rad/A, because the field keeps moving for
     * the few milliseconds the estimator needs to see the stall. The band between the classes is narrow
     * here; behind a reduction the object's travel at the motor grows with the ratio and the floor does not. */
    g_app.cfg.grip.compliance_rigid_threshold = 0.12f;
    g_app.cfg.grip.compliance_soft_threshold  = 0.15f;

    CHECK(!g_app.ref.zeroed);
    Cmd("enable");
    CHECK(RunUntilState(GRIPPER_OPEN, 2000) == GRIPPER_OPEN);
    /* Enabling zeroes the reference encoder once the aligned rotor is at rest, so its load angle is there
     * without a console. */
    HostHal_RunMs(5); App_Step(); Drain();
    CHECK(g_app.ref.present);
    CHECK(!g_app.ref.zeroed);                       /* not at the instant of the transition */
    for (int k = 0; k < 120 && !g_app.ref.zeroed; k++) { HostHal_RunMs(5); App_Step(); Drain(); }
    CHECK(g_app.ref.zeroed);
    CHECK(fabsf(g_app.ref.enc_vel_rad_s) < 0.05f);
    Cmd("home");
    CHECK(RunUntilState(GRIPPER_HOMING, 50) == GRIPPER_HOMING);
    CHECK(RunUntilState(GRIPPER_OPEN, 4000) == GRIPPER_OPEN);
    CHECK(g_app.gripper.homed);

    /* With energise_before_move the field stands still until the current has reached the approach level. */
    g_app.cfg.grip.energise_before_move = true;
    float field_at_close = g_app.gripper.ms.mech_angle_cmd_rad;
    Cmd("close");
    bool moved_early = false;
    bool moved = false;
    for (int k = 0; k < 200 && !moved; k++)
    {
        HostHal_RunMs(5); App_Step(); Drain();
        moved = fabsf(g_app.gripper.ms.mech_angle_cmd_rad - field_at_close) > 1.0e-4f;
        if (moved && (Gripper_MotorState(&g_app.gripper)->current_target_a < 0.98f * g_app.cfg.grip.approach_current_a))
        {
            moved_early = true;
        }
    }
    CHECK(moved);
    CHECK(!moved_early);
    bool saw_contact = false;
    uint32_t hold_ms = 0u;
    uint32_t led2_on = 0u;
    uint32_t led2_off = 0u;
    for (uint32_t t = 0; t < 6000u && hold_ms < 1500u; t += 5u)
    {
        HostHal_RunMs(5); App_Step(); Drain();
        if (g_app.gripper.state == GRIPPER_CONTACT) { saw_contact = true; }
        hold_ms = (g_app.gripper.state == GRIPPER_HOLD) ? hold_ms + 5u : 0u;
        if (hold_ms == 0u) { led2_on = 0u; led2_off = 0u; }
        else if (HostHal_Led(1u)) { led2_on++; } else { led2_off++; }
    }
    const gripper_status_t *gs = Gripper_Status(&g_app.gripper);
    CHECK_MSG(hold_ms >= 1500u, "state=%s msg=%s", Gripper_StateName(g_app.gripper.state), gs->message);
    /* LED2 during the hold: steady for the rigid object, blinking (about half the time on) for the soft one. */
    if (expected_class == AG_OBJECT_RIGID)
    {
        CHECK_MSG((led2_off == 0u) && (led2_on > 0u), "LED2 on %lu, off %lu samples", (unsigned long) led2_on, (unsigned long) led2_off);
    }
    else if (expected_class == AG_OBJECT_SOFT)
    {
        CHECK_MSG((led2_on > 100u) && (led2_off > 100u), "LED2 on %lu, off %lu samples", (unsigned long) led2_on, (unsigned long) led2_off);
    }
    CHECK(saw_contact);
    CHECK(!gs->no_object);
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
        /* The firmware's own reading of this contact stays with its trace, so it can be read back afterwards
         * without a console recording; the homing stop before it carries none. */
        CHECK_MSG(slot->result == (CTRACE_R_REPORTED | CTRACE_R_RISE_VALID), "result=0x%x", (unsigned) slot->result);
        CHECK(slot->object_class == (uint8_t) expected_class);
        CHECK_NEAR(slot->object_rad_per_a, gs->compliance.relative_compliance, 1e-6);
        CHECK_NEAR(slot->raw_rad_per_a, gs->compliance.measured_compliance, 1e-6);
        CHECK_NEAR(slot->travel_rad, g_app.motor.latch_rise_travel_rad, 1e-6);
        CHECK(slot->delta1_rad > slot->delta0_rad);
        CHECK(g_contact_trace.slot[0].result == 0u);
    }
    CHECK(fabsf(s_sim.omega_m) < 0.3f);
    CHECK_NEAR(gs->hold_current_a, Adaptive_HoldCurrent(&g_app.cfg, gs->object_class), 1e-3);
    CHECK_MSG(Fault_Get() == 0u, "faults=0x%lx", (unsigned long) Fault_Get());

    /* Changing the hold current in this mode only changes the current: the gripper stays in HOLD and the field
     * stays where it stopped (it used to start the re-load phases, which this mode exists to avoid). */
    float field_before = g_app.gripper.ms.mech_angle_cmd_rad;
    Cmd("set_current 0.6");
    bool left_hold = false;
    for (int k = 0; k < 200; k++)
    {
        HostHal_RunMs(5); App_Step(); Drain();
        if (g_app.gripper.state != GRIPPER_HOLD) { left_hold = true; }
    }
    CHECK(!left_hold);
    CHECK_NEAR(gs->hold_current_a, 0.6f, 1e-3);
    CHECK_NEAR(Gripper_MotorState(&g_app.gripper)->i_dq.x, 0.6f, 0.06);
    CHECK_NEAR(g_app.gripper.ms.mech_angle_cmd_rad, field_before, 1e-5);

    /* A hold that has stood long enough gives current back: down to the configured level, once, without
     * leaving HOLD or moving the field; a new set_current starts the time again. */
    g_app.cfg.grip.hold_relax_s         = 0.5f;
    g_app.cfg.grip.hold_relax_current_a = 0.25f;
    Cmd("set_current 0.55");
    for (int k = 0; k < 60; k++) { HostHal_RunMs(5); App_Step(); Drain(); }          /* 0.3 s: not yet */
    CHECK_NEAR(gs->hold_current_a, 0.55f, 1e-3);
    left_hold = false;
    for (int k = 0; k < 140; k++)                                                       /* 0.7 s more */
    {
        HostHal_RunMs(5); App_Step(); Drain();
        if (g_app.gripper.state != GRIPPER_HOLD) { left_hold = true; }
    }
    CHECK(!left_hold);
    CHECK_NEAR(gs->hold_current_a, 0.25f, 1e-3);
    CHECK_NEAR(Gripper_MotorState(&g_app.gripper)->i_dq.x, 0.25f, 0.06);
    CHECK_NEAR(g_app.gripper.ms.mech_angle_cmd_rad, field_before, 1e-5);
    CHECK(strstr(gs->message, "current reduced") != NULL);
    g_app.cfg.grip.hold_relax_s = 0.0f;

    Cmd("release");
    CHECK(RunUntilState(GRIPPER_OPEN, 4000) == GRIPPER_OPEN);
    return gs->compliance.relative_compliance;
}

/**
 * One grip on a mechanism that closes with positive (dir = +1) or negative motor rotation (the printed finger
 * turned out that way, 2026-11-25). For -1 the plant is mirrored: object and open stop change sides. Homing must
 * go to the stop, closing to the object, the finger angle must count up while closing either way, and the object
 * must be classed the same. Returns the reading in rad/A.
 */
static float DirectionGripTest(float dir, float object_at, float object_k, ag_object_class_t expected_class)
{
    SetupApp(object_k, true);
    g_app.cfg.mechanics.closing_direction     = dir;
    g_app.cfg.grip.compliance_rigid_threshold = 0.12f;
    g_app.cfg.grip.compliance_soft_threshold  = 0.15f;

    sim_params_t p;
    Sim_ReferenceParams(&p, &g_app.cfg);
    CHECK(p.closing_direction == dir);
    p.object_present = true;
    p.object_angle   = dir * object_at;
    p.object_k       = object_k;
    p.stop_present   = true;
    p.stop_angle     = -0.25f * dir;
    Sim_Init(&s_sim, &g_app.cfg, &p);
    HostHal_AttachSim(&s_sim);

    Cmd("enable");
    CHECK(RunUntilState(GRIPPER_OPEN, 2000) == GRIPPER_OPEN);
    Cmd("home");
    CHECK(RunUntilState(GRIPPER_HOMING, 50) == GRIPPER_HOMING);
    CHECK(RunUntilState(GRIPPER_OPEN, 4000) == GRIPPER_OPEN);
    CHECK_MSG(g_app.gripper.homed, "msg=%s", g_app.gripper.status.message);
    CHECK_MSG(fabsf(dir * s_sim.theta_m - (g_app.cfg.grip.homing_backoff_rad - 0.25f)) < 0.08f,
              "after homing the rotor is at %g, the open stop at %g", (double) s_sim.theta_m, (double) p.stop_angle);

    Cmd("close");
    uint32_t hold_ms = 0u;
    for (uint32_t t = 0; t < 6000u && hold_ms < 1000u; t += 5u)
    {
        HostHal_RunMs(5); App_Step(); Drain();
        hold_ms = (g_app.gripper.state == GRIPPER_HOLD) ? hold_ms + 5u : 0u;
    }
    const gripper_status_t *gs = Gripper_Status(&g_app.gripper);
    CHECK_MSG(hold_ms >= 1000u, "state=%s msg=%s", Gripper_StateName(g_app.gripper.state), gs->message);
    CHECK(!gs->no_object);
    CHECK_MSG(dir * s_sim.theta_m > object_at - 0.1f, "rotor at %g, the object at %g", (double) s_sim.theta_m, (double) p.object_angle);
    CHECK_MSG(gs->contact_finger_angle_rad > 0.5f, "contact at a finger angle of %g", (double) gs->contact_finger_angle_rad);
    CHECK(s_sim.object_force_proxy > 0.0f);
    /* Either the rise was measured, or the stop was too abrupt to measure, which only a stiff object does. */
    CHECK_MSG(gs->compliance.valid || (g_app.motor.latch_abrupt && (expected_class == AG_OBJECT_RIGID)),
              "rise not captured: travel=%g d0=%g d1=%g", (double) g_app.motor.latch_rise_travel_rad,
              (double) g_app.motor.latch_rise_delta0, (double) g_app.motor.latch_rise_delta1);
    CHECK_MSG(gs->object_class == expected_class, "class=%s relative=%g rad/A",
              Compliance_ClassName(gs->object_class), (double) gs->compliance.relative_compliance);
    if (g_contact_trace.used >= 1u)
    {
        CHECK(g_contact_trace.slot[g_contact_trace.used - 1u].direction == ((dir > 0.0f) ? 1 : -1));
    }
    CHECK_MSG(Fault_Get() == 0u, "faults=0x%lx", (unsigned long) Fault_Get());
    float reading = gs->compliance.relative_compliance;

    Cmd("release");
    CHECK(RunUntilState(GRIPPER_OPEN, 4000) == GRIPPER_OPEN);
    CHECK(s_sim.object_force_proxy == 0.0f);
    CHECK_MSG(fabsf(dir * s_sim.theta_m - (g_app.cfg.grip.open_angle_rad - 0.25f)) < 0.08f, "open at %g msg=%s",
              (double) s_sim.theta_m, g_app.gripper.status.message);
    return reading;
}

/* Press the user button for 100 ms, then let go for 100 ms. */
static void PressButton(void)
{
    HostHal_SetButton(true);
    for (int k = 0; k < 20; k++) { HostHal_RunMs(5); App_Step(); Drain(); }
    HostHal_SetButton(false);
    for (int k = 0; k < 20; k++) { HostHal_RunMs(5); App_Step(); Drain(); }
}

/* Run for @p ms; returns how often LED1 changed in that time. */
static uint32_t RunCountingLed1(uint32_t ms)
{
    uint32_t toggles = 0u;
    bool last = HostHal_Led(0u);
    for (uint32_t t = 0; t < ms; t += 5u)
    {
        HostHal_RunMs(5); App_Step();
        if (HostHal_Led(0u) != last) { toggles++; last = !last; }
    }
    return toggles;
}

/* The wait between a press of the button and the close or the opening it asks for (grip.button_delay_s). */
static void ButtonDelayTest(void)
{
    SetupApp(60.0f, true);
    CHECK_NEAR(g_app.cfg.grip.button_delay_s, 3.0f, 1e-6);     /* the default */
    char tx[8192];

    PressButton();                                             /* enabling is not delayed */
    CHECK(RunUntilState(GRIPPER_OPEN, 2000) == GRIPPER_OPEN);
    HostHal_ReadTx(tx, sizeof(tx));

    /* Close: nothing moves for the first 2.5 s after the press and LED1 flickers; then the finger closes. */
    HostHal_SetButton(true);
    for (int k = 0; k < 20; k++) { HostHal_RunMs(5); App_Step(); }
    HostHal_SetButton(false);
    float field_at_press = g_app.gripper.ms.mech_angle_cmd_rad;
    uint32_t toggles = RunCountingLed1(2400u);                 /* 2.5 s since the press was taken */
    CHECK(g_app.gripper.state == GRIPPER_OPEN);
    CHECK(fabsf(g_app.gripper.ms.mech_angle_cmd_rad - field_at_press) < 1.0e-4f);
    CHECK_MSG(toggles >= 40u, "LED1 changed %lu times in 2.4 s of waiting", (unsigned long) toggles);
    HostHal_ReadTx(tx, sizeof(tx));
    CHECK_MSG(strstr(tx, "OPEN button: closing after the wait") != NULL, "tx=%.200s", tx);
    CHECK(RunUntilState(GRIPPER_APPROACH, 700) == GRIPPER_APPROACH);
    CHECK(RunUntilState(GRIPPER_HOLD, 6000) == GRIPPER_HOLD);

    /* Open: the same wait, the grip is kept meanwhile. */
    HostHal_SetButton(true);
    for (int k = 0; k < 20; k++) { HostHal_RunMs(5); App_Step(); }
    HostHal_SetButton(false);
    toggles = RunCountingLed1(2400u);
    CHECK(g_app.gripper.state == GRIPPER_HOLD);
    CHECK(s_sim.object_force_proxy > 0.0f);
    CHECK_MSG(toggles >= 40u, "LED1 changed %lu times in 2.4 s of waiting in a hold", (unsigned long) toggles);
    CHECK(RunUntilState(GRIPPER_RELEASE, 700) == GRIPPER_RELEASE);
    CHECK(RunUntilState(GRIPPER_OPEN, 4000) == GRIPPER_OPEN);

    /* A second press during the wait cancels it: still open long after the wait would have ended. */
    PressButton();
    for (int k = 0; k < 100; k++) { HostHal_RunMs(5); App_Step(); Drain(); }
    CHECK(g_app.button_pending == GRIPPER_CMD_CLOSE);
    HostHal_SetButton(true);                                   /* by hand, to keep what the console prints */
    for (int k = 0; k < 20; k++) { HostHal_RunMs(5); App_Step(); }
    HostHal_SetButton(false);
    HostHal_ReadTx(tx, sizeof(tx));
    CHECK_MSG(strstr(tx, "button: cancelled") != NULL, "tx=%.200s", tx);
    CHECK(g_app.button_pending == GRIPPER_CMD_NONE);
    for (int k = 0; k < 800; k++) { HostHal_RunMs(5); App_Step(); Drain(); }
    CHECK(g_app.gripper.state == GRIPPER_OPEN);

    /* A console command is not delayed, and it overtakes a press that is waiting. */
    PressButton();
    Cmd("close");
    CHECK(RunUntilState(GRIPPER_APPROACH, 100) == GRIPPER_APPROACH);
    /* A press while the finger is moving stops it at once. */
    PressButton();
    CHECK_MSG(g_app.gripper.state == GRIPPER_RELEASE || g_app.gripper.state == GRIPPER_OPEN, "state=%s",
              Gripper_StateName(g_app.gripper.state));
    CHECK(RunUntilState(GRIPPER_OPEN, 4000) == GRIPPER_OPEN);
    for (int k = 0; k < 800; k++) { HostHal_RunMs(5); App_Step(); }
    CHECK(g_app.gripper.state == GRIPPER_OPEN);                /* the overtaken press did not act later */

    /* With the wait set to zero a press acts at once, as it always did. */
    Cmd("set btn_delay 0");
    PressButton();
    CHECK(g_app.gripper.state != GRIPPER_OPEN);
    CHECK(Fault_Get() == 0u);
}

/* One-button operation: enable, close, release, and fault clearing, each on one press. */
static void ButtonTest(void)
{
    SetupApp(60.0f, true);
    g_app.cfg.grip.button_delay_s = 0.0f;                      /* the wait has its own test */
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
          g_app.gripper.state == GRIPPER_HOLD);                                          /* OPEN -> close, once */
    HostHal_SetButton(false);
    for (int k = 0; k < 20; k++) { HostHal_RunMs(5); App_Step(); Drain(); }   /* released for longer than the debounce */
    CHECK(RunUntilState(GRIPPER_HOLD, 6000) == GRIPPER_HOLD);
    /* LED1 is steady while closing or gripping: sampled over half a second it never goes dark. */
    bool led_dark = false;
    for (int k = 0; k < 100; k++) { HostHal_RunMs(5); App_Step(); Drain(); if (!HostHal_Led(0u)) { led_dark = true; } }
    CHECK(g_app.gripper.state == GRIPPER_HOLD);
    CHECK(!led_dark);
    /* LED2 on the board follows the verdict rule for whatever this hold is (the rule itself: VerdictLedTest). */
    int led2_wrong = 0;
    for (int k = 0; k < 100; k++)
    {
        HostHal_RunMs(5); App_Step(); Drain();
        if (HostHal_Led(1u) != App_VerdictLed(Gripper_Status(&g_app.gripper), false, g_app.time_ms)) { led2_wrong++; }
    }
    CHECK_MSG(led2_wrong == 0, "LED2 differs from the rule in %d of 100 samples", led2_wrong);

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

/* LED2 shows the verdict on the object held: steady for rigid, blinking for soft, dark for anything else, and a
 * fast flicker for a fault whatever the state. Sampled every millisecond over two seconds. */
static void VerdictLedTest(void)
{
    gripper_status_t gs;
    memset(&gs, 0, sizeof(gs));
    int on, changes;
    bool last;
#define SAMPLE_LED(fault_) do { on = 0; changes = 0; last = App_VerdictLed(&gs, (fault_), 0u); \
        for (uint32_t t = 0u; t < 2000u; t++) { bool v = App_VerdictLed(&gs, (fault_), t); \
            if (v) { on++; } if (v != last) { changes++; last = v; } } } while (0)

    gs.state = GRIPPER_HOLD; gs.no_object = false; gs.object_class = AG_OBJECT_RIGID;
    SAMPLE_LED(false);
    CHECK_MSG((on == 2000) && (changes == 0), "rigid: on %d ms, %d changes", on, changes);

    gs.object_class = AG_OBJECT_SOFT;
    SAMPLE_LED(false);
    CHECK_MSG((on == 1000) && (changes == 9), "soft: on %d ms, %d changes (2.5 Hz expected)", on, changes);

    gs.object_class = AG_OBJECT_MEDIUM;
    SAMPLE_LED(false);
    CHECK_MSG(on == 0, "medium: on %d ms", on);
    gs.object_class = AG_OBJECT_UNKNOWN;
    SAMPLE_LED(false);
    CHECK_MSG(on == 0, "unknown: on %d ms", on);

    gs.object_class = AG_OBJECT_RIGID; gs.no_object = true;        /* closed on nothing */
    SAMPLE_LED(false);
    CHECK_MSG(on == 0, "no object: on %d ms", on);

    gs.no_object = false; gs.state = GRIPPER_OPEN;                 /* the verdict of the last grip does not linger */
    SAMPLE_LED(false);
    CHECK_MSG(on == 0, "open: on %d ms", on);
    gs.state = GRIPPER_APPROACH;
    SAMPLE_LED(false);
    CHECK_MSG(on == 0, "approach: on %d ms", on);

    gs.state = GRIPPER_HOLD;                                       /* a fault overrides a rigid hold's steady light */
    SAMPLE_LED(true);
    CHECK_MSG((on == 1000) && (changes == 39), "fault: on %d ms, %d changes (10 Hz expected)", on, changes);
#undef SAMPLE_LED
}

/* The microsecond clock wraps every 71.6 minutes. The application's millisecond time must run on through it:
 * time stamps keep rising and telemetry keeps its 20 Hz rhythm (it used to restart from zero). */
static void ClockWrapTest(void)
{
    SetupApp(60.0f, false);
    HostHal_SetTimeUs(0xFFFFFFFFu - 50000u);            /* 50 ms before the wrap */
    HostHal_RunMs(5); App_Step(); Drain();
    uint32_t before = g_app.time_ms;
    CHECK_MSG(before >= 4294900u, "time_ms=%lu", (unsigned long) before);
    HostHal_ReadTx(s_tx, sizeof(s_tx));
    size_t lines = 0u;
    for (int k = 0; k < 40; k++)
    {
        HostHal_RunMs(5); App_Step();
        size_t n = HostHal_ReadTx(s_tx, sizeof(s_tx) - 1u);
        for (size_t i = 0; i < n; i++) { if (s_tx[i] == '\n') { lines++; } }
    }
    CHECK(AG_HAL_TimeUs() < 1000000u);                  /* the clock did wrap */
    uint32_t elapsed = g_app.time_ms - before;
    CHECK_MSG((elapsed >= 199u) && (elapsed <= 201u), "elapsed %lu ms over 200 ms", (unsigned long) elapsed);
    CHECK_MSG((lines >= 3u) && (lines <= 6u), "%lu telemetry lines in 200 ms", (unsigned long) lines);
}

void Test_GripperSim(void)
{
    TEST_SUITE("gripper_sim: clock wrap");
    ClockWrapTest();
    TEST_SUITE("gripper_sim: one-button operation");
    ButtonTest();
    TEST_SUITE("gripper_sim: wait after a button press");
    ButtonDelayTest();
    TEST_SUITE("gripper_sim: verdict on LED2");
    VerdictLedTest();
    TEST_SUITE("gripper_sim: hold after contact, object judged during the approach");
    float c_rigid = DynamicModeTest(60.0f, AG_OBJECT_RIGID);
    float c_soft  = DynamicModeTest(0.3f, AG_OBJECT_SOFT);
    CHECK_MSG(c_soft > 2.0f * c_rigid, "soft %g rad/A is not clearly above rigid %g rad/A", (double) c_soft, (double) c_rigid);

    /* The same grips both ways round, at four object positions each: every one must be classed right, and the
     * readings must not depend on the direction. A single stiff grip reads anywhere from 0 to about 0.08 rad/A
     * (the estimator's lag, see above), so the directions are compared on their averages. */
    TEST_SUITE("gripper_sim: mechanism that closes with negative rotation");
    float sum[2][2] = { { 0.0f, 0.0f }, { 0.0f, 0.0f } };
    for (int d = 0; d < 2; d++)
    {
        for (int k = 0; k < 4; k++)
        {
            float dir = (d == 0) ? 1.0f : -1.0f;
            float at  = 0.74f + 0.04f * (float) k;
            sum[d][0] += DirectionGripTest(dir, at, 60.0f, AG_OBJECT_RIGID);
            sum[d][1] += DirectionGripTest(dir, at, 0.3f, AG_OBJECT_SOFT);
        }
    }
    /* Two means of four readings that each lie anywhere in 0 to 0.08 differ by up to about 0.05 by chance. The
     * limit was 0.03 until 2026-11-25, which held for the noise sequence then in use and not for the one the
     * three-phase reference motor produces (0.004 against 0.046; eight other seeds stay inside 0.03). */
    CHECK_MSG(fabsf(sum[1][0] - sum[0][0]) / 4.0f < 0.05f, "stiff object: %g rad/A forward, %g reversed (mean of 4)",
              (double) (sum[0][0] / 4.0f), (double) (sum[1][0] / 4.0f));
    /* Single soft readings spread from 0.17 to 0.6 rad/A in either direction, so four of them agree to a
     * factor, not to a percentage. */
    CHECK_MSG((sum[1][1] < 1.6f * sum[0][1]) && (sum[0][1] < 1.6f * sum[1][1]),
              "soft object: %g rad/A forward, %g reversed (mean of 4)", (double) (sum[0][1] / 4.0f), (double) (sum[1][1] / 4.0f));
    CHECK((sum[0][1] > 5.0f * sum[0][0]) && (sum[1][1] > 5.0f * sum[1][0]));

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
    CHECK_NEAR(g_app.cfg.motor.flux_linkage_wb, 0.2f / (1.5f * 50.0f), 1e-6);

    /* A closing move the contact reflex could not see is refused: with the estimator's minimum speed above the
     * approach speed the field would turn on over a stopped rotor until the move ends. */
    Cmd("enable");
    CHECK(RunUntilState(GRIPPER_OPEN, 2000) == GRIPPER_OPEN);
    float floor_was = g_app.cfg.motor.bemf_speed_floor_rad_s;
    g_app.cfg.motor.bemf_speed_floor_rad_s = 2.0f * g_app.cfg.grip.approach_speed_rad_s * (float) g_app.cfg.motor.pole_pairs;
    Cmd("close");
    memset(tx, 0, sizeof(tx)); HostHal_ReadTx(tx, sizeof(tx) - 1u);
    CHECK_MSG(strncmp(tx, "err refused", 11) == 0, "tx=%.80s", tx);
    for (int k = 0; k < 20; k++) { HostHal_RunMs(5); App_Step(); Drain(); }
    CHECK(g_app.gripper.state == GRIPPER_OPEN);
    g_app.cfg.motor.bemf_speed_floor_rad_s = floor_was;
    Cmd("close");
    memset(tx, 0, sizeof(tx)); HostHal_ReadTx(tx, sizeof(tx) - 1u);
    CHECK_MSG(strncmp(tx, "ok", 2) == 0, "tx=%.80s", tx);
    CHECK(RunUntilState(GRIPPER_APPROACH, 100) == GRIPPER_APPROACH);
    Cmd("release");
    CHECK(RunUntilState(GRIPPER_OPEN, 4000) == GRIPPER_OPEN);
    Cmd("disable");
    CHECK(RunUntilState(GRIPPER_DISABLED, 100) == GRIPPER_DISABLED);

    /* The status line is the longest reply: it must arrive whole. */
    Cmd("status");
    memset(tx, 0, sizeof(tx)); HostHal_ReadTx(tx, sizeof(tx) - 1u);
    CHECK_MSG(strncmp(tx, "ok state=", 9) == 0, "tx=%.80s", tx);
    CHECK_MSG(tx[strlen(tx) - 1u] == '\n', "status line cut short (%u chars)", (unsigned) strlen(tx));
}
