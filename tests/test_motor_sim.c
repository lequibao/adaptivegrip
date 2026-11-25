/**
 * Motor-layer integration tests on the simulated plant: synchronous drive tracks speed, the back-EMF load-angle
 * estimator matches the plant, the contact reflex freezes the field on a stiff object, R/L identification,
 * protection; BLDC: observer lock, closed-loop handover/handback, observer-based contact.
 */
#include "ag_test.h"
#include "motor/motor.h"
#include "system/fault_manager.h"
#include "hal_host.h"

static motor_t     s_motor;
static sim_motor_t s_sim;
static ag_config_t s_cfg;

/* Largest change of the applied field angle between two consecutive current-loop periods (electrical rad). A
 * synchronous drive must never step its field: the rotor sees a step as a torque kick of the same size. */
static float s_field_prev;
static float s_field_step_max;

static void FieldStepReset(void)
{
    s_field_prev     = s_motor.state.angle_applied_rad;
    s_field_step_max = 0.0f;
}

static void MotorIsr(const ag_hal_adc_frame_t *frame, void *ctx)
{
    (void) ctx;
    Motor_CurrentIsr(&s_motor, frame);
    float step = fabsf(AG_WrapPi(s_motor.state.angle_applied_rad - s_field_prev));
    if (step > s_field_step_max) { s_field_step_max = step; }
    s_field_prev = s_motor.state.angle_applied_rad;
}
static void TickIsr(void *ctx) { (void) ctx; Motor_Tick(&s_motor); }

/* @p reference: the simulation's 50-pole-pair reference motor; otherwise the generic light 7-pole-pair one. */
static void Setup(bool reference, float kt)
{
    Config_LoadDefaults(&s_cfg);
    if (reference) { Sim_ReferenceMotor(&s_cfg); }
    s_cfg.motor.kt_nm_per_a = kt;
    s_cfg.motor.params_verified = true;
    s_cfg.motor.flux_linkage_wb = 0.0f;
    s_cfg.control.observer_gamma = 0.0f;
    s_cfg.current_sense.shunt_power_rating_w = 1.0f;
    Config_Derive(&s_cfg);
    uint32_t unk;
    CHECK(Config_Validate(&s_cfg, &unk) == 0u);

    sim_params_t p;
    if (reference) { Sim_ReferenceParams(&p, &s_cfg); } else { Sim_DefaultParams(&p, &s_cfg); }
    p.object_present = false;
    p.stop_present   = false;
    Sim_Init(&s_sim, &s_cfg, &p);
    HostHal_AttachSim(&s_sim);

    Fault_Init();
    Motor_Init(&s_motor, &s_cfg, 0.0f);

    ag_hal_init_t hal;
    memset(&hal, 0, sizeof(hal));
    hal.pwm_frequency_hz = s_cfg.rates.pwm_frequency_hz;
    hal.current_loop_divider = 1u;
    hal.sense_channel_count = s_cfg.current_sense.channel_count;
    hal.tick_hz = s_cfg.rates.motion_loop_hz;
    hal.current_isr = MotorIsr;
    hal.tick_isr = TickIsr;
    AG_HAL_Init(&hal);
}

/* Mean plant speed and worst load angle over a window. */
static void Measure(uint32_t ms, float *mean_speed, float *max_delta)
{
    double sum = 0.0;
    float  dmax = 0.0f;
    for (uint32_t k = 0; k < ms; k++)
    {
        HostHal_RunMs(1);
        sum += s_sim.omega_m;
        motor_state_t st;
        Motor_Snapshot(&s_motor, &st);
        float d = fabsf(Sim_LoadAngle(&s_sim, st.angle_cmd_rad));
        if (d > dmax) { dmax = d; }
    }
    *mean_speed = (float) (sum / ms);
    *max_delta  = dmax;
}

static void ReferenceMotorTests(void)
{
    Setup(true, 0.165f);

    Motor_Enable(&s_motor);
    HostHal_RunMs(100);
    CHECK(Motor_IsReady(&s_motor));
    CHECK(Fault_Get() == 0u);

    /* Align then run at 3 rad/s mechanical with 0.5 A. */
    Motor_Align(&s_motor, 0.4f);
    HostHal_RunMs(400);
    CHECK(Motor_AlignDone(&s_motor));
    motor_state_t ms;
    Motor_Snapshot(&s_motor, &ms);
    CHECK_NEAR(ms.i_dq.x, 0.4f, 0.05);          /* current loop tracks the align current */
    CHECK_NEAR(ms.i_dq.y, 0.0f, 0.05);
    Motor_TrustPosition(&s_motor);                /* what homing does; the move below must not revoke it */

    Motor_RunVelocity(&s_motor, 3.0f, 30.0f, 0.5f);
    HostHal_RunMs(500);
    float mean, dmax;
    Measure(200, &mean, &dmax);
    Motor_Snapshot(&s_motor, &ms);
    CHECK_MSG(fabsf(mean - 3.0f) < 0.2f, "mean speed %g", (double) mean);               /* synchronous on average */
    CHECK_MSG(dmax < 0.8f, "max load angle %g (pole slip would be > 1.57)", (double) dmax);
    CHECK_NEAR(ms.i_dq.x, 0.5f, 0.05);
    CHECK(ms.load.load_angle_valid);
    float true_delta = Sim_LoadAngle(&s_sim, ms.angle_cmd_rad);
    CHECK_MSG(fabsf(ms.load.load_angle_rad - true_delta) < 0.35f, "est=%g true=%g", (double) ms.load.load_angle_rad, (double) true_delta);
    CHECK_NEAR(ms.load.bemf_ratio, 1.0f, 0.2);
    CHECK(!ms.load.stall_detected);
    CHECK(!ms.load.contact_detected);
    CHECK(ms.load.torque_valid);

    /* Stiff object ahead: the reflex must freeze the field before a pole slips, with the finger pressing. */
    Motor_SetStopOnContact(&s_motor, true);
    s_sim.p.object_present = true;
    s_sim.p.object_angle   = s_sim.theta_m + 0.3f;
    s_sim.p.object_k       = 50.0f;
    FieldStepReset();
    bool latched = false;
    for (int k = 0; k < 200 && !latched; k++)
    {
        HostHal_RunMs(1);
        latched = Motor_ContactLatched(&s_motor);
    }
    Motor_Snapshot(&s_motor, &ms);
    CHECK_MSG(latched, "reflex did not fire (load=%g ratio=%g)", (double) ms.load.load_metric, (double) ms.load.bemf_ratio);
    CHECK(ms.velocity_cmd_rad_s == 0.0f);
    HostHal_RunMs(100);
    Motor_Snapshot(&s_motor, &ms);
    /* The field stops where it is. At 3 rad/s it advances 7.5 mrad per period; the damping offset built up during
     * the load rise (up to 0.3 rad) must stay in the field when it stops, not be taken out in one period. */
    CHECK_MSG(s_field_step_max < 0.03f, "field stepped %g rad in one period at the stop", (double) s_field_step_max);
    float delta_hold = Sim_LoadAngle(&s_sim, ms.angle_cmd_rad);
    CHECK_MSG(delta_hold > 0.3f && delta_hold < AG_HALF_PI + 0.2f, "load angle after freeze %g", (double) delta_hold);
    CHECK_MSG(s_sim.object_force_proxy > 0.0f, "object not loaded (rotor %g, object %g)", (double) s_sim.theta_m, (double) s_sim.p.object_angle);
    CHECK(fabsf(s_sim.omega_m) < 0.3f);
    CHECK(ms.position_trusted);

    /* More current -> more force on the stiff object. */
    float f1 = s_sim.object_force_proxy;
    Motor_Hold(&s_motor, 0.9f, 1e6f);
    HostHal_RunMs(300);
    CHECK_MSG(s_sim.object_force_proxy > f1 * 1.3f, "f1=%g f2=%g", (double) f1, (double) s_sim.object_force_proxy);

    /* Identification recovers R and L of the plant within 15 % / 20 %. */
    s_sim.p.object_present = false;
    Motor_Idle(&s_motor);
    HostHal_RunMs(50);
    Motor_StartIdent(&s_motor, 0.3f);
    for (int k = 0; k < 400 && !Motor_IdentDone(&s_motor); k++) { HostHal_RunMs(10); }
    CHECK(Motor_IdentDone(&s_motor));
    const motor_ident_t *id = Motor_IdentResult(&s_motor);
    CHECK_MSG(id->state == IDENT_DONE, "ident failed: %s", id->fail_reason);
    CHECK_NEAR(id->r_result, s_sim.p.R, 0.15f * s_sim.p.R);
    CHECK_NEAR(id->l_result, s_sim.p.L, 0.20f * s_sim.p.L);
    CHECK(s_cfg.motor.rl_measured);

    /* Overcurrent protection: inject a hardware trip -> kill + fault. */
    Motor_Hold(&s_motor, 0.3f, 1e6f);
    HostHal_RunMs(20);
    HostHal_SetHwOvercurrent(true);
    HostHal_RunMs(2);
    CHECK((Fault_Get() & AG_FAULT_OVERCURRENT_HW) != 0u);
    CHECK(HostHal_Killed());
    CHECK(!Motor_IsEnabled(&s_motor));
    HostHal_SetHwOvercurrent(false);
    CHECK(Fault_Clear());
}

static void BldcTests(void)
{
    Setup(false, 0.105f);   /* 7 pp -> lambda = 10 mWb */
    s_cfg.feedback_mode = AG_FEEDBACK_SENSORLESS;
    Observer_Init(&s_motor.obs, &s_cfg, s_motor.dt_isr);
    CHECK(s_motor.obs.enabled);

    Motor_Enable(&s_motor);
    HostHal_RunMs(100);
    CHECK(Motor_IsReady(&s_motor));
    Motor_Align(&s_motor, 0.4f);
    HostHal_RunMs(400);

    /* I/f run at 8 rad/s (56 rad/s electrical): observer must lock and track within 0.3 rad. */
    Motor_SetClosedLoopAllowed(&s_motor, false);
    Motor_RunVelocity(&s_motor, 8.0f, 30.0f, 0.5f);
    HostHal_RunMs(1500);
    motor_state_t ms;
    Motor_Snapshot(&s_motor, &ms);
    float mean, dmax;
    Measure(200, &mean, &dmax);
    CHECK_NEAR(mean, 8.0f, 0.3);
    CHECK_MSG(ms.observer_locked, "confidence=%g omega=%g", (double) ms.observer_confidence, (double) s_motor.obs.omega_filtered);
    float err = AG_WrapPi(s_motor.obs.theta - s_sim.theta_e);
    CHECK_MSG(fabsf(err) < 0.3f, "observer angle error %g rad", (double) err);
    CHECK_NEAR(s_motor.obs.omega_filtered / 7.0f, 8.0f, 0.8);
    /* With the observer locked the load angle comes from it and must match the plant. */
    Motor_Snapshot(&s_motor, &ms);
    float true_delta = Sim_LoadAngle(&s_sim, ms.angle_cmd_rad);
    CHECK(ms.load.load_angle_valid);
    CHECK_MSG(fabsf(ms.load.load_angle_rad - true_delta) < 0.3f, "est=%g true=%g", (double) ms.load.load_angle_rad, (double) true_delta);

    /* Experimental closed loop: handover, regulation, explicit handback. */
    Motor_SetClosedLoopAllowed(&s_motor, true);
    HostHal_RunMs(800);
    Measure(200, &mean, &dmax);
    CHECK_MSG(s_motor.in_closed_loop, "lock=%d conf=%g faults=0x%lx handovers=%lu handbacks=%lu",
              (int) s_motor.obs.locked, (double) s_motor.obs.confidence, (unsigned long) Fault_Get(),
              (unsigned long) s_motor.handover_count, (unsigned long) s_motor.handback_count);
    CHECK_MSG(fabsf(mean - 8.0f) < 1.0f, "closed-loop mean speed %g", (double) mean);
    Motor_SetClosedLoopAllowed(&s_motor, false);
    CHECK(!s_motor.in_closed_loop);
    HostHal_RunMs(400);
    Measure(200, &mean, &dmax);
    CHECK_MSG(fabsf(mean - 8.0f) < 0.5f, "speed after handback %g (max delta %g)", (double) mean, (double) dmax);
    CHECK(Fault_Get() == 0u);

    /* Contact with the synchronous drive + observer-based load angle: reflex freezes the field, finger loaded. */
    Motor_SetStopOnContact(&s_motor, true);
    s_sim.p.object_present = true;
    s_sim.p.object_angle   = s_sim.theta_m + 0.4f;
    s_sim.p.object_k       = 20.0f;
    FieldStepReset();
    bool latched = false;
    for (int k = 0; k < 300 && !latched; k++)
    {
        HostHal_RunMs(1);
        latched = Motor_ContactLatched(&s_motor);
    }
    Motor_Snapshot(&s_motor, &ms);
    CHECK_MSG(latched, "no contact (load=%g lock=%d ratio=%g)", (double) ms.load.load_metric, (int) ms.observer_locked, (double) ms.load.bemf_ratio);
    HostHal_RunMs(300);
    Motor_Snapshot(&s_motor, &ms);
    CHECK_MSG(s_field_step_max < 0.03f, "field stepped %g rad in one period at the stop", (double) s_field_step_max);
    CHECK(!s_motor.in_closed_loop);
    CHECK_NEAR(ms.i_dq.x, 0.5f, 0.06);
    CHECK_MSG(s_sim.object_force_proxy > 0.0f, "rotor %g object %g", (double) s_sim.theta_m, (double) s_sim.p.object_angle);
    CHECK(fabsf(s_sim.omega_m) < 0.3f);
    CHECK(Fault_Get() == 0u);
}

/* Drivers with their own current-sense amplifiers (DRV8316): zero taken with the stage on, polarity check. */
static void DriverSenseTests(void)
{
    Setup(false, 0.105f);
    s_cfg.current_sense.offset_cal_stage_on       = true;
    s_cfg.current_sense.offset_cal_settle_samples = 400u;   /* 20 ms at 20 kHz */

    Motor_Enable(&s_motor);
    HostHal_RunMs(10);
    CHECK(AG_HAL_PwmIsEnabled());                 /* driver awake during the calibration */
    CHECK(!Motor_IsReady(&s_motor));              /* still settling */
    HostHal_RunMs(90);                            /* 20 ms settle + 512 samples = 46 ms */
    CHECK(Motor_IsReady(&s_motor));
    CHECK(Fault_Get() == 0u);
    motor_state_t ms;
    Motor_Snapshot(&s_motor, &ms);
    CHECK_NEAR(ms.i_dq.x, 0.0f, 0.03);            /* zero vector: no current, rotor undisturbed */
    CHECK_NEAR(ms.i_dq.y, 0.0f, 0.03);
    CHECK(fabsf(s_sim.omega_m) < 0.05f);

    /* Inverted current measurement: identification must stop on the sign, long before any current limit. */
    for (uint8_t ch = 0; ch < 3u; ch++)
    {
        CurrentSense_SetPolarity(&s_motor.adc.cs, ch, 1.0f);   /* the plant's low-side shunts read -I */
    }
    Motor_StartIdent(&s_motor, 0.3f);
    float i_peak = 0.0f;
    for (int k = 0; k < 4000 && !Motor_IdentDone(&s_motor); k++)
    {
        HostHal_RunMs(1);
        if (fabsf(s_sim.i_a) > i_peak) { i_peak = fabsf(s_sim.i_a); }
    }
    CHECK(Motor_IdentDone(&s_motor));
    const motor_ident_t *id = Motor_IdentResult(&s_motor);
    CHECK(id->state == IDENT_FAILED);
    CHECK_MSG(strstr(id->fail_reason, "polarity") != NULL, "reason: %s", id->fail_reason);
    CHECK_MSG(i_peak < 0.3f, "real current reached %g A before the check fired", (double) i_peak);
    CHECK((Fault_Get() & (AG_FAULT_OVERCURRENT_SW | AG_FAULT_OVERCURRENT_HW)) == 0u);
    CHECK(!s_cfg.motor.rl_measured);
    CHECK(!Motor_IsEnabled(&s_motor));            /* stage off: no current loop on a measurement known to be wrong */
    CHECK(!AG_HAL_PwmIsEnabled());

    /* A sample in which all three inputs jump together (seen on the DRV8316: a large negative step on every phase for
     * one sample) is not current. With common-mode removal the phase currents come out right and nothing
     * trips; a real over-current still trips, on the second consecutive sample. */
    Setup(false, 0.105f);
    adc_current_t *ac = &s_motor.adc;
    float k   = ac->cs.amps_per_count;
    float off = s_cfg.current_sense.amplifier_offset_v / ac->cs.volts_per_count;
    ag_hal_adc_frame_t f;
    memset(&f, 0, sizeof(f));
    f.channel_count = 3u;
    const float truth[3] = { 0.24f, -0.12f, -0.12f };
    for (uint8_t ch = 0; ch < 3u; ch++)
    {
        /* plant polarity is -1 (low-side shunts): raw = offset - (I + common) / k */
        f.raw[ch] = (uint16_t) (off - (truth[ch] - 2.0f) / k + 0.5f);
    }
    AdcCurrent_Process(ac, &f, &s_motor.ps);
    CHECK(ac->overcurrent);                       /* default configuration: taken at face value, trips */

    s_cfg.current_sense.remove_common_mode  = true;
    s_cfg.current_sense.overcurrent_samples = 2u;
    ac->over_count = 0u;
    AdcCurrent_Process(ac, &f, &s_motor.ps);
    CHECK(!ac->overcurrent);
    CHECK_NEAR(ac->phase.a, truth[0], 0.01);
    CHECK_NEAR(ac->phase.b, truth[1], 0.01);
    CHECK_NEAR(ac->phase.c, truth[2], 0.01);
    CHECK_NEAR(ac->common_mode_a, -2.0f, 0.01);

    const float fault[3] = { 2.4f, -1.2f, -1.2f };   /* sums to zero: a real over-current */
    for (uint8_t ch = 0; ch < 3u; ch++)
    {
        f.raw[ch] = (uint16_t) (off - fault[ch] / k + 0.5f);
    }
    AdcCurrent_Process(ac, &f, &s_motor.ps);
    CHECK(!ac->overcurrent);                      /* first sample: not yet */
    AdcCurrent_Process(ac, &f, &s_motor.ps);
    CHECK(ac->overcurrent);                       /* second consecutive sample: trip */

    /* The polarity check of the identification must not fire on one bad sample, only on a reading that stays
     * negative for a millisecond. */
    motor_ident_t glitch_id;
    uint8_t axis = 0u;
    Ident_Init(&glitch_id, &s_cfg, 1.0f / 20000.0f);
    Ident_Start(&glitch_id, 0.3f, 3.0f);
    for (int k = 0; k < 100; k++) { (void) Ident_Step(&glitch_id, 0.05f, &axis); }
    (void) Ident_Step(&glitch_id, -0.40f, &axis);         /* one glitch sample */
    CHECK(Ident_Running(&glitch_id));
    for (int k = 0; k < 100; k++) { (void) Ident_Step(&glitch_id, 0.05f, &axis); }
    for (int k = 0; k < 19; k++)  { (void) Ident_Step(&glitch_id, -0.40f, &axis); }
    CHECK(Ident_Running(&glitch_id));                     /* 0.95 ms: not yet */
    (void) Ident_Step(&glitch_id, 0.05f, &axis);          /* interrupted: the count starts again */
    for (int k = 0; k < 19; k++)  { (void) Ident_Step(&glitch_id, -0.40f, &axis); }
    CHECK(Ident_Running(&glitch_id));
    for (int k = 0; k < 2; k++)   { (void) Ident_Step(&glitch_id, -0.40f, &axis); }
    CHECK(!Ident_Running(&glitch_id));
    CHECK(glitch_id.state == IDENT_FAILED);
}

/* The position reference must stay locked to the electrical angle over a long move. Behind a 150:1 reduction a
 * closing move is 180 rad at the motor; summing 1 mrad steps into a single-precision number near 180 loses or
 * gains part of every step (0.3 rad over that move, and a different amount on the way back, so the open position
 * crept by 0.05 rad per cycle on the bench). The electrical angle is wrapped and does not have that problem. */
static void PositionCounterTest(void)
{
    Setup(false, 0.105f);
    sync_field_t *sf = &s_motor.sf;
    float  pp = (float) s_cfg.motor.pole_pairs;
    double travel_e = 0.0;
    float  last = sf->theta_e;
    sf->mech_angle = 0.0f;
    for (int dir = 1; dir >= -1; dir -= 2)
    {
        sf->vel_cmd = 20.0f * (float) dir;
        for (uint32_t k = 0; k < 180000u; k++)                 /* 9 s at 20 kHz = 180 rad */
        {
            SyncField_IsrUpdate(sf);
            travel_e += (double) AG_WrapPi(sf->theta_e - last);
            last = sf->theta_e;
        }
        float expect = (dir > 0) ? (float) (travel_e / (double) pp) : 0.0f;
        CHECK_MSG(fabsf(sf->mech_angle - (float) (travel_e / (double) pp)) < 2.0e-3f,
                  "counter %g, field really travelled %g rad", (double) sf->mech_angle, travel_e / (double) pp);
        CHECK_MSG(fabsf(sf->mech_angle - expect) < 0.02f, "after the %s move the counter reads %g",
                  (dir > 0) ? "closing" : "opening", (double) sf->mech_angle);
    }
    sf->vel_cmd = 0.0f;
}

void Test_MotorSim(void)
{
    TEST_SUITE("sync_field: position counter over a long move");
    PositionCounterTest();
    TEST_SUITE("motor_sim (reference motor, 50 pole pairs)");
    ReferenceMotorTests();
    TEST_SUITE("motor_sim (light motor, 7 pole pairs)");
    BldcTests();
    TEST_SUITE("motor_sim (driver-integrated current sense)");
    DriverSenseTests();
}
