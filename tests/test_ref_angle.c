/**
 * Reference encoder module on the simulated plant: the "true" load angle it reports must match the plant's, in
 * both encoder directions, and nothing must change when no encoder is fitted.
 */
#include "ag_test.h"
#include "motor/motor.h"
#include "system/ref_angle.h"
#include "system/fault_manager.h"
#include "hal_host.h"

static motor_t     s_motor;
static sim_motor_t s_sim;
static ag_config_t s_cfg;
static ref_angle_t s_ref;

static void MotorIsr(const ag_hal_adc_frame_t *frame, void *ctx) { (void) ctx; Motor_CurrentIsr(&s_motor, frame); }
static void TickIsr(void *ctx) { (void) ctx; Motor_Tick(&s_motor); }

static void Setup(void)
{
    Config_LoadDefaults(&s_cfg, AG_MOTOR_TYPE_BLDC);
    s_cfg.motor.kt_nm_per_a = 0.105f;
    s_cfg.motor.params_verified = true;
    s_cfg.motor.flux_linkage_wb = 0.0f;
    s_cfg.control.observer_gamma = 0.0f;
    s_cfg.current_sense.shunt_power_rating_w = 1.0f;
    Config_Derive(&s_cfg);

    sim_params_t p;
    Sim_DefaultParams(&p, &s_cfg);
    p.object_present = false;
    p.stop_present   = false;
    Sim_Init(&s_sim, &s_cfg, &p);
    HostHal_AttachSim(&s_sim);

    Fault_Init();
    Motor_Init(&s_motor, &s_cfg, 0.0f);

    ag_hal_init_t hal;
    memset(&hal, 0, sizeof(hal));
    hal.topology = AG_HAL_PWM_THREE_PHASE;
    hal.pwm_frequency_hz = s_cfg.rates.pwm_frequency_hz;
    hal.current_loop_divider = 1u;
    hal.sense_channel_count = s_cfg.current_sense.channel_count;
    hal.tick_hz = s_cfg.rates.motion_loop_hz;
    hal.current_isr = MotorIsr;
    hal.tick_isr = TickIsr;
    AG_HAL_Init(&hal);
    RefAngle_Init(&s_ref, &s_cfg);
}

/* Advance the plant by @p ms, polling the reference at 100 Hz like the application does. */
static void Run(uint32_t ms)
{
    for (uint32_t k = 0; k < ms; k += 10u)
    {
        HostHal_RunMs(10);
        motor_state_t st;
        Motor_Snapshot(&s_motor, &st);
        RefAngle_Poll(&s_ref, st.angle_applied_rad, AG_HAL_TimeUs());
    }
}

static void RunCase(float encoder_direction)
{
    Setup();
    HostHal_SetRefAngle(true, encoder_direction);

    Motor_Enable(&s_motor);
    Run(100);
    CHECK(Motor_IsReady(&s_motor));
    Motor_Align(&s_motor, 0.4f);
    Run(500);
    CHECK(s_ref.present);
    CHECK(!s_ref.zeroed);
    CHECK_NEAR(s_ref.delta_true_rad, 0.0f, 1e-6);     /* nothing claimed before the zero */

    /* Rotor resting in the field, no load: this is the zero. */
    CHECK(RefAngle_Zero(&s_ref));
    motor_state_t st;
    Motor_Snapshot(&s_motor, &st);
    float plant_at_zero = Sim_LoadAngle(&s_sim, st.angle_applied_rad);
    CHECK_MSG(fabsf(plant_at_zero) < 0.1f, "plant load angle at the zero %g", (double) plant_at_zero);

    /* An offset in the accumulated field angle must not decide the direction (it once did, on the bench: the
     * direction came out reversed and the true load angle ran as a sawtooth for the whole move). */
    s_ref.field_e_rad -= 2.0f * AG_TWO_PI;             /* two turns of "movement" that never happened */

    /* Free run: the encoder direction is found, the true load angle tracks the plant. */
    Motor_RunVelocity(&s_motor, 8.0f, 30.0f, 0.5f);
    Run(1500);
    CHECK(s_ref.dir_known);
    CHECK_NEAR(s_ref.dir, encoder_direction, 1e-6);
    CHECK_NEAR(encoder_direction * s_ref.enc_vel_rad_s, 8.0f, 0.5);
    float worst = 0.0f;
    for (int k = 0; k < 50; k++)
    {
        Run(10);
        Motor_Snapshot(&s_motor, &st);
        float plant = Sim_LoadAngle(&s_sim, st.angle_applied_rad) - plant_at_zero;
        float err   = fabsf(AG_WrapPi(s_ref.delta_true_rad - plant));
        if (err > worst) { worst = err; }
    }
    /* 12-bit encoder x 7 pole pairs = 0.011 rad of quantisation; the rest is the 10 ms polling skew. */
    CHECK_MSG(worst < 0.15f, "true load angle off by %g rad (dir %g)", (double) worst, (double) encoder_direction);

    /* Brake the shaft with a stiff object: the true load angle must grow in the plant's direction. */
    s_sim.p.object_present = true;
    s_sim.p.object_angle   = s_sim.theta_m + 0.15f;
    s_sim.p.object_k       = 0.5f;
    Motor_Hold(&s_motor, 0.5f, 1e6f);
    Run(400);
    Motor_Snapshot(&s_motor, &st);
    float plant = Sim_LoadAngle(&s_sim, st.angle_applied_rad) - plant_at_zero;
    CHECK_MSG(fabsf(AG_WrapPi(s_ref.delta_true_rad - plant)) < 0.15f, "loaded: ref %g plant %g",
              (double) s_ref.delta_true_rad, (double) plant);
    /* A new zero keeps the direction: it belongs to the wiring. */
    CHECK(RefAngle_Zero(&s_ref));
    CHECK(s_ref.dir_known);
    CHECK_NEAR(s_ref.dir, encoder_direction, 1e-6);
    CHECK(Fault_Get() == 0u);
}

void Test_RefAngle(void)
{
    TEST_SUITE("ref_angle: encoder counting with the field");
    RunCase(1.0f);
    TEST_SUITE("ref_angle: encoder counting against the field");
    RunCase(-1.0f);

    TEST_SUITE("ref_angle: no encoder fitted");
    Setup();
    HostHal_SetRefAngle(false, 1.0f);
    Motor_Enable(&s_motor);
    Run(200);
    CHECK(!s_ref.present);
    CHECK(!s_ref.started);
    CHECK(!RefAngle_Zero(&s_ref));
    CHECK(s_ref.reads_failed > 0u);
    CHECK(AG_HAL_RefAngleStatus() == 0u);
    CHECK(Motor_IsReady(&s_motor));
    HostHal_SetRefAngle(true, 1.0f);   /* default for the suites that follow */
}
