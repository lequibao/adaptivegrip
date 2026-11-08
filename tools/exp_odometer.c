/**
 * @file exp_odometer.c
 * @brief Development experiment: accuracy of the flux odometer for the relaxation after contact and for field
 *        steps / current steps at standstill, against the plant's true load angle. Usage: exp_odometer [k]
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "motor/motor.h"
#include "gripper/odometer.h"
#include "system/fault_manager.h"
#include "hal_host.h"

static motor_t     s_motor;
static sim_motor_t s_sim;
static ag_config_t s_cfg;
static float       s_t;

static void MotorIsr(const ag_hal_adc_frame_t *frame, void *ctx) { (void) ctx; Motor_CurrentIsr(&s_motor, frame); }
static void TickIsr(void *ctx) { (void) ctx; Motor_Tick(&s_motor); }

static odo_t Read(void)
{
    motor_state_t ms;
    Motor_Snapshot(&s_motor, &ms);
    return Odo_Read(&ms, s_t);
}

static float TrueDelta(void)
{
    motor_state_t ms;
    Motor_Snapshot(&s_motor, &ms);
    return Sim_LoadAngle(&s_sim, ms.angle_cmd_rad);
}

static void Run(uint32_t ms) { HostHal_RunMs(ms); s_t += (float) ms * 1e-3f; }

/* measure motion over `motion_ms` then bias over `bias_ms` and compare with the true change */
static void Measure(const char *label, uint32_t motion_ms, uint32_t bias_ms)
{
    float d0 = TrueDelta();
    odo_t o0 = Read();
    Run(motion_ms);
    float d1 = TrueDelta();
    odo_t o1 = Read();
    Run(bias_ms);
    float d2 = TrueDelta();
    odo_t o2 = Read();
    float bd, bq; bool sat;
    Odo_Bias(&o1, &o2, &bd, &bq);
    float est = Odo_DeltaE(&o0, &o1, bd, bq, s_cfg.motor.flux_linkage_wb, &sat);
    printf("%-28s true motion=%.3f (tail drift %.3f)  odometer=%.3f  bias=(%.4f,%.4f) V sat=%d\n", label,
           (double) fabsf(d1 - d0), (double) fabsf(d2 - d1), (double) est, (double) bd, (double) bq, (int) sat);
}

int main(int argc, char **argv)
{
    float k = (argc > 1) ? (float) atof(argv[1]) : 0.3f;
    Config_LoadDefaults(&s_cfg, AG_MOTOR_TYPE_STEPPER_BIPOLAR);
    s_cfg.motor.kt_nm_per_a = 0.165f;
    s_cfg.motor.params_verified = true;
    s_cfg.motor.flux_linkage_wb = 0.0f;
    s_cfg.control.observer_gamma = 0.0f;
    s_cfg.current_sense.shunt_power_rating_w = 1.0f;
    Config_Derive(&s_cfg);

    sim_params_t p;
    Sim_DefaultParams(&p, &s_cfg);
    p.object_present = true;
    p.object_angle   = 0.6f;
    p.object_k       = k;
    p.stop_present   = false;
    Sim_Init(&s_sim, &s_cfg, &p);
    HostHal_AttachSim(&s_sim);
    Fault_Init();
    Motor_Init(&s_motor, &s_cfg, 0.0f);

    ag_hal_init_t hal;
    memset(&hal, 0, sizeof(hal));
    hal.topology = AG_HAL_PWM_DUAL_HBRIDGE;
    hal.pwm_frequency_hz = s_cfg.rates.pwm_frequency_hz;
    hal.current_loop_divider = 1u;
    hal.sense_channel_count = s_cfg.current_sense.channel_count;
    hal.tick_hz = s_cfg.rates.motion_loop_hz;
    hal.current_isr = MotorIsr;
    hal.tick_isr = TickIsr;
    AG_HAL_Init(&hal);

    Motor_Enable(&s_motor);
    Run(100);
    Motor_Align(&s_motor, 0.4f);
    Run(400);
    Motor_RunVelocity(&s_motor, 3.0f, 30.0f, 0.6f);
    Run(150);
    Motor_SetStopOnContact(&s_motor, true);
    for (int i = 0; i < 500 && !Motor_ContactLatched(&s_motor); i++) { Run(1); }
    printf("latched: true delta=%.3f  est(delta_fast)=%.3f  compression=%.4f\n", (double) TrueDelta(),
           (double) s_motor.load.delta_fast, (double) (s_sim.theta_m - p.object_angle));

    Measure("relaxation 40/40 ms", 40, 40);
    Measure("relaxation extra 40/40 ms", 40, 40);
    printf("true delta now %.3f\n", (double) TrueDelta());

    /* field step at standstill */
    motor_state_t ms;
    Motor_Snapshot(&s_motor, &ms);
    float d_before = TrueDelta();
    Motor_MoveTo(&s_motor, ms.mech_angle_cmd_rad + 0.5f / 50.0f, 2.5f, 30.0f, 0.6f);
    Measure("field step 0.5 rad e (40/40)", 40, 40);
    printf("  -> true delta change %.3f (expected step 0.5 - rotor motion)\n", (double) (TrueDelta() - d_before));

    /* current step at standstill */
    d_before = TrueDelta();
    Motor_Hold(&s_motor, 0.9f, 1e6f);
    Measure("current step 0.6->0.9 A (40/40)", 40, 40);
    printf("  -> true delta change %.3f\n", (double) (TrueDelta() - d_before));
    return 0;
}
