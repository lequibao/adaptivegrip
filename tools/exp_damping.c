/**
 * @file exp_damping.c
 * @brief Development experiment: speed ripple of the synchronous stepper drive vs the I/f damping gain.
 *        Build: see tools/README (links against the host libraries). Not part of the firmware.
 */
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "motor/motor.h"
#include "system/fault_manager.h"
#include "hal_host.h"

static motor_t     s_motor;
static sim_motor_t s_sim;
static ag_config_t s_cfg;

static void MotorIsr(const ag_hal_adc_frame_t *frame, void *ctx) { (void) ctx; Motor_CurrentIsr(&s_motor, frame); }
static void TickIsr(void *ctx) { (void) ctx; Motor_Tick(&s_motor); }

static void Run(float gain, float speed, float detent)
{
    Config_LoadDefaults(&s_cfg, AG_MOTOR_TYPE_STEPPER_BIPOLAR);
    s_cfg.motor.kt_nm_per_a = 0.165f;
    s_cfg.motor.params_verified = true;
    s_cfg.motor.flux_linkage_wb = 0.0f;
    s_cfg.control.observer_gamma = 0.0f;
    s_cfg.control.sync_damping_gain = gain;
    s_cfg.current_sense.shunt_power_rating_w = 1.0f;
    Config_Derive(&s_cfg);

    sim_params_t p;
    Sim_DefaultParams(&p, &s_cfg);
    p.object_present = false;
    p.stop_present = false;
    p.detent_nm = detent;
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
    HostHal_RunMs(100);
    Motor_Align(&s_motor, 0.4f);
    HostHal_RunMs(400);
    Motor_RunVelocity(&s_motor, speed, 30.0f, 0.5f);
    HostHal_RunMs(400);

    /* measure over 300 ms */
    double sum = 0.0, sum2 = 0.0, dmax = 0.0;
    int n = 0;
    for (int k = 0; k < 300; k++)
    {
        HostHal_RunMs(1);
        double w = s_sim.omega_m;
        sum += w; sum2 += w * w; n++;
        motor_state_t ms;
        Motor_Snapshot(&s_motor, &ms);
        double d = fabs(Sim_LoadAngle(&s_sim, ms.angle_cmd_rad));
        if (d > dmax) dmax = d;
    }
    double mean = sum / n;
    double std = sqrt(sum2 / n - mean * mean);
    motor_state_t ms;
    Motor_Snapshot(&s_motor, &ms);
    printf("gain=%7.1f speed=%4.1f detent=%.3f : mean=%6.3f std=%6.3f max|delta|=%5.2f est_delta=%6.3f true_delta=%6.3f ratio=%.2f faults=0x%lx\n",
           (double) gain, (double) speed, (double) detent, mean, std, dmax, (double) ms.load.load_angle_rad,
           (double) Sim_LoadAngle(&s_sim, ms.angle_cmd_rad), (double) ms.load.bemf_ratio, (unsigned long) Fault_Get());
}

int main(void)
{
    float gains[] = { 0.0f, 50.0f, 150.0f, 300.0f, 600.0f, -150.0f };
    for (unsigned i = 0; i < sizeof(gains) / sizeof(gains[0]); i++)
    {
        Run(gains[i], 3.0f, 0.015f);
    }
    printf("--- no detent ---\n");
    Run(0.0f, 3.0f, 0.0f);
    Run(300.0f, 3.0f, 0.0f);
    printf("--- 1.5 rad/s and 6 rad/s ---\n");
    Run(0.0f, 1.5f, 0.015f);
    Run(300.0f, 1.5f, 0.015f);
    Run(0.0f, 6.0f, 0.015f);
    Run(300.0f, 6.0f, 0.015f);
    return 0;
}
