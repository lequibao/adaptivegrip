/**
 * @file exp_contact.c
 * @brief Development experiment: trace of the approach into an object with the contact reflex armed.
 *        Prints time, plant speed, true/estimated load angle, fast ratio, compression, latch state.
 *        Usage: exp_contact [object_k]
 */
#include <stdio.h>
#include <stdlib.h>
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
    HostHal_RunMs(100);
    Motor_Align(&s_motor, 0.4f);
    HostHal_RunMs(400);
    Motor_RunVelocity(&s_motor, 3.0f, 30.0f, 0.4f);
    HostHal_RunMs(120);
    Motor_SetStopOnContact(&s_motor, true);

    printf("t_ms,omega,theta,compression,delta_true,delta_est,ratio_fast,latched,i_d,force\n");
    for (int ms_i = 0; ms_i < 400; ms_i++)
    {
        HostHal_RunMs(1);
        motor_state_t ms;
        Motor_Snapshot(&s_motor, &ms);
        float comp = s_sim.theta_m - p.object_angle;
        printf("%d,%.3f,%.4f,%.4f,%.3f,%.3f,%.2f,%d,%.3f,%.4f\n", ms_i, (double) s_sim.omega_m, (double) s_sim.theta_m,
               (double) comp, (double) Sim_LoadAngle(&s_sim, ms.angle_cmd_rad), (double) s_motor.load.delta_fast,
               (double) s_motor.load.ratio_fast, (int) Motor_ContactLatched(&s_motor), (double) ms.i_dq.x,
               (double) s_sim.object_force_proxy);
        if (Motor_ContactLatched(&s_motor) && ms_i > 0)
        {
            static int after = 0;
            if (++after > 60) { break; }
        }
    }
    /* Probe step */
    Motor_Hold(&s_motor, 0.7f, 1e6f);
    for (int ms_i = 0; ms_i < 120; ms_i++)
    {
        HostHal_RunMs(1);
        motor_state_t ms;
        Motor_Snapshot(&s_motor, &ms);
        if (ms_i % 5 == 0)
        {
            printf("probe,%d,%.4f,%.4f,%.3f,%.3f,%.5f,%.5f\n", ms_i, (double) s_sim.theta_m, (double) (s_sim.theta_m - p.object_angle),
                   (double) Sim_LoadAngle(&s_sim, ms.angle_cmd_rad), (double) ms.i_dq.x,
                   (double) ms.load.bemf_int_q_vs, (double) ms.load.bemf_int_d_vs);
        }
    }
    return 0;
}
