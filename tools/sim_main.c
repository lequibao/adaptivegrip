/**
 * @file sim_main.c
 * @brief Scripted simulation of a full gripper cycle; prints the firmware's own telemetry CSV to stdout.
 *
 *   ag_sim [object_stiffness_Nm_per_rad] [kt_Nm_per_A]
 *
 * Plot with: python tools/plot_telemetry.py < out.csv
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "app.h"
#include "system/fault_manager.h"
#include "hal_host.h"

static sim_motor_t s_sim;

static void Pump(uint32_t ms)
{
    char buf[4096];
    for (uint32_t t = 0; t < ms; t += 5u)
    {
        HostHal_RunMs(5);
        App_Step();
        size_t n = HostHal_ReadTx(buf, sizeof(buf));
        if (n > 0u)
        {
            fwrite(buf, 1u, n, stdout);
        }
    }
}

int main(int argc, char **argv)
{
    float k  = (argc > 1) ? (float) atof(argv[1]) : 20.0f;
    float kt = (argc > 2) ? (float) atof(argv[2]) : 0.165f;

    App_Init();
    Sim_ReferenceMotor(&g_app.cfg);      /* the simulation's 50-pole-pair reference motor */
    g_app.cfg.motor.kt_nm_per_a = kt;
    g_app.cfg.motor.params_verified = true;
    g_app.cfg.motor.flux_linkage_wb = 0.0f;
    g_app.cfg.control.observer_gamma = 0.0f;
    g_app.cfg.current_sense.shunt_power_rating_w = 1.0f;
    g_app.cfg.mechanics.geometry_verified = true;
    g_app.cfg.mechanics.finger_max_angle_rad = 1.5f;
    g_app.cfg.limits.max_finger_angle_rad = 1.6f;
    g_app.cfg.rates.telemetry_hz = 100u;
    g_app.telemetry_period_ms = 10u;
    Config_Derive(&g_app.cfg);
    Motor_Init(&g_app.motor, &g_app.cfg, 0.0f);
    Fault_Init();

    sim_params_t p;
    Sim_ReferenceParams(&p, &g_app.cfg);
    p.object_present = true;
    p.object_angle   = 0.8f;
    p.object_k       = k;
    p.stop_present   = true;
    p.stop_angle     = -0.25f;
    Sim_Init(&s_sim, &g_app.cfg, &p);
    HostHal_AttachSim(&s_sim);

    fprintf(stderr, "sim: reference motor, object_k=%.2f Nm/rad kt=%.3f\n", (double) k, (double) kt);

    Command_Execute(&g_app.command, "enable");   Pump(1200);
    Command_Execute(&g_app.command, "home");     Pump(3000);
    Command_Execute(&g_app.command, "close");    Pump(3500);
    Command_Execute(&g_app.command, "status");   Pump(50);
    Command_Execute(&g_app.command, "set_current 0.8"); Pump(800);
    Command_Execute(&g_app.command, "release");  Pump(2500);
    Command_Execute(&g_app.command, "status");   Pump(50);
    Command_Execute(&g_app.command, "disable");  Pump(100);

    fprintf(stderr, "sim: final state %s, faults 0x%lx, object force proxy %.4f Nm\n",
            Gripper_StateName(g_app.gripper.state), (unsigned long) Fault_Get(), (double) s_sim.object_force_proxy);
    return 0;
}
