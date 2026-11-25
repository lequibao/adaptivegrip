#include "ag_test.h"
#include "sim_motor.h"
#include "gripper/compliance_estimator.h"

/*
 * Drive the estimator with a synthetic flux odometer: a bias of 0.10 V per A along d (resistive model error) plus
 * an optional motion pulse on q after the step. The odometer is what the motor layer would have integrated.
 */
static ag_compliance_result_t RunProbe(const ag_config_t *cfg, float dt, float pulse_v, float pulse_s)
{
    compliance_estimator_t ce;
    Compliance_Init(&ce, cfg, dt);
    float i_now = 0.3f;
    float i_after = Compliance_Start(&ce, i_now, 1.2f, 0.0f);
    float i_applied = i_now;
    float t_after_step = -1.0f;

    motor_state_t ms;
    memset(&ms, 0, sizeof(ms));
    bool done = false;
    int guard = 0;
    while (!done && guard++ < 100000)
    {
        if (ce.step_requested)
        {
            Compliance_StepApplied(&ce, &ms);   /* odometer start = before the step */
            i_applied = i_after;
            t_after_step = 0.0f;
        }
        /* advance the odometer by one gripper period of synthetic back-EMF */
        float ed = 0.10f * i_applied;
        float eq = 0.0f;
        if (t_after_step >= 0.0f)
        {
            if (t_after_step > 0.004f && t_after_step <= 0.004f + pulse_s + 1e-6f)
            {
                eq = pulse_v;
            }
            t_after_step += dt;
        }
        ms.load.bemf_int_d_vs   += ed * dt;
        ms.load.bemf_int_q_vs   += eq * dt;
        ms.load.bemf_int_abs_vs += sqrtf(ed * ed + eq * eq) * dt;
        done = Compliance_Update(&ce, &ms);
    }
    return *Compliance_Result(&ce);
}

void Test_Compliance(void)
{
    TEST_SUITE("compliance_estimator");
    ag_config_t cfg;
    Config_LoadDefaults(&cfg);
    Sim_ReferenceMotor(&cfg);
    cfg.motor.kt_nm_per_a = 0.165f;      /* -> lambda = 2.2 mWb at 50 pole pairs */
    cfg.motor.flux_linkage_wb = 0.0f;
    Config_Derive(&cfg);
    cfg.grip.compliance_probe_delta_a = 0.3f;
    cfg.grip.compliance_soft_threshold = 0.15f;
    cfg.grip.compliance_rigid_threshold = 0.03f;
    cfg.grip.load_angle_target_rad = 1.2f;
    float dt = 0.004f;
    /* Field spring in this configuration: K_f = Kt * I_after * pp * cos(1.2) = 0.165*0.6*50*0.362 = 1.79 Nm/rad;
     * torque increment dT = Kt * dI * sin(1.2) = 0.0461 Nm. */

    /* Rigid: no motion; the current-dependent bias must not integrate as motion. */
    ag_compliance_result_t r = RunProbe(&cfg, dt, 0.0f, 0.0f);
    CHECK(r.valid);
    CHECK_MSG(r.object_class == AG_OBJECT_RIGID, "rel=%g measured=%g", (double) r.relative_compliance, (double) r.measured_compliance);
    CHECK(r.relative_compliance < 0.01f);
    CHECK_NEAR(r.field_stiffness, 1.79f, 0.05);   /* no motion -> mid angle = start angle */

    /* Soft: 0.2 V for 60 ms -> 0.012 V*s, beyond 2*lambda (4.4 mV*s) so the path integral is used:
     * 0.012 / 2.2 mWb = 5.45 rad e -> 0.109 rad mech -> measured 0.363 rad/A. More motion than the field spring
     * alone allows -> "very soft" clamp at 5 % of K_f; K_f is taken at the mid angle, which clamps to 0.1 rad
     * (cos 0.995): K_f = 0.165*0.6*50*0.995 = 4.93 -> rel = 0.165 / (0.05 * 4.93) = 0.67 rad/A. */
    r = RunProbe(&cfg, dt, 0.2f, 0.060f);
    CHECK(r.valid);
    CHECK_MSG(r.object_class == AG_OBJECT_SOFT, "rel=%g", (double) r.relative_compliance);
    CHECK_NEAR(r.measured_compliance, 0.363f, 0.08);
    CHECK_NEAR(r.relative_compliance, 0.67f, 0.1);

    /* Medium: 0.0333 V for 36 ms -> 1.2 mV*s -> 2 asin(1.2/4.4) = 0.553 rad e -> 11.1 mrad mech ->
     * C_m = 11.1e-3 / 0.0461 = 0.240 rad/Nm; K_f at the mid angle (1.2 - 0.28 = 0.92 rad, cos 0.605) =
     * 0.165*0.6*50*0.605 = 3.0 -> k_obj = 4.16 - 3.0 = 1.16 -> rel = 0.165 / 1.16 = 0.14 rad/A (medium). */
    r = RunProbe(&cfg, dt, 0.05f * (2.0f / 3.0f), 0.036f);
    CHECK_MSG(r.object_class == AG_OBJECT_MEDIUM, "rel=%g measured=%g", (double) r.relative_compliance, (double) r.measured_compliance);
    CHECK_NEAR(r.relative_compliance, 0.14f, 0.05);

    /* Unknown flux linkage: value reported, no class. */
    ag_config_t unk;
    Config_LoadDefaults(&unk);
    Sim_ReferenceMotor(&unk);
    r = RunProbe(&unk, dt, 0.2f, 0.060f);
    CHECK(!r.valid);
    CHECK(r.object_class == AG_OBJECT_UNKNOWN);
    CHECK(r.relative_compliance > 0.0f);

    CHECK(strcmp(Compliance_ClassName(AG_OBJECT_SOFT), "soft") == 0);
}
