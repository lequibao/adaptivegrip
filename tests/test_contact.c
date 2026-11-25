#include "ag_test.h"
#include "sim_motor.h"
#include "gripper/contact_detection.h"

static void Contact_FeedN(contact_detector_t *cd, motor_state_t *ms, int n, bool *result)
{
    for (int k = 0; k < n; k++)
    {
        *result = Contact_Update(cd, ms);
    }
}

void Test_Contact(void)
{
    TEST_SUITE("contact_detection");
    ag_config_t cfg;
    Config_LoadDefaults(&cfg);
    Sim_ReferenceMotor(&cfg);
    cfg.contact.minimum_close_time_ms = 100.0f;
    cfg.contact.contact_debounce_ms   = 20.0f;
    cfg.contact.confidence_threshold  = 0.7f;
    float dt = 0.004f; /* 250 Hz */

    contact_detector_t cd;
    Contact_Init(&cd, &cfg, dt);

    motor_state_t ms;
    memset(&ms, 0, sizeof(ms));
    ms.velocity_cmd_rad_s = 3.0f;
    ms.load.contact_confidence = 0.95f;
    ms.load.load_angle_valid = true;
    ms.load.load_metric = 0.9f;

    bool det = false;
    /* Not armed: nothing. */
    Contact_FeedN(&cd, &ms, 100, &det);
    CHECK(!det);

    /* Armed but inside the minimum close time: gated. */
    Contact_Start(&cd, 0.0f);
    Contact_FeedN(&cd, &ms, 20, &det);   /* 80 ms */
    CHECK(!det);

    /* After the gate, debounce (20 ms = 5 ticks) then detect. */
    Contact_FeedN(&cd, &ms, 6, &det);    /* 24 ms past the gate ... */
    CHECK(!det);                          /* 6 ticks include the one that crosses the 100 ms gate */
    Contact_FeedN(&cd, &ms, 5, &det);
    CHECK(det);
    CHECK(Contact_Update(&cd, &ms));      /* sticky */

    /* Re-arm; low confidence never detects. */
    Contact_Start(&cd, 0.0f);
    ms.load.contact_confidence = 0.2f;
    ms.load.load_metric = 0.2f;
    Contact_FeedN(&cd, &ms, 500, &det);
    CHECK(!det);

    /* Velocity below the minimum: gated even with high confidence. */
    ms.load.contact_confidence = 0.95f;
    ms.velocity_cmd_rad_s = 0.05f;
    Contact_FeedN(&cd, &ms, 500, &det);
    CHECK(!det);

    /* Observer-locked velocity collapse triggers on its own. */
    Contact_Start(&cd, 0.0f);
    ms.velocity_cmd_rad_s = 3.0f;
    ms.load.contact_confidence = 0.0f;
    ms.load.load_metric = 0.0f;
    ms.load.load_angle_valid = false;
    ms.observer_locked = true;
    ms.velocity_est_rad_s = 2.9f;
    Contact_FeedN(&cd, &ms, 60, &det);
    CHECK(!det);
    ms.velocity_est_rad_s = 0.1f;
    Contact_FeedN(&cd, &ms, 10, &det);
    CHECK(det);

    /* Torque threshold path. */
    Contact_Start(&cd, 0.0f);
    ms.observer_locked = false;
    cfg.contact.torque_threshold_nm = 0.1f;
    ms.load.torque_valid = true;
    ms.load.estimated_torque_nm = 0.05f;
    Contact_FeedN(&cd, &ms, 60, &det);
    CHECK(!det);
    ms.load.estimated_torque_nm = 0.2f;
    Contact_FeedN(&cd, &ms, 10, &det);
    CHECK(det);
}
