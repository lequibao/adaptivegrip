#include "ag_test.h"
#include "gripper/compliance_estimator.h"
#include "gripper/adaptive_grip.h"

/*
 * The class of an object from its relative compliance, and the hold current that follows from the class. The
 * figure itself is measured during the approach and is tested with the whole application (test_gripper_sim.c,
 * test_friction_map.c).
 */
void Test_Compliance(void)
{
    TEST_SUITE("compliance class and hold current");
    ag_config_t cfg;
    Config_LoadDefaults(&cfg);
    cfg.grip.compliance_rigid_threshold = 15.0f;     /* the finger's limits, rad/A at the motor */
    cfg.grip.compliance_soft_threshold  = 16.0f;

    CHECK(Compliance_Classify(&cfg, 12.0f, true) == AG_OBJECT_RIGID);
    CHECK(Compliance_Classify(&cfg, 15.0f, true) == AG_OBJECT_RIGID);      /* the limits themselves belong to the classes */
    CHECK(Compliance_Classify(&cfg, 15.5f, true) == AG_OBJECT_MEDIUM);     /* between them: no verdict on the board */
    CHECK(Compliance_Classify(&cfg, 16.0f, true) == AG_OBJECT_SOFT);
    CHECK(Compliance_Classify(&cfg, 40.0f, true) == AG_OBJECT_SOFT);
    CHECK(Compliance_Classify(&cfg, 0.0f, true) == AG_OBJECT_RIGID);
    /* A reading that is not valid is never classed, whatever its value. */
    CHECK(Compliance_Classify(&cfg, 12.0f, false) == AG_OBJECT_UNKNOWN);
    CHECK(Compliance_Classify(&cfg, 40.0f, false) == AG_OBJECT_UNKNOWN);

    CHECK(strcmp(Compliance_ClassName(AG_OBJECT_RIGID), "rigid") == 0);
    CHECK(strcmp(Compliance_ClassName(AG_OBJECT_MEDIUM), "medium") == 0);
    CHECK(strcmp(Compliance_ClassName(AG_OBJECT_SOFT), "soft") == 0);
    CHECK(strcmp(Compliance_ClassName(AG_OBJECT_UNKNOWN), "unknown") == 0);

    /* Hold current by class, never above the grip maximum. */
    cfg.grip.hold_current_soft_a    = 0.30f;
    cfg.grip.hold_current_medium_a  = 0.40f;
    cfg.grip.hold_current_rigid_a   = 0.50f;
    cfg.grip.hold_current_unknown_a = 0.35f;
    cfg.grip.grip_current_max_a     = 0.80f;
    CHECK_NEAR(Adaptive_HoldCurrent(&cfg, AG_OBJECT_SOFT), 0.30f, 1e-6);
    CHECK_NEAR(Adaptive_HoldCurrent(&cfg, AG_OBJECT_MEDIUM), 0.40f, 1e-6);
    CHECK_NEAR(Adaptive_HoldCurrent(&cfg, AG_OBJECT_RIGID), 0.50f, 1e-6);
    CHECK_NEAR(Adaptive_HoldCurrent(&cfg, AG_OBJECT_UNKNOWN), 0.35f, 1e-6);
    cfg.grip.grip_current_max_a     = 0.45f;
    CHECK_NEAR(Adaptive_HoldCurrent(&cfg, AG_OBJECT_RIGID), 0.45f, 1e-6);
    CHECK_NEAR(Adaptive_HoldCurrent(&cfg, AG_OBJECT_SOFT), 0.30f, 1e-6);
}
