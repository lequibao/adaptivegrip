#include "ag_test.h"

int g_test_failures = 0;
int g_test_checks   = 0;

int main(void)
{
    Test_Math();
    Test_Fmt();
    Test_Config();
    Test_CurrentSense();
    Test_Contact();
    Test_Compliance();
    Test_MotorSim();
    Test_GripperSim();
    Test_RefAngle();
    Test_FrictionMap();

    printf("\n%d checks, %d failures\n", g_test_checks, g_test_failures);
    return (g_test_failures == 0) ? 0 : 1;
}
