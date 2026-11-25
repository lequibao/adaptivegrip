/**
 * @file ag_test.h
 * @brief Minimal dependency-free test harness.
 */
#ifndef AG_TEST_H
#define AG_TEST_H

#include <stdio.h>
#include <math.h>
#include <string.h>
#include <stdbool.h>

extern int g_test_failures;
extern int g_test_checks;

#define CHECK(cond) do { g_test_checks++; if (!(cond)) { g_test_failures++; \
    printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); } } while (0)

#define CHECK_NEAR(a, b, tol) do { g_test_checks++; double _a = (double)(a), _b = (double)(b); \
    if (fabs(_a - _b) > (double)(tol)) { g_test_failures++; \
    printf("  FAIL %s:%d: %s = %g, expected %g +/- %g\n", __FILE__, __LINE__, #a, _a, _b, (double)(tol)); } } while (0)

#define CHECK_MSG(cond, fmt, ...) do { g_test_checks++; if (!(cond)) { g_test_failures++; \
    printf("  FAIL %s:%d: %s (" fmt ")\n", __FILE__, __LINE__, #cond, __VA_ARGS__); } } while (0)

#define TEST_SUITE(name) printf("[%s]\n", name)

/* Suites (one function per test file). */
void Test_Math(void);
void Test_Fmt(void);
void Test_Config(void);
void Test_CurrentSense(void);
void Test_Contact(void);
void Test_Compliance(void);
void Test_MotorSim(void);
void Test_GripperSim(void);
void Test_RefAngle(void);
void Test_FrictionMap(void);

#endif /* AG_TEST_H */
