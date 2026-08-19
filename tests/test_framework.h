/**
 * @file    test_framework.h
 * @brief   Tiny assertion-based test harness (no external dependencies).
 *
 * Each test file defines test functions and registers them in a table; the
 * runner reports pass/fail counts and returns non-zero if anything failed so
 * `make test` fails the CI job. Kept deliberately minimal so the tests build
 * with the same freestanding-friendly toolchain as the firmware.
 */
#ifndef RAS_TEST_FRAMEWORK_H
#define RAS_TEST_FRAMEWORK_H

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

extern int g_tf_checks;
extern int g_tf_failures;

#define TF_INIT() int g_tf_checks = 0; int g_tf_failures = 0;

#define CHECK(cond)                                                          \
    do {                                                                     \
        g_tf_checks++;                                                       \
        if (!(cond)) {                                                       \
            g_tf_failures++;                                                 \
            printf("    FAIL %s:%d: CHECK(%s)\n", __FILE__, __LINE__, #cond);\
        }                                                                    \
    } while (0)

#define CHECK_NEAR(a, b, tol)                                                \
    do {                                                                     \
        g_tf_checks++;                                                       \
        const double _da = (double)(a), _db = (double)(b);                   \
        if (fabs(_da - _db) > (double)(tol)) {                              \
            g_tf_failures++;                                                 \
            printf("    FAIL %s:%d: |%s - %s| = %g > %g\n",                  \
                   __FILE__, __LINE__, #a, #b, fabs(_da - _db), (double)(tol));\
        }                                                                    \
    } while (0)

#define RUN_TEST(fn)                                                         \
    do {                                                                     \
        const int before = g_tf_failures;                                   \
        printf("  %-40s", #fn);                                             \
        fn();                                                                \
        printf("%s\n", (g_tf_failures == before) ? " ok" : " FAILED");      \
    } while (0)

#define TF_SUMMARY()                                                        \
    do {                                                                     \
        printf("\n%s: %d checks, %d failures\n",                            \
               (g_tf_failures == 0) ? "PASS" : "FAIL",                      \
               g_tf_checks, g_tf_failures);                                 \
        return (g_tf_failures == 0) ? 0 : 1;                                \
    } while (0)

#endif /* RAS_TEST_FRAMEWORK_H */
