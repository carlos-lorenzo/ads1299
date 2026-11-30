#ifndef TEST_COMMON_H
#define TEST_COMMON_H

#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

static int g_tests_run = 0;
static int g_tests_failed = 0;

#define TEST_ASSERT(cond) do {                                                \
        if (!(cond)) {                                                        \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);   \
            g_tests_failed++;                                                 \
            return;                                                           \
        }                                                                     \
    } while (0)

#define TEST_ASSERT_EQ_INT(expected, actual) do {                             \
        long long exp_v_ = (long long)(expected);                             \
        long long act_v_ = (long long)(actual);                               \
        if (exp_v_ != act_v_) {                                               \
            fprintf(stderr, "FAIL %s:%d: expected %lld, got %lld (%s)\n",     \
                    __FILE__, __LINE__, exp_v_, act_v_, #actual);             \
            g_tests_failed++;                                                 \
            return;                                                           \
        }                                                                     \
    } while (0)

#define TEST_ASSERT_EQ_U32(expected, actual) do {                             \
        uint32_t exp_v_ = (uint32_t)(expected);                               \
        uint32_t act_v_ = (uint32_t)(actual);                                 \
        if (exp_v_ != act_v_) {                                               \
            fprintf(stderr, "FAIL %s:%d: expected %u (0x%X), got %u (0x%X) (%s)\n", \
                    __FILE__, __LINE__, exp_v_, exp_v_, act_v_, act_v_, #actual); \
            g_tests_failed++;                                                 \
            return;                                                           \
        }                                                                     \
    } while (0)

#define TEST_ASSERT_DOUBLE_NEAR(expected, actual, tol) do {                   \
        double exp_d_ = (double)(expected);                                   \
        double act_d_ = (double)(actual);                                     \
        if (fabs(exp_d_ - act_d_) > (tol)) {                                  \
            fprintf(stderr, "FAIL %s:%d: expected %.9f, got %.9f (tol %.9g)\n", \
                    __FILE__, __LINE__, exp_d_, act_d_, (double)(tol));       \
            g_tests_failed++;                                                 \
            return;                                                           \
        }                                                                     \
    } while (0)

#define RUN_TEST(fn) do {                                                     \
        int before_ = g_tests_failed;                                         \
        g_tests_run++;                                                        \
        fn();                                                                 \
        if (g_tests_failed == before_) {                                      \
            printf("  PASS %s\n", #fn);                                       \
        }                                                                     \
    } while (0)

#define TEST_SUITE_MAIN(name)                                                 \
    printf("%s: %d run, %d failed\n", (name), g_tests_run, g_tests_failed);   \
    return (g_tests_failed == 0) ? 0 : 1

#endif /* TEST_COMMON_H */
