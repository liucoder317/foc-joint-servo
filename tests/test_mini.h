#ifndef TEST_MINI_H
#define TEST_MINI_H

#include <math.h>
#include <stdbool.h>
#include <stdio.h>

static int g_test_total = 0;
static int g_test_failed = 0;
static bool g_cur_failed = false;

#define ASSERT_TRUE(cond)                                                     \
    do                                                                        \
    {                                                                         \
        if (!(cond))                                                          \
        {                                                                     \
            printf("  [FAIL] %s:%d: condition failed: %s\n",                  \
                   __FILE__, __LINE__, #cond);                                \
            g_cur_failed = true;                                              \
            return;                                                           \
        }                                                                     \
    } while (0)

#define ASSERT_FLOAT_NEAR(actual, expected, tol)                              \
    do                                                                        \
    {                                                                         \
        const float act_val_ = (actual);                                      \
        const float exp_val_ = (expected);                                    \
        const float tol_val_ = (tol);                                         \
        if (!isfinite(act_val_) || !isfinite(exp_val_) ||                     \
            (fabsf(act_val_ - exp_val_) > tol_val_))                          \
        {                                                                     \
            printf("  [FAIL] %s:%d: %s = %.6f, expected %.6f (tol %.6f)\n",   \
                   __FILE__, __LINE__, #actual,                               \
                   (double)act_val_, (double)exp_val_, (double)tol_val_);     \
            g_cur_failed = true;                                              \
            return;                                                           \
        }                                                                     \
    } while (0)

#define RUN_TEST(fn)                                                          \
    do                                                                        \
    {                                                                         \
        g_test_total++;                                                       \
        g_cur_failed = false;                                                 \
        fn();                                                                 \
        if (g_cur_failed)                                                     \
        {                                                                     \
            g_test_failed++;                                                  \
            printf("[FAILED] %s\n", #fn);                                     \
        }                                                                     \
        else                                                                  \
        {                                                                     \
            printf("[PASSED] %s\n", #fn);                                     \
        }                                                                     \
    } while (0)

#define TEST_SUMMARY()                                                        \
    do                                                                        \
    {                                                                         \
        printf("----------------------------------------\n");                 \
        printf("Tests run: %d, Passed: %d, Failed: %d\n",                     \
               g_test_total, g_test_total - g_test_failed, g_test_failed);    \
        return (g_test_failed == 0) ? 0 : 1;                                  \
    } while (0)

#endif /* TEST_MINI_H */
