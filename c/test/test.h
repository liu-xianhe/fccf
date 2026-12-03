#ifndef TEST_H
#define TEST_H

#include <stdint.h>
#include <stdio.h>

/* 极简断言: 打印结果并计数, 由 TEST_REPORT() 汇总;
 * 用法: TEST(expr); ... return TEST_REPORT(); */
static int g_test_all;
static int g_test_fail;

#define TEST(code)                            \
    do {                                      \
        g_test_all++;                         \
        if (code) {                           \
            printf("[ok] %s\n", #code);       \
        } else {                              \
            g_test_fail++;                    \
            printf("[no] %s\n", #code);       \
        }                                     \
    } while (0)

/* 有失败返回 1, 全部通过返回 0, 便于 CI 判定 */
#define TEST_REPORT()                                                          \
    (printf("--- %d/%d passed\n", g_test_all - g_test_fail, g_test_all),       \
     (g_test_fail != 0))

#endif /* TEST_H */
