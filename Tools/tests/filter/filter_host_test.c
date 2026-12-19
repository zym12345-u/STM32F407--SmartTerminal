/* filter_host_test.c
 * Filter（3 点中值 + α=1/4 一阶低通，Q8 定点）主机侧单测：编译真实 Filter.c。
 * 验证点：首次装载、阶跃响应逐拍序列与收敛、无超调、单次尖峰被中值挡掉、
 *         负向阶跃无溢出、NULL 安全。
 * 运行：powershell -ExecutionPolicy Bypass -File Tools\tests\filter\run.ps1
 */
#include <stdio.h>
#include <string.h>

#include "Filter.h"

static int g_pass = 0;
static int g_fail = 0;

static void check(int cond, const char *name)
{
    if (cond)
    {
        g_pass++;
        printf("PASS  %s\n", name);
    }
    else
    {
        g_fail++;
        printf("FAIL  %s\n", name);
    }
}

static void test_first_update(void)
{
    MedianIir_t f;
    memset(&f, 0, sizeof(f));
    check(Filter_Update(&f, 250) == 250, "first update loads value directly");
    check(Filter_Update(&f, 250) == 250, "steady input returns same value");
}

static void test_step_response(void)
{
    static const int32_t expect[10] = { 250, 338, 403, 452, 489, 517, 538, 553, 565, 574 };
    MedianIir_t f;
    int32_t y = 0;
    int i;
    int seqOk = 1;

    Filter_Init(&f, 250);
    for (i = 0; i < 10; i++)
    {
        y = Filter_Update(&f, 600);
        if (y != expect[i])
        {
            seqOk = 0;
            printf("      step[%d]=%ld expect=%ld\n", i, (long)y, (long)expect[i]);
        }
    }
    check(seqOk, "step 250->600 first 10 samples match reference sequence");
    check(expect[7] > 550, "OT threshold (550) crossed at sample 8");

    for (i = 0; i < 40; i++)
    {
        y = Filter_Update(&f, 600);
        if (y > 600)
        {
            break;
        }
    }
    check((y >= 599) && (y <= 600), "step response converges to 600 without overshoot");
}

static void test_spike_rejected(void)
{
    MedianIir_t f;
    int i;
    int ok = 1;

    Filter_Init(&f, 250);
    for (i = 0; i < 3; i++)
    {
        if (Filter_Update(&f, 250) != 250)
        {
            ok = 0;
        }
    }
    if (Filter_Update(&f, 900) != 250)       /* 单次尖峰：3 点中值取 250 */
    {
        ok = 0;
    }
    for (i = 0; i < 3; i++)
    {
        if (Filter_Update(&f, 250) != 250)
        {
            ok = 0;
        }
    }
    check(ok != 0, "single spike 900 rejected by median-of-3");
}

static void test_negative_step(void)
{
    MedianIir_t f;
    int32_t y = 600;
    int i;
    int mono = 1;

    Filter_Init(&f, 600);
    for (i = 0; i < 40; i++)
    {
        int32_t n = Filter_Update(&f, -50);
        if (n > y)
        {
            mono = 0;
        }
        if (n < -50)
        {
            mono = 0;
        }
        y = n;
    }
    check(mono != 0, "negative step monotonic, no underflow/overshoot");
    check((y >= -51) && (y <= -49), "negative step converges to -50");
}

static void test_null_safe(void)
{
    Filter_Init(NULL, 1);
    check(Filter_Update(NULL, 123) == 123, "NULL filter returns input unchanged");
}

int main(void)
{
    test_first_update();
    test_step_response();
    test_spike_rejected();
    test_negative_step();
    test_null_safe();

    printf("\n== filter host test: %d passed, %d failed ==\n", g_pass, g_fail);
    return (g_fail == 0) ? 0 : 1;
}
