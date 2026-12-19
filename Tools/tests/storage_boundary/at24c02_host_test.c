/* at24c02_host_test.c
 * 24C02 驱动主机侧边界单测：编译真实 bsp_24C02.c，用 256B 内存模拟 EEPROM
 * （含 8B 页回绕、写周期 ACK 轮询、WP 写保护静默丢弃），验证越界、翻页切分、
 * ACK 轮询超时、WP 回读校验、总线失败兜底。
 * 运行：powershell -ExecutionPolicy Bypass -File Tools\tests\storage_boundary\run.ps1
 */
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "cmsis_os2.h"
#include "bsp_24C02.h"

/* ---------- 假 24C02 + I2CBus ---------- */
static uint8_t g_ee[256];
static int     g_devPresent = 1;
static int     g_wp = 0;            /* 1 = WP 拉高：写仍回 ACK 但数据不生效 */
static int     g_busFail = 0;       /* 总线错误：读写都返回失败 */
static int     g_neverReady = 0;    /* ACK 轮询永远收不到 ACK（写周期卡死） */
static int     g_busyMs = 0;        /* 剩余写周期（ms） */
static int     g_writeBusyMs = 5;   /* 每次写后的内部写周期 */
static int     g_delayCalls = 0;
static int     g_probeCalls = 0;
static char    g_lastLog[400];

static void fake_reset(void)
{
    memset(g_ee, 0xFF, sizeof(g_ee));
    g_devPresent = 1;
    g_wp = 0;
    g_busFail = 0;
    g_neverReady = 0;
    g_busyMs = 0;
    g_writeBusyMs = 5;
    g_delayCalls = 0;
    g_probeCalls = 0;
    g_lastLog[0] = '\0';
}

int Stub_UartPrintf(const char *fmt, ...)
{
    va_list ap;
    int n;

    va_start(ap, fmt);
    n = vsnprintf(g_lastLog, sizeof(g_lastLog), fmt, ap);
    va_end(ap);
    return n;
}

osKernelState_t osKernelGetState(void)
{
    return osKernelRunning;
}

void HAL_Delay(uint32_t ms)
{
    (void)ms;
}

int osDelay(uint32_t ticks)
{
    g_delayCalls++;
    if (g_busyMs > 0)
    {
        if ((int)ticks >= g_busyMs)
        {
            g_busyMs = 0;
        }
        else
        {
            g_busyMs -= (int)ticks;
        }
    }
    return 0;
}

uint8_t I2CBus_Init(void)
{
    return 0U;
}

void I2CBus_Lock(void)
{
}

void I2CBus_Unlock(void)
{
}

uint8_t I2CBus_Probe(uint8_t addr8)
{
    (void)addr8;
    g_probeCalls++;
    if ((g_devPresent == 0) || (g_busFail != 0) || (g_neverReady != 0) || (g_busyMs > 0))
    {
        return 1U;
    }
    return 0U;
}

uint8_t I2CBus_WriteRaw(uint8_t addr8, const uint8_t *pData, uint16_t len)
{
    uint8_t  memAddr;
    uint8_t  pageBase;
    uint16_t i;

    (void)addr8;
    if ((g_devPresent == 0) || (g_busFail != 0) || (pData == NULL) || (len < 1U))
    {
        return 1U;
    }
    memAddr = pData[0];
    pageBase = (uint8_t)(memAddr & 0xF8U);
    if (g_wp == 0)
    {
        for (i = 1U; i < len; i++)
        {
            /* 模拟硬件页内回绕：地址只在本页 8B 内递增，跨页会盖掉页首 */
            uint8_t off = (uint8_t)((memAddr + (uint8_t)(i - 1U)) & 0x07U);
            g_ee[(uint16_t)pageBase + off] = pData[i];
        }
    }
    g_busyMs = g_writeBusyMs;           /* 进入内部写周期 */
    return 0U;
}

uint8_t I2CBus_WriteReadRaw(uint8_t addr8, const uint8_t *pWr, uint16_t wrLen,
                            uint8_t *pRd, uint16_t rdLen)
{
    uint16_t i;
    uint8_t  memAddr;

    (void)addr8;
    if ((g_devPresent == 0) || (g_busFail != 0) || (g_busyMs > 0) ||
        (pWr == NULL) || (pRd == NULL) || (wrLen < 1U) || (rdLen < 1U))
    {
        return 1U;
    }
    memAddr = pWr[0];
    for (i = 0U; i < rdLen; i++)
    {
        pRd[i] = g_ee[(uint8_t)(memAddr + (uint8_t)i)];
    }
    return 0U;
}

/* ---------- 断言 ---------- */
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

static void test_init_selftest(void)
{
    static const uint8_t pattern[8] = { 0x11U, 0x22U, 0x33U, 0x44U, 0x55U, 0x66U, 0x77U, 0x88U };

    printf("-- test_init_selftest --\n");
    fake_reset();
    g_devPresent = 0;
    check(AT24C02_Init() == 1U, "init fails when device absent");

    fake_reset();
    check(AT24C02_Init() == 0U, "init + selftest ok when device present");
    check(strstr(g_lastLog, "selftest ok") != NULL, "selftest log ok");
    check(memcmp(&g_ee[0xF8], pattern, 8U) == 0, "selftest page 0xF8 written with pattern");
}

static void test_bounds(void)
{
    uint8_t buf[260];

    printf("-- test_bounds --\n");
    fake_reset();
    memset(buf, 0x5AU, sizeof(buf));

    check(AT24C02_ReadBytes(0U, NULL, 1U) == 1U, "read NULL rejected");
    check(AT24C02_ReadBytes(0U, buf, 0U) == 1U, "read num=0 rejected");
    check(AT24C02_ReadBytes(250U, buf, 7U) == 1U, "read 250+7 crossing 256 rejected");
    check(AT24C02_ReadBytes(250U, buf, 6U) == 0U, "read 250+6 ending at 256 allowed");
    check(AT24C02_ReadBytes(0U, buf, 256U) == 0U, "read whole 256B allowed");

    check(AT24C02_WriteBytes(0U, NULL, 1U) == 1U, "write NULL rejected");
    check(AT24C02_WriteBytes(0U, buf, 0U) == 1U, "write num=0 rejected");
    check(AT24C02_WriteBytes(254U, buf, 3U) == 1U, "write 254+3 crossing 256 rejected");
    check(AT24C02_WriteBytes(255U, buf, 2U) == 1U, "write 255+2 crossing 256 rejected");
    buf[0] = 0x5AU;                     /* 前面的 256B 整读把 buf 覆盖成 0xFF 了 */
    check(AT24C02_WriteBytes(255U, buf, 1U) == 0U, "write last byte 0xFF allowed");
    check(g_ee[0xFF] == 0x5AU, "last byte stored");
    check(AT24C02_WriteBytesVerify(254U, buf, 3U) == 1U, "verified write bounds rejected");
}

static void test_page_wrap_split(void)
{
    uint8_t data[20];
    uint8_t i;

    printf("-- test_page_wrap_split --\n");
    fake_reset();
    memset(g_ee, 0xA5, sizeof(g_ee));
    for (i = 0U; i < 20U; i++)
    {
        data[i] = (uint8_t)(i + 1U);
    }
    check(AT24C02_WriteBytes(0x06U, data, 20U) == 0U, "20B write at 0x06 ok (auto page split)");
    check(memcmp(&g_ee[0x06], data, 20U) == 0, "20B stored correctly across 3 page boundaries");
    check(g_ee[0x00] == 0xA5U, "page start byte 0x00 not wrapped over");
    check(g_ee[0x05] == 0xA5U, "byte before start untouched");
    check(g_ee[0x1A] == 0xA5U, "byte after end untouched");
}

static void test_busy_and_timeout(void)
{
    uint8_t data[8] = { 1U, 2U, 3U, 4U, 5U, 6U, 7U, 8U };

    printf("-- test_busy_and_timeout --\n");
    fake_reset();
    g_delayCalls = 0;
    g_probeCalls = 0;
    check(AT24C02_WriteBytes(0x20U, data, 8U) == 0U, "write ok after ACK polling");
    check(memcmp(&g_ee[0x20], data, 8U) == 0, "data stored after busy wait");
    check(g_delayCalls >= 5, "waited at least 5ms for write cycle");

    fake_reset();
    g_neverReady = 1;
    g_delayCalls = 0;
    check(AT24C02_WriteBytes(0x30U, data, 8U) == 1U, "write times out when ACK never arrives");
    check(g_delayCalls == 50, "ACK polling timed out after 50ms");
    g_neverReady = 0;
}

static void test_wp_verify(void)
{
    uint8_t data[8] = { 0x10U, 0x20U, 0x30U, 0x40U, 0x50U, 0x60U, 0x70U, 0x80U };

    printf("-- test_wp_verify --\n");
    fake_reset();
    g_wp = 1;
    check(AT24C02_WriteBytes(0x30U, data, 8U) == 0U, "raw write ACKs under WP");
    check(g_ee[0x30] == 0xFFU, "WP silently ignored data");
    check(AT24C02_WriteBytesVerify(0x30U, data, 8U) == 1U, "WriteBytesVerify catches WP");

    g_wp = 0;
    check(AT24C02_WriteBytesVerify(0x30U, data, 8U) == 0U, "WriteBytesVerify ok when WP released");
    check(memcmp(&g_ee[0x30], data, 8U) == 0, "verified write stored");

    g_wp = 1;
    check(AT24C02_WriteBytesVerify(0x06U, data, 8U) == 1U, "verify catches WP on unaligned page");
    g_wp = 0;
}

static void test_bus_fail(void)
{
    uint8_t data[8] = { 1U, 1U, 1U, 1U, 1U, 1U, 1U, 1U };
    uint8_t rd[8];

    printf("-- test_bus_fail --\n");
    fake_reset();
    g_busFail = 1;
    check(AT24C02_ReadBytes(0U, rd, 8U) == 1U, "read fails on bus error");
    check(AT24C02_WriteBytes(0x40U, data, 8U) == 1U, "write fails on bus error");
    check(AT24C02_WriteBytesVerify(0x40U, data, 8U) == 1U, "verified write fails on bus error");
    g_busFail = 0;
}

int main(void)
{
    test_init_selftest();
    test_bounds();
    test_page_wrap_split();
    test_busy_and_timeout();
    test_wp_verify();
    test_bus_fail();

    printf("\n== at24c02 host test: %d passed, %d failed ==\n", g_pass, g_fail);
    return (g_fail == 0) ? 0 : 1;
}
