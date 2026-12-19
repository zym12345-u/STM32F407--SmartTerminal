/* w25q128_host_test.c
 * W25Q128 驱动主机侧边界单测：编译真实 bsp_W25Q128.c（-DW25Q_HOST_TEST），
 * 用内存数组 + SPI 命令解析模拟 W25Q 器件，验证越界拒绝、跨页切分、字库保护边界、
 * WEL 写使能校验与重试、BUSY 超时软复位重试、CRC32 口径。
 * 运行：powershell -ExecutionPolicy Bypass -File Tools\tests\storage_boundary\run.ps1
 */
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "cmsis_os2.h"
#include "bsp_W25Q128.h"

extern void W25Q128_TestSetInit(uint8_t ok);

/* ---------- 桩：HAL / FreeRTOS / 日志 / DWT ---------- */
StubDwt_t       g_stubDwt;
StubCoreDebug_t g_stubCoreDebug;
uint32_t        SystemCoreClock = 1000U;    /* CYCLES_PER_MS = 1，便于模拟毫秒超时 */

static char g_lastLog[400];
static int  g_delayCalls = 0;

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

int osDelay(uint32_t ticks)
{
    g_stubDwt.CYCCNT += ticks * (SystemCoreClock / 1000U);
    g_delayCalls++;
    return 0;
}

void Watchdog_Heartbeat(int task)
{
    (void)task;
}

HAL_StatusTypeDef HAL_SPI_Init(SPI_HandleTypeDef *hspi)
{
    (void)hspi;
    return HAL_OK;
}

void HAL_GPIO_Init(GPIO_TypeDef *GPIOx, GPIO_InitTypeDef *GPIO_Init)
{
    (void)GPIOx;
    (void)GPIO_Init;
}

/* ---------- 假 W25Q128 器件 ---------- */
static uint8_t  g_flash[W25Q128_TOTAL_BYTES];
static int      g_spiBytes = 0;
static int      g_wel = 0;
static int      g_busy = 0;
static int      g_ignoreWel = 0;        /* 接下来 N 次 06h 被忽略（模拟 WP/命令丢失） */
static int      g_busyOnErase = 0;      /* 接受擦除后置 BUSY，直到软复位（超时用例） */
static int      g_resetCount = 0;
static int      g_eraseCount = 0;
static int      g_progCount = 0;
static uint8_t  g_cmd = 0U;
static int      g_bytePos = 0;
static uint32_t g_addr = 0UL;
static uint8_t  g_buf[400];
static int      g_bufLen = 0;
static int      g_saw66 = 0;

static void fake_reset(void)
{
    memset(g_flash, 0xFF, sizeof(g_flash));
    memset(&g_stubDwt, 0, sizeof(g_stubDwt));
    g_lastLog[0] = '\0';
    g_spiBytes = 0;
    g_wel = 0;
    g_busy = 0;
    g_ignoreWel = 0;
    g_busyOnErase = 0;
    g_resetCount = 0;
    g_eraseCount = 0;
    g_progCount = 0;
    g_cmd = 0U;
    g_bytePos = 0;
    g_addr = 0UL;
    g_bufLen = 0;
    g_saw66 = 0;
    g_delayCalls = 0;
    W25Q128_TestSetInit(1U);
}

static void fake_finalize(void)
{
    if (g_cmd == 0x06U)                     /* 写使能 */
    {
        if (g_ignoreWel > 0)
        {
            g_ignoreWel--;
            g_wel = 0;
        }
        else
        {
            g_wel = 1;
        }
    }
    else if (g_cmd == 0x20U)                /* 4KB 扇区擦 */
    {
        if (g_wel != 0)
        {
            memset(&g_flash[g_addr & ~0x0FFFU], 0xFF, 4096U);
            g_eraseCount++;
            g_wel = 0;
            if (g_busyOnErase != 0)
            {
                g_busy = 1;
            }
        }
    }
    else if (g_cmd == 0x02U)                /* 页编程：模拟页内回绕（真实硬件行为） */
    {
        int i;
        uint32_t pageBase = g_addr & ~0xFFUL;
        uint32_t off = g_addr & 0xFFUL;

        if (g_wel != 0)
        {
            for (i = 0; i < g_bufLen; i++)
            {
                uint32_t idx = pageBase + ((off + (uint32_t)i) & 0xFFUL);
                g_flash[idx] = (uint8_t)(g_flash[idx] & g_buf[i]);   /* NOR: 只能 1→0 */
            }
            g_progCount++;
            g_wel = 0;
        }
    }
    else if (g_cmd == 0x66U)                /* 软复位第一步：Enable Reset */
    {
        g_saw66 = 1;
    }
    else if (g_cmd == 0x99U)                /* 软复位第二步：Reset Device */
    {
        if (g_saw66 != 0)
        {
            g_resetCount++;
            g_wel = 0;
            g_busy = 0;
            g_saw66 = 0;
        }
    }
    else
    {
        /* 0x9F/0x90/0x05/0x03：只读命令，无副作用 */
    }
}

void HAL_GPIO_WritePin(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin, int PinState)
{
    (void)GPIOx;
    if (GPIO_Pin != GPIO_PIN_13)
    {
        return;
    }
    if (PinState == GPIO_PIN_RESET)         /* CS 拉低：新事务开始 */
    {
        g_cmd = 0U;
        g_bytePos = 0;
        g_addr = 0UL;
        g_bufLen = 0;
    }
    else                                    /* CS 拉高：提交事务 */
    {
        fake_finalize();
    }
}

HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *hspi, uint8_t *pTxData,
                                          uint8_t *pRxData, uint16_t Size, uint32_t Timeout)
{
    uint8_t tx;
    uint8_t rx = 0xFFU;

    (void)hspi;
    (void)Timeout;
    if (Size != 1U)
    {
        return HAL_ERROR;
    }
    tx = pTxData[0];
    g_spiBytes++;

    if (g_cmd == 0U)
    {
        g_cmd = tx;
        g_bytePos = 1;
    }
    else
    {
        switch (g_cmd)
        {
            case 0x9FU:
                if (g_bytePos == 1)
                {
                    rx = 0xEFU;
                }
                else if (g_bytePos == 2)
                {
                    rx = 0x40U;
                }
                else
                {
                    rx = 0x18U;
                }
                g_bytePos++;
                break;
            case 0x90U:
                if (g_bytePos <= 3)
                {
                    rx = 0xFFU;
                }
                else if (g_bytePos == 4)
                {
                    rx = 0xEFU;
                }
                else
                {
                    rx = 0x17U;
                }
                g_bytePos++;
                break;
            case 0x05U:
                rx = (uint8_t)((g_busy != 0 ? 0x01U : 0U) | (g_wel != 0 ? 0x02U : 0U));
                g_bytePos++;
                break;
            case 0x20U:
            case 0x02U:
            case 0x03U:
                if (g_bytePos <= 3)
                {
                    g_addr = ((g_addr << 8U) | (uint32_t)tx) & 0x00FFFFFFUL;
                }
                else if (g_cmd == 0x02U)
                {
                    if (g_bufLen < (int)sizeof(g_buf))
                    {
                        g_buf[g_bufLen++] = tx;
                    }
                }
                else if (g_cmd == 0x03U)
                {
                    rx = g_flash[g_addr & 0x00FFFFFFUL];
                    g_addr = (g_addr + 1UL) & 0x00FFFFFFUL;
                }
                else
                {
                    /* 0x20 地址后无数据 */
                }
                g_bytePos++;
                break;
            default:
                g_bytePos++;
                break;
        }
    }
    pRxData[0] = rx;
    return HAL_OK;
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

static void check_log(const char *sub, const char *name)
{
    int ok = (strstr(g_lastLog, sub) != NULL);

    check(ok, name);
    if (!ok)
    {
        printf("      last log: %s", g_lastLog);
    }
}

static void test_args_rejected(void)
{
    uint8_t buf[600];
    int     before;

    printf("-- test_args_rejected --\n");
    fake_reset();
    before = g_spiBytes;
    check(W25Q128_ReadData(0U, NULL, 1U) == HAL_ERROR, "ReadData NULL rejected");
    check(W25Q128_ReadData(0U, buf, 0U) == HAL_ERROR, "ReadData num=0 rejected");
    check(W25Q128_ReadData(W25Q128_TOTAL_BYTES, buf, 1U) == HAL_ERROR, "ReadData addr=16MB rejected");
    check(W25Q128_ReadData(W25Q128_TOTAL_BYTES - 4U, buf, 5U) == HAL_ERROR,
          "ReadData crossing 16MB rejected");
    check(W25Q128_ReadData(0xFFFFFFF0UL, buf, 32U) == HAL_ERROR, "ReadData addr overflow rejected");
    check(g_spiBytes == before, "ReadData rejects issued zero SPI bytes");

    before = g_spiBytes;
    check(W25Q128_PageProgram(0U, NULL, 8U) == HAL_ERROR, "PageProgram NULL rejected");
    check(W25Q128_PageProgram(0U, buf, 0U) == HAL_ERROR, "PageProgram len=0 rejected");
    check(W25Q128_PageProgram(0U, buf, 257U) == HAL_ERROR, "PageProgram len=257 rejected");
    check(W25Q128_PageProgram(0xF0U, buf, 32U) == HAL_ERROR, "PageProgram cross-page rejected");
    check(W25Q128_PageProgram(0x101U, buf, 256U) == HAL_ERROR, "PageProgram 0x101+256 rejected");
    check(W25Q128_PageProgram(W25Q128_GBK_BASE, buf, 1U) == HAL_ERROR, "PageProgram at GBK base rejected");
    check(W25Q128_PageProgram(W25Q128_GBK_BASE - 16U, buf, 32U) == HAL_ERROR,
          "PageProgram crossing into GBK rejected");
    check(W25Q128_PageProgram(0xFFFFFFF0UL, buf, 32U) == HAL_ERROR,
          "PageProgram addr overflow rejected");
    check(g_spiBytes == before, "PageProgram rejects issued zero SPI bytes");

    before = g_spiBytes;
    check(W25Q128_SectorErase4K(W25Q128_GBK_BASE) == HAL_ERROR, "Erase at GBK base rejected");
    check(W25Q128_SectorErase4K(W25Q128_GBK_BASE + 0xFFFU) == HAL_ERROR,
          "Erase 0xA00FFF rejected (aligned to GBK sector)");
    check(W25Q128_SectorErase4K(0xFFFFFFF0UL) == HAL_ERROR, "Erase addr overflow rejected");
    check(g_spiBytes == before, "Erase rejects issued zero SPI bytes");

    check(W25Q128_EraseRange(0x1001U, 0x1000U) == HAL_ERROR, "EraseRange unaligned addr rejected");
    check(W25Q128_EraseRange(0x1000U, 0x800U) == HAL_ERROR, "EraseRange size not 4KB multiple rejected");
    check(W25Q128_EraseRange(0x1000U, 0U) == HAL_ERROR, "EraseRange size=0 rejected");
    check(W25Q128_EraseRange(W25Q128_GBK_BASE - 0x1000U, 0x2000U) == HAL_ERROR,
          "EraseRange crossing into GBK rejected");
    check(W25Q128_EraseRange(W25Q128_GBK_BASE, 0x1000U) == HAL_ERROR, "EraseRange at GBK rejected");
    check(g_spiBytes == before, "EraseRange rejects issued zero SPI bytes");

    check(W25Q128_WriteRange(0U, NULL, 8U) == HAL_ERROR, "WriteRange NULL rejected");
    check(W25Q128_WriteRange(0U, buf, 0U) == HAL_ERROR, "WriteRange size=0 rejected");
    check(W25Q128_WriteRange(W25Q128_GBK_BASE - 16U, buf, 32U) == HAL_ERROR,
          "WriteRange crossing into GBK rejected");
    check(W25Q128_WriteRange(W25Q128_GBK_BASE, buf, 1U) == HAL_ERROR, "WriteRange at GBK rejected");
    check(W25Q128_WriteRange(0xFFFFFFF0UL, buf, 32U) == HAL_ERROR,
          "WriteRange addr overflow rejected");
    check(g_spiBytes == before, "WriteRange rejects issued zero SPI bytes");

    check(W25Q128_Crc32Range(W25Q128_TOTAL_BYTES, 1U) == 0U, "Crc32Range at 16MB rejected");
    check(W25Q128_Crc32Range(W25Q128_TOTAL_BYTES - 4U, 8U) == 0U, "Crc32Range crossing 16MB rejected");

    W25Q128_TestSetInit(0U);
    check(W25Q128_ReadData(0U, buf, 1U) == HAL_ERROR, "ReadData before init rejected");
    check(W25Q128_PageProgram(0U, buf, 1U) == HAL_ERROR, "PageProgram before init rejected");
    check(W25Q128_SectorErase4K(0U) == HAL_ERROR, "Erase before init rejected");
    check(W25Q128_WriteRange(0U, buf, 1U) == HAL_ERROR, "WriteRange before init rejected");
    W25Q128_TestSetInit(1U);
}

static void test_legal_boundaries(void)
{
    uint8_t  buf[32];
    uint8_t  pat16[16];
    uint32_t i;

    printf("-- test_legal_boundaries --\n");
    fake_reset();
    for (i = 0U; i < 16U; i++)
    {
        pat16[i] = (uint8_t)(0xA0U + i);
    }

    check(W25Q128_ReadData(W25Q128_TOTAL_BYTES - 16U, buf, 16U) == HAL_OK,
          "ReadData last 16B allowed");
    check(W25Q128_ReadData(W25Q128_TOTAL_BYTES - 1U, buf, 1U) == HAL_OK,
          "ReadData last byte allowed");
    check(W25Q128_PageProgram(W25Q128_GBK_BASE - 16U, pat16, 16U) == HAL_OK,
          "PageProgram ending exactly at GBK allowed");
    check(memcmp(&g_flash[W25Q128_GBK_BASE - 16U], pat16, 16U) == 0,
          "PageProgram boundary data written");

    g_flash[W25Q128_GBK_BASE - W25Q128_SECTOR_SIZE] = 0x00U;
    check(W25Q128_SectorErase4K(W25Q128_GBK_BASE - 1U) == HAL_OK,
          "Erase last byte before GBK allowed (aligned to 0x9FF000)");
    check(g_flash[W25Q128_GBK_BASE - W25Q128_SECTOR_SIZE] == 0xFFU,
          "Sector 0x9FF000 erased");
    check(g_eraseCount == 1, "erase executed once");
}

static void test_cross_page_write_and_crc(void)
{
    uint8_t  wr[600];
    uint8_t  rd[600];
    uint32_t i;

    printf("-- test_cross_page_write_and_crc --\n");
    fake_reset();
    for (i = 0U; i < 600U; i++)
    {
        wr[i] = (uint8_t)((i * 7U + 3U) & 0xFFU);
    }
    check(W25Q128_WriteRange(0x10F0U, wr, 600U) == HAL_OK, "WriteRange 600B across pages ok");
    check(W25Q128_ReadData(0x10F0U, rd, 600U) == HAL_OK, "ReadData 600B back ok");
    check(memcmp(wr, rd, 600U) == 0, "cross-page data matches");
    check(g_progCount == 4, "600B at 0x10F0 sliced into 4 page programs");
    check(g_flash[0x10EFU] == 0xFFU, "byte before range untouched (no page wrap)");
    check(g_flash[0x10F0U + 600U] == 0xFFU, "byte after range untouched");

    memcpy(&g_flash[0x100U], "123456789", 9U);
    check(W25Q128_Crc32Range(0x100U, 9U) == 0xCBF43926UL, "Crc32Range matches standard vector");
}

static void test_wel_check_and_retry(void)
{
    uint8_t pat[8] = { 1U, 2U, 3U, 4U, 5U, 6U, 7U, 8U };

    printf("-- test_wel_check_and_retry --\n");
    fake_reset();
    g_ignoreWel = 2;                        /* 两次 06h 都被忽略：WEL 校验应失败并软复位 */
    g_lastLog[0] = '\0';
    check(W25Q128_PageProgram(0x200U, pat, 8U) == HAL_ERROR, "program fails when WEL never sets");
    check(g_progCount == 0, "no program executed when WEL=0");
    check(g_flash[0x200U] == 0xFFU, "flash unchanged when WEL=0");
    check(g_resetCount == 2, "soft reset issued on each WEL failure");
    check_log("program fail (WEL)", "log reports WEL failure");

    fake_reset();
    g_ignoreWel = 1;                        /* 第一次失败 -> 软复位；第二次成功 */
    g_lastLog[0] = '\0';
    check(W25Q128_PageProgram(0x200U, pat, 8U) == HAL_OK, "program retries OK after soft reset");
    check(g_resetCount == 1, "one soft reset before retry");
    check(g_progCount == 1, "program executed on retry");
    check(memcmp(&g_flash[0x200U], pat, 8U) == 0, "retry wrote data");
    check_log("program retry OK", "log reports program retry OK");

    fake_reset();
    g_flash[0x2000U] = 0x00U;
    g_ignoreWel = 1;
    g_lastLog[0] = '\0';
    check(W25Q128_SectorErase4K(0x2000U) == HAL_OK, "erase retries OK after soft reset");
    check(g_resetCount == 1, "one soft reset before erase retry");
    check(g_flash[0x2000U] == 0xFFU, "erase retry erased sector");
    check_log("erase retry OK", "log reports erase retry OK");
}

static void test_busy_timeout_and_reset(void)
{
    printf("-- test_busy_timeout_and_reset --\n");
    fake_reset();
    g_busyOnErase = 1;                      /* 每次擦除后 BUSY 卡住，直到软复位 */
    g_lastLog[0] = '\0';
    check(W25Q128_SectorErase4K(0x2000U) == HAL_TIMEOUT, "erase returns timeout on stuck BUSY");
    check(g_resetCount == 2, "soft reset issued on each timeout attempt");
    check_log("erase timeout", "log reports erase timeout");
    check(W25Q128_GetLastBusyMs() == 1000UL, "last busy ms reported as 1000");

    fake_reset();
    g_busy = 1;                             /* 入口就忙：第一次等待超时 -> 软复位清忙 -> 重试成功 */
    g_lastLog[0] = '\0';
    check(W25Q128_SectorErase4K(0x3000U) == HAL_OK, "erase succeeds after reset clears busy");
    check(g_resetCount == 1, "exactly one reset needed");
    check(g_eraseCount == 1, "erase executed once after recovery");
    check_log("erase retry OK", "log reports erase retry OK after busy recovery");
}

int main(void)
{
    test_args_rejected();
    test_legal_boundaries();
    test_cross_page_write_and_crc();
    test_wel_check_and_retry();
    test_busy_timeout_and_reset();

    printf("\n== w25q128 host test: %d passed, %d failed ==\n", g_pass, g_fail);
    return (g_fail == 0) ? 0 : 1;
}
