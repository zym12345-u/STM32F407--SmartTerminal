/* param_store_host_test.c
 * ParamStore 主机侧单测：用 256B 内存数组模拟 24C02，可注入"写一半掉电"。
 * 编译运行：powershell -ExecutionPolicy Bypass -File Tools\tests\param_store\run.ps1
 * 验证点：默认记录字节/CRC 与独立实现一致、零写启动、改地址掉电保持、
 *         单份位翻转恢复、写第一份掉电退回旧值、写镜像份掉电保留新值、
 *         两份都坏回默认、字段越界兜底、EEPROM 读失败兜底。
 */
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "ParamStore.h"

/* ---------- 24C02 内存模拟 + 掉电/IO 故障注入 ---------- */
static uint8_t g_ee[256];
static int     g_writeCount = 0;
static int     g_failCountdown = -1;    /* >0：倒数到 0 的那次写只落盘前 N 字节后失败 */
static int     g_partialBytes = 0;
static int     g_ioFail = 0;

static char g_lastLog[400];

static void mock_eeprom_reset(void)
{
    memset(g_ee, 0xFF, sizeof(g_ee));
    g_writeCount = 0;
    g_failCountdown = -1;
    g_partialBytes = 0;
    g_ioFail = 0;
}

uint8_t AT24C02_ReadBytes(uint8_t memAddr, uint8_t *buf, uint16_t num)
{
    if ((g_ioFail != 0) || (buf == NULL) ||
        ((uint16_t)memAddr + num > 256U))
    {
        return 1U;
    }
    memcpy(buf, &g_ee[memAddr], num);
    return 0U;
}

uint8_t AT24C02_WriteBytes(uint8_t memAddr, const uint8_t *buf, uint16_t num)
{
    g_writeCount++;
    if ((g_ioFail != 0) || (buf == NULL) ||
        ((uint16_t)memAddr + num > 256U))
    {
        return 1U;
    }
    if (g_failCountdown > 0)
    {
        g_failCountdown--;
        if (g_failCountdown == 0)
        {
            /* 模拟写一半掉电：只有前 N 字节（按页对齐）落盘，本事务报失败 */
            if (g_partialBytes > 0)
            {
                memcpy(&g_ee[memAddr], buf, (size_t)g_partialBytes);
            }
            return 1U;
        }
    }
    memcpy(&g_ee[memAddr], buf, num);
    return 0U;
}

uint8_t AT24C02_WriteBytesVerify(uint8_t memAddr, const uint8_t *buf, uint16_t num)
{
    uint8_t rd[32];

    if (AT24C02_WriteBytes(memAddr, buf, num) != 0U)
    {
        return 1U;
    }
    if ((num == 0U) || (num > sizeof(rd)))
    {
        return 1U;
    }
    if (AT24C02_ReadBytes(memAddr, rd, num) != 0U)
    {
        return 1U;
    }
    return (memcmp(rd, buf, num) == 0) ? 0U : 1U;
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

static void log_reset(void)
{
    g_lastLog[0] = '\0';
}

/* ---------- 断言工具 ---------- */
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

static void check_log(const char *sub1, const char *sub2, const char *name)
{
    int ok = (strstr(g_lastLog, sub1) != NULL) &&
             ((sub2 == NULL) || (strstr(g_lastLog, sub2) != NULL));

    check(ok, name);
    if (!ok)
    {
        printf("      last log: %s", g_lastLog);
    }
}

/* 独立参考实现：CRC-32/ISO-HDLC，用来构造"字段非法但 CRC 正确"的记录 */
static uint32_t ref_crc32(const uint8_t *d, size_t n)
{
    uint32_t crc = 0xFFFFFFFFUL;
    size_t   i;
    int      b;

    for (i = 0; i < n; i++)
    {
        crc ^= (uint32_t)d[i];
        for (b = 0; b < 8; b++)
        {
            if ((crc & 1UL) != 0UL)
            {
                crc = (crc >> 1) ^ 0xEDB88320UL;
            }
            else
            {
                crc >>= 1;
            }
        }
    }
    return crc ^ 0xFFFFFFFFUL;
}

/* 出厂默认记录：mbAddr=1, seq=1。字节由 Python zlib.crc32 独立算出 */
static const uint8_t kDefaultRec[32] =
{
    0x50, 0x41, 0x52, 0x4D,             /* magic 'P','A','R','M' */
    0x01, 0x00,                         /* fmt = 1 */
    0x10, 0x00,                         /* len = 16 */
    0x01, 0x00, 0x00, 0x00,             /* seq = 1 */
    0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x13, 0x71, 0x70, 0x6B              /* crc32 = 0x6B707113 */
};

static uint32_t rec_seq(const uint8_t *raw)
{
    return (uint32_t)raw[8] | ((uint32_t)raw[9] << 8) |
           ((uint32_t)raw[10] << 16) | ((uint32_t)raw[11] << 24);
}

static void test_boot_and_layout(void)
{
    printf("-- test_boot_and_layout --\n");
    mock_eeprom_reset();
    log_reset();
    ParamStore_Init();
    check(ParamStore_GetModbusAddr() == 1U, "blank: default addr 1");
    check(g_writeCount == 2, "blank: writes both slots (2)");
    check(memcmp(&g_ee[0], kDefaultRec, 32) == 0, "slot A bytes match reference CRC32 record");
    check(memcmp(&g_ee[32], kDefaultRec, 32) == 0, "slot B mirrored identical");
    check_log("both blank", "save ok", "boot log: blank -> defaults saved");

    g_writeCount = 0;
    log_reset();
    ParamStore_Init();
    check(g_writeCount == 0, "second boot: zero EEPROM writes");
    check_log("A ok seq=1", "addr=1", "boot log: both ok, addr=1");
}

static void test_set_and_reboot(void)
{
    printf("-- test_set_and_reboot --\n");
    mock_eeprom_reset();
    ParamStore_Init();

    g_writeCount = 0;
    log_reset();
    check(ParamStore_SetModbusAddr(5U) == 1U, "set addr 5 returns ok");
    check(g_writeCount == 2, "save writes target then mirror (2)");
    check(ParamStore_GetModbusAddr() == 5U, "RAM addr = 5");
    check_log("set ok: addr=5 seq=2", NULL, "set log: seq=2");
    check((g_ee[12] == 5U) && (g_ee[32 + 12] == 5U), "both copies payload addr=5");
    check((rec_seq(&g_ee[0]) == 2U) && (rec_seq(&g_ee[32]) == 2U), "both copies seq=2");
    check(memcmp(&g_ee[0], &g_ee[32], 32) == 0, "both copies identical");

    g_writeCount = 0;
    log_reset();
    ParamStore_Init();                          /* 模拟重新上电 */
    check(g_writeCount == 0, "reboot: zero writes");
    check(ParamStore_GetModbusAddr() == 5U, "reboot: persisted addr=5");
    check_log("addr=5", "active=A", "reboot log: active=A addr=5");
}

static void test_single_copy_recovery(void)
{
    ParamStoreInfo_t info;
    uint8_t rec[32];
    uint32_t crc;

    printf("-- test_single_copy_recovery --\n");
    mock_eeprom_reset();
    ParamStore_Init();
    (void)ParamStore_SetModbusAddr(5U);

    /* 副本 A 正文位翻转：magic/fmt/len 都完好，只有 CRC 能抓到 */
    g_ee[12] ^= 0x01U;
    ParamStore_GetInfo(&info);
    check((info.validA == 0U) && (info.validB == 1U), "live info: A bad, B ok");
    check((info.seqA == 0UL) && (info.seqB == 2UL), "live info: seqA=0 seqB=2");
    check(info.mbAddr == 5U, "RAM addr still 5");

    g_writeCount = 0;
    log_reset();
    ParamStore_Init();
    check(ParamStore_GetModbusAddr() == 5U, "recover: addr=5 from B");
    check_log("A bad-crc", "repair A ok", "recover log: A bad-crc, repair ok");
    check(g_writeCount == 1, "recover: exactly 1 repair write");
    ParamStore_GetInfo(&info);
    check((info.validA == 1U) && (info.validB == 1U), "after recover: both valid");
    check(memcmp(&g_ee[0], &g_ee[32], 32) == 0, "after recover: copies identical");

    /* 用命令同款接口破坏副本 B */
    log_reset();
    check(ParamStore_DebugCorrupt(1U) == 0U, "DebugCorrupt(B) returns ok");
    ParamStore_GetInfo(&info);
    check((info.validA == 1U) && (info.validB == 0U), "after fault: A ok, B bad");
    log_reset();
    ParamStore_Init();
    check(ParamStore_GetModbusAddr() == 5U, "recover from A: addr=5");
    check_log("B bad-crc", "repair B ok", "recover log: B bad-crc, repair ok");

    /* 字段非法但 CRC 正确：应判 bad-field 并回退到另一份 */
    memcpy(rec, kDefaultRec, 32);
    rec[12] = 0U;                               /* mbAddr=0 非法 */
    crc = ref_crc32(rec, 28U);
    rec[28] = (uint8_t)(crc & 0xFFUL);
    rec[29] = (uint8_t)((crc >> 8) & 0xFFUL);
    rec[30] = (uint8_t)((crc >> 16) & 0xFFUL);
    rec[31] = (uint8_t)((crc >> 24) & 0xFFUL);
    memcpy(&g_ee[0], rec, 32);
    log_reset();
    ParamStore_Init();
    check(ParamStore_GetModbusAddr() == 5U, "bad-field: falls back to B addr=5");
    check_log("A bad-field", "repair A ok", "bad-field log: rejected and repaired");
}

static void test_power_loss_first_write(void)
{
    printf("-- test_power_loss_first_write --\n");
    mock_eeprom_reset();
    ParamStore_Init();
    (void)ParamStore_SetModbusAddr(5U);
    ParamStore_Init();                          /* 复位后 active=A */

    g_failCountdown = 1;                        /* 第 1 次写（目标副本 B）中途掉电 */
    g_partialBytes = 16;                        /* 头 2 页落盘：seq 已是新值，正文/CRC 还是旧值 */
    g_writeCount = 0;
    log_reset();
    check(ParamStore_SetModbusAddr(9U) == 0U, "set 9 fails when first write dies");
    check(g_writeCount == 1, "only 1 write attempted");
    check(ParamStore_GetModbusAddr() == 5U, "RAM keeps old addr=5");
    check_log("set fail: write B fail", NULL, "set log: write B fail");

    log_reset();
    g_writeCount = 0;
    ParamStore_Init();                          /* 重新上电 */
    check(ParamStore_GetModbusAddr() == 5U, "reboot falls back to old addr=5");
    check_log("B bad-crc", "repair B ok", "reboot log: B bad-crc, repair ok");
    check(g_writeCount == 1, "reboot: 1 repair write");
}

static void test_power_loss_mirror_write(void)
{
    ParamStoreInfo_t info;

    printf("-- test_power_loss_mirror_write --\n");
    mock_eeprom_reset();
    ParamStore_Init();
    (void)ParamStore_SetModbusAddr(5U);
    ParamStore_Init();                          /* active=A */

    g_failCountdown = 2;                        /* 第 1 次写 B 成功，第 2 次写镜像 A 中途掉电 */
    g_partialBytes = 16;                        /* A 头 2 页为新 seq，正文/CRC 为撕裂态 */
    g_writeCount = 0;
    log_reset();
    check(ParamStore_SetModbusAddr(9U) == 1U, "set 9 ok: new value safe in slot B");
    check(g_writeCount == 2, "2 writes attempted");
    check(ParamStore_GetModbusAddr() == 9U, "RAM switched to new addr=9");
    check_log("mirror A FAIL", NULL, "set log: mirror A fail single copy");
    check((g_ee[32 + 12] == 9U) && (rec_seq(&g_ee[32]) == 3U), "slot B has new seq=3 addr=9");
    ParamStore_GetInfo(&info);
    check((info.validA == 0U) && (info.validB == 1U), "live info: A bad, B ok");

    log_reset();
    g_writeCount = 0;
    ParamStore_Init();                          /* 重新上电 */
    check(ParamStore_GetModbusAddr() == 9U, "reboot keeps new addr=9 from B");
    check_log("B ok seq=3", "repair A ok", "reboot log: use B seq=3, repair A ok");
    check(g_writeCount == 1, "reboot: 1 repair write");
    ParamStore_GetInfo(&info);
    check((info.validA == 1U) && (info.validB == 1U) && (info.seqA == 3UL) &&
          (info.seqB == 3UL), "after repair: both valid seq=3");
}

static void test_both_bad_and_limits(void)
{
    printf("-- test_both_bad_and_limits --\n");
    mock_eeprom_reset();
    ParamStore_Init();
    (void)ParamStore_SetModbusAddr(5U);

    g_ee[12] ^= 0x01U;
    g_ee[32 + 12] ^= 0x01U;
    g_writeCount = 0;
    log_reset();
    ParamStore_Init();
    check(ParamStore_GetModbusAddr() == 1U, "both bad: fallback default addr=1");
    check(g_writeCount == 2, "both bad: writes defaults to both slots");
    check_log("both bad", "save ok", "both bad log: defaults saved");
    check(memcmp(&g_ee[0], kDefaultRec, 32) == 0, "both bad: slot A reset to default rec");

    log_reset();
    check(ParamStore_SetModbusAddr(0U) == 0U, "addr 0 rejected");
    check(ParamStore_GetModbusAddr() == 1U, "RAM unchanged after addr 0");
    check(ParamStore_SetModbusAddr(248U) == 0U, "addr 248 rejected");
    check(ParamStore_SetModbusAddr(247U) == 1U, "addr 247 accepted");
    check(ParamStore_GetModbusAddr() == 247U, "RAM addr=247");
    check((g_ee[12] == 247U) && (g_ee[32 + 12] == 247U), "EEPROM both copies 247");
    check(ParamStore_Set(NULL) == 0U, "NULL pointer rejected");
    check(ParamStore_GetModbusAddr() == 247U, "RAM still 247 after NULL");
}

static void test_io_fail_and_partial_first_boot(void)
{
    ParamStoreInfo_t info;

    printf("-- test_io_fail_and_partial_first_boot --\n");
    mock_eeprom_reset();
    g_ioFail = 1;
    g_writeCount = 0;
    log_reset();
    ParamStore_Init();
    check(ParamStore_GetModbusAddr() == 1U, "io-fail: RAM default addr=1");
    check(g_writeCount == 0, "io-fail: no blind writes");
    check_log("read fail", "RAM defaults", "io-fail log: read fail defaults in RAM");
    check(ParamStore_SetModbusAddr(3U) == 0U, "io-fail: set returns fail");
    g_ioFail = 0;

    /* 首次空白启动：写 A 成功、写 B 中途掉电 -> A 有效，下次启动修复 B */
    mock_eeprom_reset();
    g_failCountdown = 2;
    g_partialBytes = 8;
    g_writeCount = 0;
    log_reset();
    ParamStore_Init();
    check(ParamStore_GetModbusAddr() == 1U, "first-boot partial: addr=1");
    check_log("save partial (B FAIL)", NULL, "first-boot partial log");
    ParamStore_GetInfo(&info);
    check((info.validA == 1U) && (info.validB == 0U) && (info.seqA == 1UL),
          "first-boot partial: A ok B bad");
    log_reset();
    ParamStore_Init();
    check_log("B bad-crc", "repair B ok", "next boot repairs B");
    ParamStore_GetInfo(&info);
    check((info.validA == 1U) && (info.validB == 1U), "after repair: both valid");
}

int main(void)
{
    test_boot_and_layout();
    test_set_and_reboot();
    test_single_copy_recovery();
    test_power_loss_first_write();
    test_power_loss_mirror_write();
    test_both_bad_and_limits();
    test_io_fail_and_partial_first_boot();

    printf("\n== param_store host test: %d passed, %d failed ==\n", g_pass, g_fail);
    return (g_fail == 0) ? 0 : 1;
}
