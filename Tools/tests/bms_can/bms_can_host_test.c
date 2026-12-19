/* bms_can_host_test.c
 * BmsCan 主机侧单测：编译真实 BmsCan.c，验证 0x301/302/303/304/307 五帧的
 * ID、DLC、大端编码、哨兵值、电流饱和截断、跳过规则与非法参数兜底。
 * 运行：powershell -ExecutionPolicy Bypass -File Tools\tests\bms_can\run.ps1
 */
#include <stdio.h>
#include <string.h>

#include "BmsCan.h"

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

static uint16_t get_u16(const uint8_t *p)
{
    return (uint16_t)(((uint16_t)p[0] << 8) | p[1]);
}

static int16_t get_i16(const uint8_t *p)
{
    return (int16_t)get_u16(p);
}

static void sample_fill(BmsData_t *b)
{
    memset(b, 0, sizeof(*b));
    b->cellCount   = 5U;
    b->cellMv[0]   = 3700U;
    b->cellMv[1]   = 3710U;
    b->cellMv[2]   = 3720U;
    b->cellMv[3]   = 3730U;
    b->cellMv[4]   = 3740U;
    b->packMv      = 18600U;
    b->maxCellMv   = 3740U;
    b->minCellMv   = 3700U;
    b->deltaMv     = 40U;
    b->currentMa   = -1234;
    b->tempC10[0]  = 250;
    b->tempC10[1]  = -50;
    b->soc         = 77U;
    b->soh         = 98U;
    b->state       = (uint8_t)BMS_ST_CHARGE;
    b->protectFlags = 0x0022U;
    b->balanceMask = 0x15U;
    b->mosChg      = 1U;
    b->mosDsg      = 0U;
    b->updateSeq   = 0x2345U;
}

static void test_elec(void)
{
    BmsData_t b;
    CanMsg_t  m;

    printf("-- test_elec (0x301) --\n");
    sample_fill(&b);
    check(BmsCan_Build(BMSCAN_IDX_ELEC, &b, &m) == 1U, "0x301 build ok");
    check((m.id == 0x301U) && (m.ide == 0U) && (m.rtr == 0U) && (m.dlc == 8U),
          "0x301 id/standard/data/dlc=8");
    check(m.timestamp == 0UL, "0x301 timestamp left 0 for caller");
    check(get_u16(&m.data[CAN_BMS_ELEC_OFF_PACK_MSB]) == 18600U, "0x301 packMv big-endian");
    check(m.data[0] == 0x48U, "0x301 packMv MSB at byte0");
    check(get_i16(&m.data[CAN_BMS_ELEC_OFF_CUR_MSB]) == -1234, "0x301 currentMa signed big-endian");
    check((m.data[CAN_BMS_ELEC_OFF_SOC] == 77U) && (m.data[CAN_BMS_ELEC_OFF_SOH] == 98U),
          "0x301 soc/soh");
    check((m.data[CAN_BMS_ELEC_OFF_STATE] == 1U) && (m.data[CAN_BMS_ELEC_OFF_RSV] == 0U),
          "0x301 state=CHG rsv=0");

    b.currentMa = 50000;
    (void)BmsCan_Build(BMSCAN_IDX_ELEC, &b, &m);
    check(get_i16(&m.data[CAN_BMS_ELEC_OFF_CUR_MSB]) == 32767, "0x301 current +50000 clamps to 32767");
    b.currentMa = -50000;
    (void)BmsCan_Build(BMSCAN_IDX_ELEC, &b, &m);
    check(get_i16(&m.data[CAN_BMS_ELEC_OFF_CUR_MSB]) == -32768, "0x301 current -50000 clamps to -32768");
}

static void test_prot(void)
{
    BmsData_t b;
    CanMsg_t  m;

    printf("-- test_prot (0x302) --\n");
    sample_fill(&b);
    check(BmsCan_Build(BMSCAN_IDX_PROT, &b, &m) == 1U, "0x302 build ok");
    check((m.id == 0x302U) && (m.dlc == 8U), "0x302 id/dlc");
    check(get_u16(&m.data[CAN_BMS_PROT_OFF_PF_MSB]) == 0x0022U, "0x302 protectFlags");
    check(m.data[CAN_BMS_PROT_OFF_BALANCE] == 0x15U, "0x302 balanceMask");
    check((m.data[CAN_BMS_PROT_OFF_MOS_CHG] == 1U) && (m.data[CAN_BMS_PROT_OFF_MOS_DSG] == 0U),
          "0x302 mos chg=1 dsg=0");
    check(m.data[CAN_BMS_PROT_OFF_CELL_CNT] == 5U, "0x302 cellCount");
    check(get_u16(&m.data[CAN_BMS_PROT_OFF_SEQ_MSB]) == 0x2345U, "0x302 updateSeq low16");
}

static void test_cells(void)
{
    BmsData_t b;
    CanMsg_t  m;

    printf("-- test_cells (0x303/0x304) --\n");
    sample_fill(&b);
    check(BmsCan_Build(BMSCAN_IDX_CELL1, &b, &m) == 1U, "0x303 build ok");
    check((m.id == 0x303U) && (m.dlc == 8U), "0x303 id/dlc");
    check((get_u16(&m.data[0]) == 3700U) && (get_u16(&m.data[2]) == 3710U) &&
          (get_u16(&m.data[4]) == 3720U) && (get_u16(&m.data[6]) == 3730U),
          "0x303 cells 1..4 encoded big-endian");

    check(BmsCan_Build(BMSCAN_IDX_CELL2, &b, &m) == 1U, "0x304 build ok for 5 cells");
    check((m.id == 0x304U) && (m.dlc == 8U), "0x304 id/dlc");
    check(get_u16(&m.data[0]) == 3740U, "0x304 cell5 at slot0");
    check((m.data[2] == 0xFFU) && (m.data[3] == 0xFFU) && (m.data[4] == 0xFFU) &&
          (m.data[5] == 0xFFU) && (m.data[6] == 0xFFU) && (m.data[7] == 0xFFU),
          "0x304 unused slots 6..8 filled 0xFFFF");

    b.cellCount = 4U;
    check(BmsCan_Build(BMSCAN_IDX_CELL2, &b, &m) == 0U, "0x304 skipped when cellCount<=4");

    b.cellCount = 0U;
    check(BmsCan_Build(BMSCAN_IDX_CELL1, &b, &m) == 1U, "0x303 still built when cellCount=0");
    check((get_u16(&m.data[0]) == 0xFFFFU) && (get_u16(&m.data[6]) == 0xFFFFU),
          "0x303 all slots 0xFFFF when cellCount=0");
}

static void test_temp(void)
{
    BmsData_t b;
    CanMsg_t  m;
    uint16_t  vmax;
    uint16_t  vmin;

    printf("-- test_temp (0x307) --\n");
    sample_fill(&b);
    check(BmsCan_Build(BMSCAN_IDX_TEMP, &b, &m) == 1U, "0x307 build ok");
    check((m.id == 0x307U) && (m.dlc == 8U), "0x307 id/dlc");
    check(get_i16(&m.data[CAN_BMS_TEMP_OFF_T0_MSB]) == 250, "0x307 temp0 25.0C");
    check(get_i16(&m.data[CAN_BMS_TEMP_OFF_T1_MSB]) == -50, "0x307 temp1 -5.0C");
    vmax = get_u16(&m.data[CAN_BMS_TEMP_OFF_MAX_MSB]);
    vmin = get_u16(&m.data[CAN_BMS_TEMP_OFF_MIN_MSB]);
    check((vmax == 3740U) && (vmin == 3700U), "0x307 max/min cell mV");
    check((uint16_t)(vmax - vmin) == b.deltaMv, "receiver computes deltaMv = max - min");
}

static void test_invalid(void)
{
    BmsData_t b;
    CanMsg_t  m;

    printf("-- test_invalid --\n");
    sample_fill(&b);
    check(BmsCan_Build(BMSCAN_IDX_ELEC, NULL, &m) == 0U, "NULL snapshot rejected");
    check(BmsCan_Build(BMSCAN_IDX_ELEC, &b, NULL) == 0U, "NULL out rejected");
    check(BmsCan_Build(BMSCAN_IDX_N, &b, &m) == 0U, "idx=BMSCAN_IDX_N rejected");
    check(BmsCan_Build(200U, &b, &m) == 0U, "idx=200 rejected");
}

int main(void)
{
    test_elec();
    test_prot();
    test_cells();
    test_temp();
    test_invalid();

    printf("\n== bms_can host test: %d passed, %d failed ==\n", g_pass, g_fail);
    return (g_fail == 0) ? 0 : 1;
}
