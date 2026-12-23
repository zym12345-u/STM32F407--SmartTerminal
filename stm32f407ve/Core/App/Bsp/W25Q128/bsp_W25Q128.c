/* bsp_W25Q128.c
 * W25Q128 SPI Flash 驱动：初始化与 ID 校验、读数据、4KB 扇区擦除、256B 页编程、BUSY 等待、自测。
 * 硬件：SPI1 = PA5/PA6/PA7，CS = PC13；容量 16MB，最小擦除单位 4KB。
 * 注意：一次最多写 256 字节且不能跨页；擦除和写入前必须先发写使能；>= 0x00A00000 字库区一律拒绝擦写。
 *
 * ══════ SPI 的基础（理解后面每条命令怎么发都靠这段）══════
 *
 * ── 四根线，各管一件事 ──
 *   SCK   时钟，【永远由主机产生】—— 这点决定了后面那个「哑元」的写法
 *   MOSI  主机发、从机收
 *   MISO  主机收、从机发
 *   CS    片选，低电平有效，拉低表示「我要跟这个从机说话了」
 *
 * ── 全双工：为什么「读」的时候还得「发」 ──
 *   SPI 每来一个时钟，主机和从机【同时】各移出一位、各收一位。
 *   时钟只有主机能给，所以主机如果只想着收、不发东西，就【没有时钟】，从机也不会吐数据。
 *   于是读的时候要发一个占位字节（本文件用 0xFF，叫「哑元/dummy」），
 *   目的不是传数据，而是把时钟「摇」出来。这就是 W25Q_SpiByte 那个 tx 参数的含义。
 *
 * ── CPOL / CPHA：两个参数决定四种时序 ──
 *   CPOL 决定【空闲时时钟是高还是低】：0 = 空闲低，1 = 空闲高
 *   CPHA 决定【在哪个边沿采样】：0 = 第一个边沿采，1 = 第二个边沿采
 *   两者组合就是常说的 Mode 0~3。W25Q128 支持 Mode 0 和 Mode 3
 *   （大多数 SPI Flash 都这样，因为它们在两个边沿都能稳定工作）。
 *   主从两端的模式必须一致，不一致的表现是「读回来全是 0xFF 或全 0」，很像没接线。
 *
 * ── CS 为什么必须「一帧拉一次」 ──
 *   W25Q 的每条命令都要求 CS 用「高 → 低 → ... → 高」完整包住命令码 + 地址 + 数据。
 *   如果中途不拉高，从机会一直以为还在同一条命令里，后面的数据全被当成上一条的续传。
 *   本文件里用 W25Q_CS_LOW()/HIGH() 一对一对地包，就是为了这个。
 *
 * ── Flash 的擦写规则（和 RAM/EEPROM 完全不同，必须记住）──
 *   1) Flash 只能把 1 写成 0，不能把 0 写回 1 —— 所以【写之前必须先擦】，
 *      擦除是把整片区域恢复成全 0xFF。
 *   2) 最小擦除单位是【扇区 4KB】，不是字节。想改一个字节，也得先擦整个 4KB 扇区。
 *   3) 单次写入最多【一页 256 字节】且不能跨页，跨页会在页内回绕、覆盖掉页首已写的数据。
 *   4) 擦写期间芯片 BUSY，必须等它自己完成，这个等待就是 W25Q128_WaitReady。
 */
#include "bsp_W25Q128.h"
#include "bsp_IWDG.h"       /* Watchdog_Heartbeat */
#include "usart.h"          /* UART_Printf */

#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os2.h"      /* osDelay / osKernelGetState */

/*命令字*/
#define W25Q_CMD_WRITE_ENABLE   0x06U   /* 写使能 06h，把 SR 的 WEL 置 1，擦/写前必发 */
#define W25Q_CMD_READ_SR1       0x05U   /* 读状态寄存器 1，bit0=BUSY，bit1=WEL */
#define W25Q_CMD_PAGE_PROGRAM   0x02U   /* 页编程 02h，一次最多 256 字节且不可跨页 */
#define W25Q_CMD_READ_DATA      0x03U   /* 读数据 03h，后跟 24 位地址，内部地址自动 +1 */
#define W25Q_CMD_SECTOR_ERASE   0x20U   /* 4KB */
#define W25Q_CMD_DEVICE_ID      0x90U   /* 读厂商/设备 ID 90h，需先发 3 字节假地址 */
#define W25Q_CMD_JEDEC_ID       0x9FU   /* 读 JEDEC ID 9Fh，返回 EF/40/18 三字节 */

/*状态寄存器 1 位定义*/
#define W25Q_SR1_BUSY           0x01U   /* bit0: 擦/写进行中 */
#define W25Q_SR1_WEL            0x02U   /* bit1: 写使能锁存，1=允许擦写 */

/*超时：按实测值留约 10 倍余量*/
#define W25Q_ERASE_TIMEOUT_MS   1000U   /* 实测 31~35ms，留足余量吸收偶发 BUSY 拉长 */
#define W25Q_PROG_TIMEOUT_MS    50U     /* 实测 2ms，50ms 覆盖 WiFi 收包期间的抖动 */
#define W25Q_SPI_BYTE_TIMEOUT   100U    /* 单字节 HAL 超时(10.5MHz 下 1 字节 <1us) */

/*忙等的兜底出口：按"转了多少圈"计数，不依赖任何时钟源。
 * 依据：DWT 的 CYCCNT 若停走，(now-t0) 恒为 0，所有"周期差 < 上限"的循环都会变成死循环，
 * 且循环里还在报心跳、看门狗不会咬 —— 表现就是整机静默但 CPU 在跑（2026-12-23 真机现象）。
 * 2000 万圈在 168MHz 下约 0.5s，比正常路径宽松得多，只在时钟异常时才起作用。*/
#define W25Q_SPIN_GUARD         20000000UL

/*CS = PC13，软件 NSS*/
#define W25Q_CS_LOW()    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET)
#define W25Q_CS_HIGH()   HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET)

static SPI_HandleTypeDef s_hspi1;
static uint8_t           s_initOk = 0U;
static uint32_t          s_lastBusyMs = 0U;   /* 最近一次 WaitReady 实测耗时 */

#ifdef W25Q_HOST_TEST
/* 主机侧单测专用入口：跳过 SPI 初始化，直接设置 s_initOk；正式编译绝不定义 W25Q_HOST_TEST */
void W25Q128_TestSetInit(uint8_t ok)
{
    s_initOk = (ok != 0U) ? 1U : 0U;
}
#endif

/**
  * 功    能：SPI 收发一个字节，读命令时发 0xFF 当哑元。调用前 CS 必须已经拉低
  * 参    数：tx  要发出的字节，范围 0x00~0xFF；读命令时填 0xFF
  * 返 回 值：实际收到的字节；HAL 失败返回 0xFF
  * 补    充：调用前必须已拉低 CS；失败返回 0xFF，避免把 0x00 当成 BUSY 已清零
  */
static uint8_t W25Q_SpiByte(uint8_t tx)
{
    uint8_t rx = 0xFFU;
    if (HAL_SPI_TransmitReceive(&s_hspi1, &tx, &rx, 1U, W25Q_SPI_BYTE_TIMEOUT) != HAL_OK)
    {
        return 0xFFU;
    }
    return rx;
}

/**
  * 功    能：取 DWT 的周期计数，顺带确保 TRCENA 与 CYCCNT 使能位都置上
  * 参    数：无
  * 返 回 值：CPU 周期数，32 位，@168MHz 约 25.5 秒回绕一次
  * 补    充：只用于诊断打印，本文件的等待**不再依赖它**（见下面的说明）。
  *            [2026-12-23] 原来这里判断 `CYCCNTENA==0` 才去置 TRCENA，留下一个洞：
  *            若调试器把 DEMCR.TRCENA 清掉、而 CTRL 的使能位还留着 1，这个分支会被跳过，
  *            CYCCNT 就永远不走。真机实测同一镜像有时 `cyccnt alive`、有时停走，
  *            正常的擦除耗时也打印成 `busy 0 ms`（正常 39ms），就是这种半使能状态。
  *            现在无条件置两位，去掉这个洞。
  */
static uint32_t W25Q_NowCycles(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL        |= DWT_CTRL_CYCCNTENA_Msk;
    return DWT->CYCCNT;
}

/**
  * 功    能：boot 阶段可用的毫秒延时，用 HAL 的 1ms 时基（TIM4）忙等
  * 参    数：ms  延时长度，单位 ms，本工程只用 300
  * 返 回 值：无
  * 补    充：[2026-12-23] 时基从 DWT 换成 HAL tick，原因有两个：
  *            ①DWT 的 CYCCNT 在本板会间歇性停走（见 W25Q_NowCycles 的说明），
  *              停走时"周期差 < 上限"恒不成立，这个函数就变成死循环，
  *              而 boot 阶段看门狗还没起来，整机永久静默 —— 这正是那个启动卡死 bug；
  *            ②HAL tick 现在可靠了：TICK_INT_PRIORITY 改成 0 之后，TIM4 中断
  *              不会被任何 FreeRTOS 临界区（BASEPRI=0x50）挡住。
  *            仍保留按圈数的兜底出口：万一 tick 也不走，少等一点也别死等。
  */
static void W25Q_DelayMsBoot(uint32_t ms)
{
    uint32_t t0    = HAL_GetTick();
    uint32_t spins = 0U;

    while ((HAL_GetTick() - t0) < ms)
    {
        if (++spins >= W25Q_SPIN_GUARD)
        {
            break;      /* tick 异常：按圈数退出，宁可少等也不死等 */
        }
    }
}

/**
  * 功    能：固定 1ms 延时。boot 阶段既不能 osDelay（没有当前 TCB 会崩），
  * 参    数：无，固定 1ms
  * 返 回 值：无
  * 补    充：boot 阶段不能走 osDelay（无当前 TCB 会崩）或 HAL_Delay（tick 不走会死等）
  *            也不能 HAL_Delay（tick 不走会死等），只能忙等
  */
static void W25Q_Delay1ms(void)
{
    if (osKernelGetState() == osKernelRunning)
    {
        osDelay(1U);
    }
    else
    {
        W25Q_DelayMsBoot(1U);
    }
}

/**
  * 功    能：读状态寄存器 1（0x05 + 回读 1 字节），CS 全程保持拉低。本函数不等待 BUSY
  * 参    数：无
  * 返 回 值：状态字节；bit0 = BUSY，bit1 = WEL
  * 补    充：0x05 + 1 字节回读，期间 CS 保持拉低；本函数不等待 BUSY
  */
uint8_t W25Q128_ReadStatus1(void)
{
    uint8_t st;
    W25Q_CS_LOW();
    (void)W25Q_SpiByte(W25Q_CMD_READ_SR1);
    st = W25Q_SpiByte(0xFFU);
    W25Q_CS_HIGH();
    return st;
}

/**
  * 功    能：轮询 BUSY 位直到清零，实测耗时记进 s_lastBusyMs
  * 参    数：timeoutMs  最长等待，单位 ms；擦除传 400，编程传 10
  * 返 回 值：HAL_OK = BUSY 已清零，HAL_TIMEOUT = 超时仍未空闲
  * 补    充：入口必报一次 WDT_TASK_STORAGE 心跳，循环内每轮补报；实测耗时写入 s_lastBusyMs
  *            【入口和每轮循环都补报一次 STORAGE 心跳】—— 4KB 擦除最长要 400ms，
  *            不补报的话这个槽位会被 MonitorTask 判成卡死，整机被复位
  */
HAL_StatusTypeDef W25Q128_WaitReady(uint32_t timeoutMs)
{
    uint8_t  st;
    uint32_t t0    = HAL_GetTick();
    uint32_t iters = 0U;                    /*兜底：tick 失效时按圈数退出*/

    /*入口必报：只在循环里报时，快响应路径全程零心跳*/
    Watchdog_Heartbeat(WDT_TASK_STORAGE);

    W25Q_CS_LOW();
    (void)W25Q_SpiByte(W25Q_CMD_READ_SR1);
    do
    {
        st = W25Q_SpiByte(0xFFU);
        if ((st & 0x01U) == 0U)                 /* BUSY 清零 */
        {
            W25Q_CS_HIGH();
            s_lastBusyMs = HAL_GetTick() - t0;
            return HAL_OK;
        }
        Watchdog_Heartbeat(WDT_TASK_STORAGE);   /* 长等待期间补报心跳 */
        W25Q_Delay1ms();
    } while (((HAL_GetTick() - t0) < timeoutMs) && (++iters < (timeoutMs * 4U)));

    W25Q_CS_HIGH();
    s_lastBusyMs = HAL_GetTick() - t0;
    return HAL_TIMEOUT;                         /* 超时返回，不死等 */
}

/**
  * 功    能：取上次等待时长。只有 WaitReady 会写它，32 位读本身原子，不用加锁
  * 参    数：无
  * 返 回 值：最近一次 WaitReady 的等待时长，单位 ms
  * 补    充：只由 WaitReady 写，32 位读天然原子，不必加锁
  */
uint32_t W25Q128_GetLastBusyMs(void)
{
    return s_lastBusyMs;
}

/**
  * 功    能：发写使能命令（0x06）并回读 SR1 确认 WEL=1
  * 参    数：无
  * 返 回 值：0 = WEL 已置位；1 = WEL 未置位（写保护/命令被忽略/总线异常）
  * 补    充：必须在 BUSY=0 时发 06h，忙时会被忽略且不报错；
  *            发完必须回读 SR1 的 WEL 位——只发不看会把"写保护导致整页丢弃"当成成功
  */
static uint8_t W25Q_WriteEnable(void)
{
    uint8_t sr;

    W25Q_CS_LOW();
    (void)W25Q_SpiByte(W25Q_CMD_WRITE_ENABLE);
    W25Q_CS_HIGH();

    sr = W25Q128_ReadStatus1();
    if ((sr & W25Q_SR1_WEL) != 0U)
    {
        return 0U;
    }
    return 1U;
}

/**
  * 功    能：软件复位（0x66 + 0x99），用于 BUSY 卡死的恢复
  * 参    数：无
  * 返 回 值：无
  * 补    充：擦除中被打断后芯片可能长期拉高 BUSY，仅重发命令无效；
  *            复位会终止当前操作，之后重试同一条擦/写命令即可
  */
static void W25Q_SoftReset(void)
{
    W25Q_CS_LOW();
    (void)W25Q_SpiByte(0x66U);          /* Enable Reset */
    W25Q_CS_HIGH();
    W25Q_Delay1ms();

    W25Q_CS_LOW();
    (void)W25Q_SpiByte(0x99U);          /* Reset Device */
    W25Q_CS_HIGH();
    W25Q_Delay1ms();                     /* tRST 约 30us，1ms 足够 */
}

/**
  * 功    能：把 W25Q 从"上一条命令没走完"的残留状态赶回空闲，建立链路前必做一次
  * 参    数：无
  * 返 回 值：无
  * 补    充：RST 只复位 MCU，不复位 Flash 芯片的电源。若上一次运行把一条命令停在半途
  *            （CS 停在低电平、或命令码只发了一半），芯片会认为还在同一条命令里，
  *            后面每条新命令都被当成"上一条的续传"，ID 全读成 0xFF，
  *            而且只有整板断电才能恢复 —— 对出货产品是不可接受的失效模式。
  *            两步自救：①CS 拉高 + 8 拍哑元时钟，把可能还停在移位中途的从机赶回空闲；
  *                      ②66h/99h 软复位，终止芯片内部正在进行的擦/写、清残留命令状态。
  */
static void W25Q_BusRecover(void)
{
    uint8_t i;

    W25Q_CS_HIGH();                     /* 先抬高 CS：强制结束任何未收尾的命令帧 */
    for (i = 0U; i < 8U; i++)
    {
        (void)W25Q_SpiByte(0xFFU);      /* CS 高电平期间发哑元，只出时钟不给命令 */
    }
    W25Q_SoftReset();
}

/**
  * 功    能：读 JEDEC ID（0x9F）。链路有问题时会读到 0x00FFFF 或 0xFFFFFF，可据此判断
  * 参    数：无
  * 返 回 值：0x00EF4018 形式；链路异常时可能读到 0x00FFFF 或 0xFFFFFF
  * 补    充：读命令不置 BUSY，无需写使能和 WaitReady
  *            读命令不会置 BUSY，所以不用写使能、也不用等待
  */
uint32_t W25Q128_ReadJedecId(void)
{
    uint32_t id;
    W25Q_CS_LOW();
    (void)W25Q_SpiByte(W25Q_CMD_JEDEC_ID);
    id  = ((uint32_t)W25Q_SpiByte(0xFFU)) << 16;   /* 厂商 ID, 期望 0xEF */
    id |= ((uint32_t)W25Q_SpiByte(0xFFU)) << 8;    /* 存储类型, 期望 0x40 */
    id |=  (uint32_t)W25Q_SpiByte(0xFFU);          /* 容量, 期望 0x18 */
    W25Q_CS_HIGH();
    return id;
}

/**
  * 功    能：读 Device ID（0x90，要先发 3 字节假地址，本芯片会忽略它）
  * 参    数：无
  * 返 回 值：0xEF17 形式；异常时可能为 0x0000 或 0xFFFF
  * 补    充：0x90 需先发 3 字节假地址，本芯片忽略地址；读命令不置 BUSY
  *            异常时读到 0x0000 或 0xFFFF。读命令同样不置 BUSY
  */
uint16_t W25Q128_ReadDeviceId(void)
{
    uint16_t id;
    W25Q_CS_LOW();
    (void)W25Q_SpiByte(W25Q_CMD_DEVICE_ID);
    (void)W25Q_SpiByte(0x00U);                     /* 24 位假地址 */
    (void)W25Q_SpiByte(0x00U);
    (void)W25Q_SpiByte(0x00U);
    id  = ((uint16_t)W25Q_SpiByte(0xFFU)) << 8;    /* 厂商, 期望 0xEF */
    id |=  (uint16_t)W25Q_SpiByte(0xFFU);          /* 设备, 期望 0x17 */
    W25Q_CS_HIGH();
    return id;
}

/**
  * 功    能：读一段数据（0x03 + 24 位地址 + 连续读）。地址由芯片自己自增
  * 参    数：addr  起始字节地址，24 位，范围 0x000000~0xFFFFFF
  *            pData  输出缓冲首地址，不允许 NULL
  *            num  读取字节数，必须 >=1 且不越过 16MB 末尾
  * 返 回 值：HAL_OK = 读完，HAL_ERROR = 未初始化/空指针/num 为 0/越界
  * 补    充：越界与空指针在入口拒绝、不发 SPI；芯片内部地址自增，到 16MB 末尾会回绕，
  *            所以必须在这里挡住，不能交给芯片
  */
HAL_StatusTypeDef W25Q128_ReadData(uint32_t addr, uint8_t *pData, uint32_t num)
{
    uint32_t i;

    if ((s_initOk == 0U) || (pData == NULL) || (num == 0U) ||
        (addr >= W25Q128_TOTAL_BYTES) ||
        (num > (W25Q128_TOTAL_BYTES - addr)))
    {
        return HAL_ERROR;
    }
    W25Q_CS_LOW();
    (void)W25Q_SpiByte(W25Q_CMD_READ_DATA);
    (void)W25Q_SpiByte((uint8_t)(addr >> 16));
    (void)W25Q_SpiByte((uint8_t)(addr >> 8));
    (void)W25Q_SpiByte((uint8_t)addr);
    for (i = 0U; i < num; i++)
    {
        pData[i] = W25Q_SpiByte(0xFFU);
    }
    W25Q_CS_HIGH();
    return HAL_OK;
}

/**
  * 功    能：擦除一个 4KB 扇区：写使能 → 发 0x20 → 等 BUSY 清零
  * 参    数：addr  字节地址，落点所在 4KB 扇区被整体擦成 0xFF
  * 返 回 值：HAL_OK = 擦完，HAL_TIMEOUT = 等待超时，HAL_ERROR = 未初始化或落在 GBK 字库区
  * 补    充：固定顺序 WaitReady -> 06h -> 20h -> WaitReady
  *            落在字库区内的地址会被拒绝，保护字库不被误擦
  */
HAL_StatusTypeDef W25Q128_SectorErase4K(uint32_t addr)
{
    HAL_StatusTypeDef st = HAL_TIMEOUT;
    uint8_t           attempt;
    uint32_t          aligned;

    if (s_initOk == 0U)
    {
        return HAL_ERROR;
    }
    /* 先对齐到扇区起点再判字库区：芯片按 A23~A12 忽略低 12 位，
     * 若只判原始 addr，0x00A00FFF 看似在字库区外，实际会擦掉 0x00A00000 字库扇区 */
    aligned = addr & ~(W25Q128_SECTOR_SIZE - 1U);
    if (aligned >= W25Q128_GBK_BASE)
    {
        UART_Printf("[W25Q] erase 0x%08lX rejected: GBK font region\r\n",
                    (unsigned long)addr);
        return HAL_ERROR;
    }

    /*偶发 BUSY 超时重试一次：OTA 擦槽 B 时曾被 WiFi 收包打断到 400ms 超时，
      重发同一条 20h 是幂等的，不会擦坏别的区域。*/
    for (attempt = 0U; attempt < 2U; attempt++)
    {
        /*先等空闲再发 06h：BUSY 期间 06h 被忽略，擦除因 WEL=0 被丢弃，表现为静默失败*/
        st = W25Q128_WaitReady(W25Q_ERASE_TIMEOUT_MS);   /* 先等前一次操作完成 */
        if (st == HAL_OK)
        {
            if (W25Q_WriteEnable() == 0U)
            {
                W25Q_CS_LOW();
                (void)W25Q_SpiByte(W25Q_CMD_SECTOR_ERASE);
                (void)W25Q_SpiByte((uint8_t)(aligned >> 16));
                (void)W25Q_SpiByte((uint8_t)(aligned >> 8));
                (void)W25Q_SpiByte((uint8_t)aligned);
                W25Q_CS_HIGH();

                st = W25Q128_WaitReady(W25Q_ERASE_TIMEOUT_MS); /* 等擦除完成, 耗时入 s_lastBusyMs */
            }
            else
            {
                st = HAL_ERROR;                 /* 06h 后 WEL 没置位：写保护/命令被忽略 */
            }
        }

        if (st == HAL_OK)
        {
            if (attempt != 0U)
            {
                UART_Printf("[W25Q] erase retry OK @0x%06lX\r\n",
                            (unsigned long)aligned);
            }
            return HAL_OK;
        }

        if (st == HAL_TIMEOUT)
        {
            UART_Printf("[W25Q] erase timeout @0x%06lX try=%u busy=%lums sr=0x%02X\r\n",
                        (unsigned long)aligned, (unsigned)(attempt + 1U),
                        (unsigned long)W25Q128_GetLastBusyMs(),
                        (unsigned)W25Q128_ReadStatus1());
        }
        else
        {
            UART_Printf("[W25Q] erase fail (WEL) @0x%06lX try=%u sr=0x%02X\r\n",
                        (unsigned long)aligned, (unsigned)(attempt + 1U),
                        (unsigned)W25Q128_ReadStatus1());
        }
        W25Q_SoftReset();
        W25Q_Delay1ms();
    }

    return st;
}

/**
  * 功    能：写一页：写使能 → 发 0x02 → 发数据 → 等 BUSY
  * 参    数：addr  起始地址，整段必须在同一 256B 页内
  *            pData  数据首地址，不允许 NULL
  *            len  字节数，范围 1~256，且页内偏移 + len <= 256
  * 返 回 值：HAL_OK = 编程完成，HAL_TIMEOUT = 等待超时，HAL_ERROR = 未初始化或参数越界
  * 补    充：NOR 只能把 1 写成 0，写前该区域必须已擦除
  *            整段必须同一页内 —— 跨页时地址会在页内回绕，把页首已经写好的数据盖掉
  */
HAL_StatusTypeDef W25Q128_PageProgram(uint32_t addr, const uint8_t *pData, uint16_t len)
{
    HAL_StatusTypeDef st = HAL_TIMEOUT;
    uint16_t          i;
    uint8_t           attempt;

    if ((s_initOk == 0U) || (pData == NULL))
    {
        return HAL_ERROR;
    }
    /*单次 <=256B 且不跨页，跨页会回卷到页首静默写错*/
    if ((len == 0U) || (len > W25Q128_PAGE_SIZE) ||
        ((addr & (W25Q128_PAGE_SIZE - 1U)) + (uint32_t)len) > W25Q128_PAGE_SIZE)   /* 页内偏移 + 长度不得越过 256B 页边界 */
    {
        return HAL_ERROR;
    }
    /* 字库写保护用减法判边界：addr+len 在 addr 极大时会 32 位回绕，减法不会 */
    if ((addr >= W25Q128_GBK_BASE) || ((uint32_t)len > (W25Q128_GBK_BASE - addr)))
    {
        UART_Printf("[W25Q] program 0x%08lX+%u rejected: GBK font region\r\n",
                    (unsigned long)addr, (unsigned)len);
        return HAL_ERROR;
    }

    /*偶发 BUSY 超时重试一次：同一页重复写相同数据是安全的（NOR 只做 1→0）。
      现场表现为 WiFi 收包期间偶发一次编程超时，直接放弃会让整包重下几百 KB。*/
    for (attempt = 0U; attempt < 2U; attempt++)
    {
        /*同擦除：先等空闲再发 06h，忙时 06h 被忽略则静默失败*/
        st = W25Q128_WaitReady(W25Q_PROG_TIMEOUT_MS);
        if (st == HAL_OK)
        {
            if (W25Q_WriteEnable() == 0U)
            {
                W25Q_CS_LOW();
                (void)W25Q_SpiByte(W25Q_CMD_PAGE_PROGRAM);
                (void)W25Q_SpiByte((uint8_t)(addr >> 16));
                (void)W25Q_SpiByte((uint8_t)(addr >> 8));
                (void)W25Q_SpiByte((uint8_t)addr);
                for (i = 0U; i < len; i++)
                {
                    (void)W25Q_SpiByte(pData[i]);
                }
                W25Q_CS_HIGH();

                st = W25Q128_WaitReady(W25Q_PROG_TIMEOUT_MS);
            }
            else
            {
                st = HAL_ERROR;                 /* 06h 后 WEL 没置位：写保护/命令被忽略 */
            }
        }

        if (st == HAL_OK)
        {
            if (attempt != 0U)
            {
                UART_Printf("[W25Q] program retry OK @0x%06lX\r\n",
                            (unsigned long)addr);
            }
            return HAL_OK;
        }

        if (st == HAL_TIMEOUT)
        {
            UART_Printf("[W25Q] program timeout @0x%06lX try=%u busy=%lums sr=0x%02X\r\n",
                        (unsigned long)addr, (unsigned)(attempt + 1U),
                        (unsigned long)W25Q128_GetLastBusyMs(),
                        (unsigned)W25Q128_ReadStatus1());
        }
        else
        {
            UART_Printf("[W25Q] program fail (WEL) @0x%06lX try=%u sr=0x%02X\r\n",
                        (unsigned long)addr, (unsigned)(attempt + 1U),
                        (unsigned)W25Q128_ReadStatus1());
        }
        W25Q_SoftReset();
        W25Q_Delay1ms();
    }

    return st;
}

/**
  * 功    能：初始化 SPI 并读 ID 校验芯片。返回 1 通过，0 失败（会打印实际读到的字节）
  * 参    数：无
  * 返 回 值：1 = 初始化且两项 ID 校验通过，0 = 初始化或 ID 校验失败
  * 补    充：boot 阶段调用，上电延时走 DWT 300ms；只应调用一次，失败会打印实读 ID
  */
uint8_t W25Q128_Init(void)
{
    GPIO_InitTypeDef gpio = {0};

    /*CS = PC13，先置高不选中*/
    __HAL_RCC_GPIOC_CLK_ENABLE();
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
    gpio.Pin   = GPIO_PIN_13;
    gpio.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio.Pull  = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    HAL_GPIO_Init(GPIOC, &gpio);

    /*SCK=PA5 / MISO=PA6 / MOSI=PA7，AF5*/
    __HAL_RCC_GPIOA_CLK_ENABLE();
    gpio.Pin       = GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7;
    gpio.Mode      = GPIO_MODE_AF_PP;
    gpio.Pull      = GPIO_PULLUP;
    gpio.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = GPIO_AF5_SPI1;
    HAL_GPIO_Init(GPIOA, &gpio);
    UART_Printf("[W25Q] init: gpio ok\r\n");      /* 分段留痕：定位卡在哪一步 */

    /* 下面每一条的选择理由都写清楚了，看完就知道 Mode 3 是怎么拼出来的 */
    __HAL_RCC_SPI1_CLK_ENABLE();
    s_hspi1.Instance               = SPI1;
    s_hspi1.Init.Mode              = SPI_MODE_MASTER;       /* 主机：时钟由我们产生 */
    s_hspi1.Init.Direction         = SPI_DIRECTION_2LINES;  /* 全双工，MOSI/MISO 各占一根 */

    /* 8 位一帧。Flash 的命令码、地址、数据都按字节组织，用 8 位最自然。
     * 设成 16 位的话发命令码时会把两个字节捆成一帧，时序就对不上了。 */
    s_hspi1.Init.DataSize          = SPI_DATASIZE_8BIT;

    /* ↓ 这两行合起来 = Mode 3（W25Q128 支持 Mode 0 和 Mode 3）
     *   CPOL = HIGH  → 空闲时 SCK 保持高电平
     *   CPHA = 2EDGE → 在第二个边沿（上升沿）采样
     * 主从两端必须一致，不一致的典型症状是「读回来全 0xFF 或全 0」，很像没接线。 */
    s_hspi1.Init.CLKPolarity       = SPI_POLARITY_HIGH;
    s_hspi1.Init.CLKPhase          = SPI_PHASE_2EDGE;

    /* 软件 NSS：不用外设自动生成片选，改由代码手动拉 PC13。
     * 因为一条 Flash 命令是「命令码 + 地址 + 数据」多段组成的，
     * 必须用一次 CS 低电平把它们全包住；硬件自动 NSS 每发一帧就抬一次，做不到。 */
    s_hspi1.Init.NSS               = SPI_NSS_SOFT;

    /* APB2 84MHz / 8 = 10.5MHz。W25Q128 最高能到 104MHz，
     * 这里刻意压慢，是为了先把链路调通；确认稳定后再逐档提速排查。 */
    s_hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_8;

    /* MSB 先行。SPI 协议本身没规定顺序，由器件决定：
     * Flash 的命令码是按高位在前定义的，发反了整条命令都认不出来。 */
    s_hspi1.Init.FirstBit          = SPI_FIRSTBIT_MSB;

    s_hspi1.Init.TIMode            = SPI_TIMODE_DISABLE;    /* TI 的另一种帧格式，这里不用 */
    s_hspi1.Init.CRCCalculation    = SPI_CRCCALCULATION_DISABLE;  /* CRC 由 Flash 命令层自己做，链路层不用 */
    if (HAL_SPI_Init(&s_hspi1) != HAL_OK)
    {
        UART_Printf("[W25Q] HAL_SPI_Init failed\r\n");
        s_initOk = 0U;
        return 0U;
    }
    UART_Printf("[W25Q] init: spi ok\r\n");       /* 分段留痕：定位卡在哪一步 */

    /*时基自检：后面所有超时都建立在"tick 在走"或"CYCCNT 在走"之上。
     * HAL tick 停走会让 HAL 的超时判断（HAL_GetTick 驱动的）永远不成立，变成死等；
     * CYCCNT 停走会让按周期差计时的忙等永远退不出去。两者都曾在本板造成静默卡死，
     * 所以每次启动各测一次，坏了一眼能看出来。
     * 2026-12-23 实测到的成因：调度器启动前 FreeRTOS 的临界区会把 BASEPRI 停在 0x50，
     * 而 TIM4 那时是优先级 15，正好被挡住 —— 见 stm32f4xx_hal_conf.h 的 TICK_INT_PRIORITY。*/
    {
        uint32_t tick0 = HAL_GetTick();
        uint32_t cyc0  = W25Q_NowCycles();
        uint32_t spin  = 0U;

        while ((HAL_GetTick() == tick0) && (spin < 5000000U))
        {
            spin++;
        }
        UART_Printf("[W25Q] timebase: tick %s, cyccnt %s (d=%lu) TIM4PRIO=%u BASEPRI=0x%02lX\r\n",
                    (HAL_GetTick() != tick0) ? "alive" : "STALLED",
                    ((W25Q_NowCycles() - cyc0) != 0U) ? "alive" : "STALLED",
                    (unsigned long)(W25Q_NowCycles() - cyc0),
                    (unsigned)(NVIC->IP[TIM4_IRQn] >> 4),
                    (unsigned long)__get_BASEPRI());
    }

    /*上电稳定延时 300ms，DWT 忙等不依赖 HAL tick*/
    W25Q_DelayMsBoot(300U);
    UART_Printf("[W25Q] init: delay ok\r\n");     /* 分段留痕：定位卡在哪一步 */

    /*建链路前先做一次总线/芯片复位：不指望芯片从上一次的残留命令里自己恢复*/
    W25Q_BusRecover();

    /*两条 ID 命令交叉验证，全对才算链路通*/
    {
        uint32_t jedec = W25Q128_ReadJedecId();
        uint16_t dev   = W25Q128_ReadDeviceId();

        if ((jedec != W25Q128_JEDEC_ID_EXPECT) || (dev != W25Q128_DEVICE_ID_EXPECT))
        {
            /*读不对先救一次再重读：芯片停在半条命令里时，软复位后通常能恢复*/
            UART_Printf("[W25Q] id mismatch (0x%06lX/0x%04X), recover & retry\r\n",
                        (unsigned long)jedec, (unsigned)dev);
            W25Q_BusRecover();
            jedec = W25Q128_ReadJedecId();
            dev   = W25Q128_ReadDeviceId();
        }

        UART_Printf("[W25Q] JEDEC ID(0x9F) = 0x%06lX (expect 0x%06lX)\r\n",
                    (unsigned long)jedec, (unsigned long)W25Q128_JEDEC_ID_EXPECT);
        UART_Printf("[W25Q] device ID(0x90) = 0x%04X (expect 0x%04X)\r\n",
                    (unsigned)dev, (unsigned)W25Q128_DEVICE_ID_EXPECT);
        UART_Printf("[W25Q] SR1 = 0x%02X (BP bits protect sectors when set)\r\n",
                    (unsigned)W25Q128_ReadStatus1());

        s_initOk = (jedec == W25Q128_JEDEC_ID_EXPECT &&
                    dev   == W25Q128_DEVICE_ID_EXPECT) ? 1U : 0U;
    }

    if (s_initOk != 0U)
    {
        UART_Printf("[W25Q] M1 PASS: link OK (Mode3, 10.5MHz)\r\n");
    }
    else
    {
        /*全 1 = MISO 悬空或 CS 没拉高；全 0 = MISO 短路或时序错*/
        UART_Printf("[W25Q] M1 FAIL: check CS=PC13 / PA5-7 wiring & Mode3\r\n");
    }
    return s_initOk;
}

/**
  * 功    能：自检：挑用户区尾部一块扇区，擦 → 写测试图案 → 读回逐个比对。不碰字库区
  * 参    数：无
  * 返 回 值：无，结果通过串口打印 PASS/FAIL
  * 补    充：测试地址 0x009FF000，会破坏该扇区原数据；缓存必须 static（boot 阶段栈只有 1KB）
  */
void W25Q128_SelfTest(void)
{
    /*测试扇区：用户区最后一个扇区，避开 0x00A00000 字库区*/
    const uint32_t  testAddr = W25Q128_GBK_BASE - W25Q128_SECTOR_SIZE;
    static uint8_t  s_wr[W25Q128_PAGE_SIZE];   /* static: boot 阶段 MSP 栈只有 1KB */
    static uint8_t  s_rd[W25Q128_PAGE_SIZE];
    uint16_t        i;
    uint8_t         eraseFF = 1U;
    HAL_StatusTypeDef st;

    if (s_initOk == 0U)
    {
        UART_Printf("[W25Q] self-test skipped (init failed)\r\n");
        return;
    }

    for (i = 0U; i < W25Q128_PAGE_SIZE; i++)
    {
        s_wr[i] = (uint8_t)i;       /* 0x00~0xFF 递增图案：回读错位/翻转都能一眼看出 */
    }

    /*擦除 4KB*/
    st = W25Q128_SectorErase4K(testAddr);
    UART_Printf("[W25Q] self-test: erase 4KB @0x%08lX -> %s, busy %lu ms\r\n",
                (unsigned long)testAddr, (st == HAL_OK) ? "OK" : "TIMEOUT",
                (unsigned long)W25Q128_GetLastBusyMs());
    if (st != HAL_OK)
    {
        return;
    }

    /*擦除态应全 0xFF*/
    (void)W25Q128_ReadData(testAddr, s_rd, W25Q128_PAGE_SIZE);
    for (i = 0U; i < W25Q128_PAGE_SIZE; i++)
    {
        if (s_rd[i] != 0xFFU)
        {
            eraseFF = 0U;
            break;
        }
    }
    UART_Printf("[W25Q] self-test: erased page all-0xFF? %s\r\n",
                (eraseFF != 0U) ? "YES" : "NO");

    /*页编程 256B*/
    st = W25Q128_PageProgram(testAddr, s_wr, W25Q128_PAGE_SIZE);
    UART_Printf("[W25Q] self-test: program 256B -> %s, busy %lu ms\r\n",
                (st == HAL_OK) ? "OK" : "TIMEOUT",
                (unsigned long)W25Q128_GetLastBusyMs());
    if (st != HAL_OK)
    {
        return;
    }

    /*回读比对*/
    (void)W25Q128_ReadData(testAddr, s_rd, W25Q128_PAGE_SIZE);
    for (i = 0U; i < W25Q128_PAGE_SIZE; i++)
    {
        if (s_rd[i] != s_wr[i])
        {
            break;
        }
    }
    UART_Printf("[W25Q] M1.5 %s: readback %s\r\n",
                (i == W25Q128_PAGE_SIZE) ? "PASS" : "FAIL",
                (i == W25Q128_PAGE_SIZE) ? "matched" : "MISMATCH");
}

/**
  * 功    能：字库存在性检查：多点采样看 0xFF 占比，全 0xFF 说明根本没烧字库
  * 参    数：无
  * 返 回 值：1 = 判定有字库，0 = 未初始化或判定无字库
  * 补    充：全程只读；s_buf 为 static，避免占用 boot 阶段 1KB 栈
  */
uint8_t W25Q128_CheckGBKFont(void)
{
    static uint8_t s_buf[256U];     /* static: boot 阶段 MSP 栈仅 1KB */
    uint8_t  head16[16];
    uint8_t  boundary;
    uint8_t  nonFFcnt = 0U;
    uint8_t  ffRatio;
    uint32_t off;
    uint16_t i;
    uint8_t  pass;

    if (s_initOk == 0U)
    {
        UART_Printf("[W25Q] GBK check skipped (init failed)\r\n");
        return 0U;
    }

    /*首 16 字节全 0xFF = 擦除态 = 无字库*/
    (void)W25Q128_ReadData(W25Q128_GBK_BASE, head16, 16U);
    UART_Printf("[W25Q] GBK first 16B @0x%08lX:",
                (unsigned long)W25Q128_GBK_BASE);
    for (i = 0U; i < 16U; i++)
    {
        UART_Printf(" %02X", head16[i]);
        if (head16[i] != 0xFFU) { nonFFcnt++; }
    }
    UART_Printf("\r\n");
    if (nonFFcnt == 0U)
    {
        UART_Printf("[W25Q] M2 FAIL: font area all 0xFF (erased, no font)\r\n");
        return 0U;
    }

    /*分区边界：用户区最后一字节应为 0xFF*/
    (void)W25Q128_ReadData(W25Q128_GBK_BASE - 1U, &boundary, 1U);
    UART_Printf("[W25Q] GBK boundary byte @0x%08lX = 0x%02X (expect 0xFF)\r\n",
                (unsigned long)(W25Q128_GBK_BASE - 1U), boundary);

    /*6MB 内每 1MB 采一点，确认数据覆盖全区*/
    nonFFcnt = 0U;
    for (off = 0U; off < 0x00600000UL; off += 0x00100000UL)  /* 0,1,2,3,4,5 MB */
    {
        uint8_t b;
        (void)W25Q128_ReadData(W25Q128_GBK_BASE + off, &b, 1U);
        UART_Printf("[W25Q] GBK sample @+%luMB = 0x%02X%s\r\n",
                    (unsigned long)(off / 0x00100000UL), b,
                    (b != 0xFFU) ? "" : " (FF)");
        if (b != 0xFFU) { nonFFcnt++; }
    }

    /*首 256 字节 0xFF 占比 < 80% 才像真实字模*/
    (void)W25Q128_ReadData(W25Q128_GBK_BASE, s_buf, 256U);
    {
        uint16_t ff = 0U;
        for (i = 0U; i < 256U; i++)
        {
            if (s_buf[i] == 0xFFU) { ff++; }
        }
        ffRatio = (uint8_t)((uint32_t)ff * 100U / 256U);
    }
    UART_Printf("[W25Q] GBK first 256B: 0xFF ratio = %u%% (expect <80%%)\r\n",
                (unsigned)ffRatio);

    pass = (boundary == 0xFFU) && (nonFFcnt >= 5U) && (ffRatio < 80U);   /* 6 点采样至少 5 点非 FF，首 256B 的 FF 占比 < 80% */
    UART_Printf("[W25Q] M2 %s: GBK font %s at 0x%08lX\r\n",
                (pass != 0U) ? "PASS" : "FAIL",
                (pass != 0U) ? "detected" : "NOT found",
                (unsigned long)W25Q128_GBK_BASE);
    return pass;
}

/* ══════ 范围擦/写/CRC：给固件备份与后续 OTA 用 ══════ */

/**
  * 功    能：逐位 CRC32 更新一个字节（多项式 0xEDB88320）
  * 参    数：crc  当前累加值；b  新字节
  * 返 回 值：更新后的 CRC32
  * 补    充：与 BootLoader 的 crc32_update、iap_upgrade.py 的 crc32 逐位一致
  */
static uint32_t W25Q_Crc32Update(uint32_t crc, uint8_t b)
{
    uint8_t i;

    crc ^= (uint32_t)b;
    for (i = 0U; i < 8U; i++)
    {
        if ((crc & 1UL) != 0UL)
        {
            crc = (crc >> 1U) ^ 0xEDB88320UL;
        }
        else
        {
            crc >>= 1U;
        }
    }
    return crc;
}

/**
  * 功    能：擦一段连续扇区
  * 参    数：addr  起始地址，必须 4KB 对齐；size  字节数，必须 4KB 整数倍
  * 返 回 值：HAL_OK / HAL_TIMEOUT / HAL_ERROR
  * 补    充：逐扇区擦，失败立即停；地址越界（含字库区）在入口就拒绝，不会擦到一半才发现
  */
HAL_StatusTypeDef W25Q128_EraseRange(uint32_t addr, uint32_t size)
{
    uint32_t a;
    HAL_StatusTypeDef st = HAL_OK;

    if (s_initOk == 0U)
    {
        return HAL_ERROR;
    }
    /*对齐与越界一次性查完：擦到一半再报错会留下半擦状态，不如入口拒绝*/
    if ((size == 0U) ||
        ((addr & (W25Q128_SECTOR_SIZE - 1U)) != 0U) ||
        ((size & (W25Q128_SECTOR_SIZE - 1U)) != 0U) ||
        (addr >= W25Q128_GBK_BASE) ||
        (size > (W25Q128_GBK_BASE - addr)))
    {
        UART_Printf("[W25Q] erase range 0x%08lX+0x%lX rejected\r\n",
                    (unsigned long)addr, (unsigned long)size);
        return HAL_ERROR;
    }

    for (a = addr; a < (addr + size); a += W25Q128_SECTOR_SIZE)
    {
        st = W25Q128_SectorErase4K(a);
        if (st != HAL_OK)
        {
            break;
        }
    }
    return st;
}

/**
  * 功    能：从 addr 起连续写入一段数据，内部按 256B 页边界自动切片
  * 参    数：addr  起始地址；pData  数据首地址；size  字节数
  * 返 回 值：HAL_OK = 写完；HAL_ERROR = 未初始化/空指针/越过字库区/底层失败
  * 补    充：只负责"写"，不负责"擦"；调用前该区域必须已擦成全 0xFF
  */
HAL_StatusTypeDef W25Q128_WriteRange(uint32_t addr, const uint8_t *pData, uint32_t size)
{
    uint32_t off = 0UL;
    uint32_t chunk;

    if ((s_initOk == 0U) || (pData == NULL) || (size == 0U))
    {
        return HAL_ERROR;
    }
    if ((addr >= W25Q128_GBK_BASE) || (size > (W25Q128_GBK_BASE - addr)))
    {
        UART_Printf("[W25Q] write range 0x%08lX+0x%lX rejected: GBK font region\r\n",
                    (unsigned long)addr, (unsigned long)size);
        return HAL_ERROR;
    }

    while (off < size)
    {
        /*切到本页剩余空间为止：跨页写会在页内回绕，把页首已写内容盖掉*/
        chunk = W25Q128_PAGE_SIZE - ((addr + off) & (W25Q128_PAGE_SIZE - 1U));
        if (chunk > (size - off))
        {
            chunk = size - off;
        }
        if (W25Q128_PageProgram(addr + off, pData + off, (uint16_t)chunk) != HAL_OK)
        {
            return HAL_ERROR;
        }
        off += chunk;
    }
    return HAL_OK;
}

/**
  * 功    能：分段读一段区域并算 CRC32
  * 参    数：addr  起始地址；size  字节数
  * 返 回 值：CRC32；未初始化或越界返回 0
  * 补    充：static 256B 缓冲，避免在大块校验时占用任务栈
  */
uint32_t W25Q128_Crc32Range(uint32_t addr, uint32_t size)
{
    static uint8_t  s_crcBuf[W25Q128_PAGE_SIZE];
    uint32_t crc = 0xFFFFFFFFUL;
    uint32_t off = 0UL;
    uint32_t chunk;
    uint32_t i;

    if (s_initOk == 0U)
    {
        return 0U;
    }
    if ((addr >= W25Q128_TOTAL_BYTES) || (size > (W25Q128_TOTAL_BYTES - addr)))
    {
        return 0U;
    }

    while (off < size)
    {
        chunk = size - off;
        if (chunk > W25Q128_PAGE_SIZE)
        {
            chunk = W25Q128_PAGE_SIZE;
        }
        if (W25Q128_ReadData(addr + off, s_crcBuf, chunk) != HAL_OK)
        {
            return 0U;
        }
        for (i = 0UL; i < chunk; i++)
        {
            crc = W25Q_Crc32Update(crc, s_crcBuf[i]);
        }
        off += chunk;
    }
    return crc ^ 0xFFFFFFFFUL;
}
