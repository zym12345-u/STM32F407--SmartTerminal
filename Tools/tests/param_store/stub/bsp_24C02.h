/* 主机侧单测桩：24C02 读写由 param_store_host_test.c 用 256B 内存数组模拟 */
#ifndef STUB_BSP_24C02_H
#define STUB_BSP_24C02_H

#include <stdint.h>

uint8_t AT24C02_ReadBytes(uint8_t memAddr, uint8_t *buf, uint16_t num);
uint8_t AT24C02_WriteBytes(uint8_t memAddr, const uint8_t *buf, uint16_t num);
uint8_t AT24C02_WriteBytesVerify(uint8_t memAddr, const uint8_t *buf, uint16_t num);

#endif
