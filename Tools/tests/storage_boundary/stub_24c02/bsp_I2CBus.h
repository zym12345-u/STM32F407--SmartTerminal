/* 主机侧单测桩（24C02）：I2C1 总线层由 at24c02_host_test.c 用内存 EEPROM 模拟 */
#ifndef STUB_24C02_BUS_H
#define STUB_24C02_BUS_H

#include <stdint.h>

uint8_t I2CBus_Init(void);
void I2CBus_Lock(void);
void I2CBus_Unlock(void);
uint8_t I2CBus_Probe(uint8_t addr8);
uint8_t I2CBus_WriteRaw(uint8_t addr8, const uint8_t *pData, uint16_t len);
uint8_t I2CBus_WriteReadRaw(uint8_t addr8, const uint8_t *pWr, uint16_t wrLen,
                            uint8_t *pRd, uint16_t rdLen);

#endif
