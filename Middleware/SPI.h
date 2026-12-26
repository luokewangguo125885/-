#ifndef __SPI_H
#define __SPI_H

#include <stdint.h>

/* ==========================================================================
 * SPI.c —— SPI1 底层（只服务 RC522 刷卡模块）
 *
 * 引脚（与原理图 P2 一致）：
 *   PA4  软件片选 CS（由 MFRC522.c 控制，低有效）
 *   PA5  SPI1_SCK
 *   PA6  SPI1_MISO
 *   PA7  SPI1_MOSI
 *
 * 模式：主机、Mode 0（CPOL=0, CPHA=1Edge）、MSB 先行、8 位、4.5MHz。
 * 分频 16：72MHz / 16 = 4.5MHz，低于 RC522 的 10MHz 上限，杜邦线也稳。
 * ========================================================================== */

/* 初始化 SPI1 与 PA4~PA7（PA4 默认拉高，片选无效） */
void    SPI1_Init(void);

/* 交换一个字节：发 tx，同时收 MISO，返回收到的字节 */
uint8_t SPI1_SwapByte(uint8_t tx);

#endif
