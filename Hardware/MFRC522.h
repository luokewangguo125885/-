#ifndef __MFRC522_H
#define __MFRC522_H

#include <stdint.h>

/* ==========================================================================
 * MFRC522.c —— 刷卡模块驱动（硬件 SPI1，见 SPI.c）
 *
 * 引脚：PA4=NSS(CS)、PA5=SCK、PA6=MISO、PA7=MOSI、PB7=RST，3.3V 供电
 * 流程：WUPA 寻卡 -> CL1 防冲突(校验 BCC) -> SELECT(校验 CRC_A) -> HALT
 * 说明：只支持 4 字节 UID 的单卡（M1 S50 等）；多卡返回碰撞错误。
 * 参考：miguelbalboa/rfid 的帧格式与 CRC_A 算法、libdriver/mfrc522 初始化序列。
 * ========================================================================== */

typedef enum
{
    MFRC522_OK = 0,
    MFRC522_ERR_NO_CARD,      /* 场内无卡 */
    MFRC522_ERR_COLLISION,    /* 多卡碰撞 */
    MFRC522_ERR_TIMEOUT,      /* 命令超时 */
    MFRC522_ERR_IO,           /* ErrorReg/FIFO 异常 */
    MFRC522_ERR_BCC,          /* 防冲突 BCC 校验失败 */
    MFRC522_ERR_CRC,          /* 选卡 SAK 的 CRC_A 校验失败 */
    MFRC522_ERR_NOT_FOUND,    /* 版本寄存器读出 0x00/0xFF：查供电与接线 */
    MFRC522_ERR_PARAM
} mfrc522_status_t;

typedef struct
{
    uint8_t uid[4];
    uint8_t atqa[2];
    uint8_t sak;
} mfrc522_card_t;

/* 初始化 SPI1 + 复位 + 配置寄存器 + 开天线；返回 MFRC522_OK 或 ERROR */
uint8_t MFRC522_Init(void);

/* 读版本寄存器（正常 0x91/0x92，部分兼容芯片 0x88） */
uint8_t MFRC522_GetVersion(void);

/* 轮询读卡：有卡返回 OK 并填充 card；无卡返回 MFRC522_ERR_NO_CARD。
 * 每次成功读卡后发 HALT，下次用 WUPA 唤醒，可连续判断卡是否在场。 */
uint8_t MFRC522_ReadCard(mfrc522_card_t *card);

#endif
