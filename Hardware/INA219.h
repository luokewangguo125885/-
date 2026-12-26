#ifndef __INA219_H
#define __INA219_H

#include <stdint.h>

/* ==========================================================================
 * INA219.c —— 电流/电压监测芯片驱动（软件 I2C：PB10=SCL、PB11=SDA）
 *
 * 硬件：0.1Ω 采样电阻，高边采样（5V_SW -> 0.1Ω -> USB VCC）
 * 配置：0x399F（32V 量程 / PGA÷8 ±320mV / 12bit / 连续转换）
 * 校准：Cal = 4096，Current_LSB = 0.1mA（100uA），量程 ±3.27A
 *
 * 单位约定：
 *   电压 mV
 *   电流 0.1mA（int16_t，带符号；电流方向反了会读成负数）
 * ========================================================================== */

typedef struct
{
    uint16_t bus_mV;        /* 总线电压（负载侧），mV */
    int16_t  current_mA10;  /* 电流，0.1mA */
    uint32_t power_mW;      /* 功率，mW（按电流绝对值算） */
} ina219_sample_t;

/* 初始化：0=成功；1=配置寄存器无应答（查供电/SCL,SDA/上拉/地址）
 *         2=校准寄存器写失败；3=回读配置失败；4=回读值不符 */
uint8_t INA219_Init(void);

/* 当前是否在线；唯一状态源，上层不要另存一份 */
uint8_t INA219_IsPresent(void);

/* 最近一次初始化/通信的错误码（0=正常，1=无应答/通信失败，2~4 同 Init） */
uint8_t INA219_GetLastError(void);

/* 底层寄存器读写：0=成功 */
uint8_t INA219_WriteReg(uint8_t reg, uint16_t data);
uint8_t INA219_ReadReg(uint8_t reg, uint16_t *pData);

/* 读电流，单位 0.1mA。掉线时返回 0，并在内部每 500ms 自动重连一次 */
int16_t INA219_GetCurrent_mA10(void);

/* 兼容旧接口：电流 mA（浮点，仅调试打印用） */
float   INA219_GetCurrent(void);

/* 读一次电压/电流/功率：0=成功（掉线/读失败返回非 0，并标记掉线） */
uint8_t INA219_ReadSample(ina219_sample_t *sample);

/* 单独读总线电压，mV */
uint8_t INA219_ReadBusVoltage_mV(uint16_t *mV);

#endif
