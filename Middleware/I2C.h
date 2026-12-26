#ifndef __I2C_H                                  //条件编译：防止头文件重复包含
#define __I2C_H                                  //定义包含标记

#include <stdint.h>                              //用到 uint8_t 标准类型

/* ==========================================================================
 * I2C.h —— 软件模拟 I2C 主机（只做主机，不做从机）
 *
 * 引脚配置在 I2C.c 顶部（I2C_SCL_PIN / I2C_SDA_PIN），换脚只改那一处。
 * 注意 PB10/PB11 同时是 USART3 的 TX/RX，详见 I2C.c 里的说明。
 *
 * 典型使用（以读 INA219 为例，实际已封装在 INA219.c 里）：
 *     I2C_Start();
 *     I2C_SendByteAck(设备地址_写);   // 返回 0 表示从机应答
 *     I2C_SendByteAck(寄存器号);
 *     I2C_Start();                    // 重复起始
 *     I2C_SendByteAck(设备地址_读);
 *     hi = I2C_ReceiveByte(); I2C_SendAck(0);   // 还有数据，回 ACK
 *     lo = I2C_ReceiveByte(); I2C_SendAck(1);   // 最后一个，回 NACK
 *     I2C_Stop();
 * ========================================================================== */

void    MY_I2C_Init(void);                       //初始化 I2C 引脚，并做一次总线恢复

/* 总线恢复：SDA 被从机拉死时，补 9 个时钟把它放出来。
   上电初始化时若检测到 SDA 一直是低，先调它 */
void    I2C_BusRecover(void);                    //补 9 个时钟解开被从机占死的总线

void    I2C_Start(void);      /* 起始条件 */
void    I2C_Stop(void);       /* 终止条件 */

void    I2C_SendByte(uint8_t Byte);        /* 只发 8 位，不处理第 9 位应答 */
uint8_t I2C_SendByteAck(uint8_t Byte);     /* 发 8 位 + 读应答：0=ACK，1=NACK */
uint8_t I2C_ReceiveByte(void);             /* 收 8 位 */
void    I2C_SendAck(uint8_t AckBit);       /* 主机发第 9 位：0=ACK(还要)，1=NACK(结束) */
uint8_t I2C_ReceiveAck(void);              /* 主机读第 9 位：0=从机应答，1=无人应答 */

#endif                                           //条件编译结束
