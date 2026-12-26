#ifndef __PILE_APP_H
#define __PILE_APP_H

#include <stdint.h>

/* ==========================================================================
 * Pile_App.c —— 直流充电桩业务层（刷卡启停 + 计量计费 + 安全保护）
 *
 * 依赖：MFRC522.c（刷卡）、INA219.c（电流电压）、system/Timer.c（毫秒时基）
 * 引脚：PB6 -> R4(120Ω) -> Q1.G，Q1 为低边 N-MOS，PB6=1 导通 USB 输出
 *
 * 节拍（Pile_Task 内部按 now_ms 分频）：
 *   10ms ：读 INA219，积分电量，连续 10 次过流/过压 -> 关断（约 100ms）
 *   100ms：轮询 RC522，卡到场/离场消抖后产生一次刷卡事件
 *
 * 安全策略：
 *   1) 充电中 INA219 掉线/读失败 -> 立即关断并进入传感器故障态；
 *   2) 过流 2.2A 连续 10 次（10ms/次）才跳闸；过压 5.5V 同理；
 *   3) 跳闸锁存，过流需负载移除（电流 <100mA）后刷卡清除；
 *   4) 同一张卡一直放在读卡区只算一次刷卡，移开 >300ms 再刷才算下一次。
 *
 * 接入方式（在 APP_Task.c 里加一个 10ms 任务即可）：
 *     Pile_Init();                         // 在 main 初始化阶段调一次
 *     static void Task_Pile(void) { Pile_Task(Timer_GetTick()); }
 * 事件可用于刷屏/蜂鸣器/Modbus 状态字，见 Pile_GetXxx。
 * ========================================================================== */

#ifndef PILE_OC_MA10
#define PILE_OC_MA10              22000UL  /* 过流阈值 22000×0.1mA = 2.2A */
#endif
#ifndef PILE_OV_MV
#define PILE_OV_MV                5500U    /* 过压阈值 5.50V */
#endif
#ifndef PILE_TRIP_COUNT
#define PILE_TRIP_COUNT           10U      /* 连续 10 次采样越限才跳闸 */
#endif
#ifndef PILE_PRICE_FEN_PER_KWH
#define PILE_PRICE_FEN_PER_KWH    60UL     /* 0.60 元/kWh = 60 分/kWh */
#endif
#ifndef PILE_ALLOW_ANY_CARD
#define PILE_ALLOW_ANY_CARD       1        /* 1=任意卡可启停；0=只认白名单 */
#endif
#ifndef PILE_CLEAR_CURRENT_MA10
#define PILE_CLEAR_CURRENT_MA10   1000UL   /* 过流跳闸后 <100mA 才允许刷卡清除 */
#endif

typedef enum
{
    PILE_STATE_IDLE = 0,        /* 空闲，输出关断 */
    PILE_STATE_CHARGING,        /* 充电中，Q1 导通 */
    PILE_STATE_FAULT_OC,        /* 过流跳闸，锁存 */
    PILE_STATE_FAULT_OV,        /* 过压跳闸，锁存 */
    PILE_STATE_FAULT_SENSOR     /* INA219 掉线，输出已关断 */
} pile_state_t;

typedef enum
{
    PILE_EVT_NONE = 0,
    PILE_EVT_START,             /* 刷卡启动成功 */
    PILE_EVT_STOP,              /* 同一张卡再次刷卡，停止并结算 */
    PILE_EVT_DENIED,            /* 未授权 / 非本卡 / 故障未清除 */
    PILE_EVT_OC_TRIP,           /* 过流跳闸 */
    PILE_EVT_OV_TRIP,           /* 过压跳闸 */
    PILE_EVT_SENSOR_FAULT,      /* INA219 掉线 */
    PILE_EVT_FAULT_CLEARED      /* 故障已清除 */
} pile_event_t;

/* 初始化 PB6/Q1、INA219、RC522：0=全部正常；bit0=INA219失败；bit1=RC522失败 */
uint8_t Pile_Init(void);

/* 主循环周期调用（传 Timer_GetTick()） */
pile_event_t Pile_Task(uint32_t now_ms);

/* 状态与计量结果（供屏幕/Modbus读取） */
pile_state_t Pile_GetState(void);
uint8_t      Pile_IsSensorOnline(void);
uint8_t      Pile_GetCardPresent(void);
uint16_t     Pile_GetVoltage_mV(void);
int16_t      Pile_GetCurrent_mA10(void);
uint32_t     Pile_GetPower_mW(void);
uint32_t     Pile_GetEnergy_mWh(void);          /* 本次/最近一次电量 mWh */
uint32_t     Pile_GetCostMilliFen(void);        /* 费用，0.001分；/100 即 0.001元 */
uint8_t      Pile_GetSessionUid(uint8_t out[4]);/* 有会话卡号返回 1 */
void         Pile_ResetEnergy(void);            /* 空闲时清零电量/费用 */

#endif
