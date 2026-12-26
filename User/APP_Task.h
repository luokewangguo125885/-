#ifndef __APP_TASK_H                             
#define __APP_TASK_H                            

#include <stdint.h>                              //用到 uint16_t / int16_t / uint8_t

/* ==========================================================================
 * APP_Task.h —— 应用层任务模块（对应任务书"主程序采用定时器调度各子程序"）
 *
 * 一、为什么要把任务函数从 main.c 里拆出来
 *    main.c 只应该回答两个问题：
 *      ① 开机先初始化什么？
 *      ② 开机之后靠什么循环调度？
 *    具体的"采什么、显示什么"属于业务，放在这里。
 *    以后加 Modbus，只在这个文件里加函数、在任务表里加一行，
 *    main.c 一个字都不用改 —— 这就是任务书要求的"易于扩展"。
 *
 * 二、模块划分（写报告"软件设计"一节可以照这个画框图）
 *      User/main.c          初始化 + 主循环（调度器）
 *      User/APP_Task.c      应用任务：采样、按键、显示
 *      Hardware/HMI.c       淘晶驰串口屏协议（控件指令 + 按键帧解析）
 *      Middleware/USART.c   通用串口层（中断收 + IDLE 断帧 + DMA 发）
 *      Hardware/AD.c        ADC 驱动（DMA + 多点平均）
 *      Hardware/INA219.c    电流传感器驱动（软件 I2C）
 *      Middleware/I2C.c     软件 I2C 底层时序
 *      system/Timer.c       1ms 时基
 *
 * 三、分层原则
 *    上层可以调下层，下层绝不反过来调上层。
 *    所以 HMI.c 里看不到"电压"这个概念，它只知道 t0 这个控件；
 *    把"电压该显示成 12.34"这件事，是 APP_Task.c 决定的。
 * ========================================================================== */

/* 从站地址 = 学号后两位（十六进制）*/

#define APP_DEV_ADDR        0x02                      //Modbus 从站地址

/* 设定值步进与上下限（单位 mV）。按 0.5V 一档调，限制在 ADC 量程内 */

#define APP_SET_STEP_MV     500                  //每按一次 +/- 变化 500mV
#define APP_SET_MIN_MV      0                    //设定值下限 0V
#define APP_SET_MAX_MV      3300                 //设定值上限 3.3V
#define APP_SET_DEFAULT_MV  1200                 /* 上电默认设定值 = 1.20V */

/* 任务函数类型：指向"无参数、无返回值"的函数。
   有了它，才能把不同的函数塞进同一个数组里统一调用 —— 这是任务表的核心 */
   
typedef void (*TaskFn)(void);                    //任务函数指针类型

/* 一个任务的全部信息 */
typedef struct
{
    uint16_t period_ms;     /* 周期：每多少毫秒执行一次 */
    uint32_t last_ms;       /* 上次执行的绝对时刻（由主循环维护） */
    TaskFn   fn;            /* 到点后要执行的函数 */
} Task_t;                                        //任务表里的一行


Task_t *Task_Table(void);                        //返回任务表首地址

uint8_t Task_Count(void);                        //返回任务个数

/* ---------------- 工程量单位约定（全工程统一） ----------------
 *   电压 mV，3300 表示 3.300V
 *   电流 0.1mA，1234 表示 123.4mA
 * 采样值本身是 static 的，只在本文件内读写：Modbus 0x03 回读和屏显
 * 都在 APP_Task.c 内部直接取，不对外暴露访问接口。 */

uint8_t  App_IsSensorOk(void);                   //读传感器在线状态

/* ---------------- LED 控制 ----------------
 * 驱动本身在 LED.c（LED_Init / LED_Set / LED_IsOn），本层只是调用者。
 * LED 接 PC13（板载，低电平点亮）。两个业务入口最终都走 LED_Set：
 *   ① 串口屏两个按钮（控件 ID 0x24 / 0x25）；
 *   ② Modbus 4 区 0x0001（手册编号 40002），1 = 亮，0 = 灭。
 * main 上电调 LED_Init()，默认熄灭。
 * ★ 应用层不再导出 LED 接口，要用请直接 include "LED.h"，
 *   避免同一个功能有两套函数名 */

#endif                                          
