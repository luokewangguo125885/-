#include "stm32f10x.h"                 
#include "HMI.h"                       //串口屏初始化与发送接口
#include "AD.h"                        //ADC 初始化
#include "Timer.h"                     //1ms 时基
#include "INA219.h"                    //电流传感器初始化
#include "Key.h"                       //按键初始化
#include "LED.h"                       //板载 LED 驱动（PC13）
#include "USART.h"                     //Usart_Init：485 端口
#include "RS485.h"                     //RS485 方向控制（DE）
#include "Modbus.h"                    //Modbus RTU 从站
#include "APP_Task.h"                  //任务表与应用层接口
#include <stdio.h>                     //sprintf

/* ==========================================================================
 * main.c —— 主程序：只负责"初始化"和"调度"
 *
 * 二、调度器的三个要点（答辩常问）
 *    ① 时基来自 Timer.c 的 1ms 中断，主循环拿 Timer_GetTick() 当绝对时间；
 *    ② 每个任务记住"上次执行的时刻"，用 now - last >= period 判断是否到期，
 *       无符号减法天然兼容 32 位回绕，也不会因为某次循环慢了几毫秒就漏掉任务；
 *    ③ 到期后**先更新时间戳再执行**，避免任务本身的耗时被算进周期里，
 *       否则实际周期会越跑越长。
 *
 * 三、执行时间预算（写报告"性能分析"可以直接用）
 *    一个 10ms 时间片内的实际占用约 0.4~0.7ms：
 *      Task_Key     解析按键 + 发一条屏指令        约 0.05ms
 *      Task_Sample  读 ADC 平均值 + 一次乘除        约 0.02ms
 *      INA219 读取（每 50ms 才发生一次）            约 0.3ms
 *    其余 9ms 全部空闲，足够再挂 Modbus。
 * ========================================================================== */

int main(void)                                    
{
    uint8_t  i;                                   //任务表循环变量
    uint8_t  n;                                   //任务个数
    uint32_t now;                                 //当前毫秒数
    uint32_t last;                                //上一次扫描的毫秒数
    Task_t  *tab;                                 //任务表首地址
    char     buf[16];                             //拼开机提示文本用

    /* 中断优先级分组：2 位抢占 + 2 位子优先级。
       Timer2 的 1ms 时基优先级最高，串口和 DMA 低一级，
       这样无论串口多忙，计时都不会丢拍 */
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);  

    Timer2_Init();          /* 1ms 时基，必须最先：INA219 的延时依赖它 */
    HMI_Init();             /* USART1 → 淘晶驰屏，115200 */
    AD_Init();              /* ADC1 + DMA，PA0 连续采集 */
    Key_Init();             /* PB5/PB1 上拉输入，没接按键也不影响 */
    LED_Init();             /* PC13 推挽输出，上电默认熄灭（引脚选择见 LED.c） */

    /* ---------------- RS485 + Modbus 从站 ----------------
       顺序不能反：先配 DE 脚并拉低（接收态），再开串口，最后告诉协议层地址。
       反过来做的话，串口一使能、TX 脚变空闲高电平，若 DE 恰好还是高，
       总线会冒出一段无意义电平，主机可能误判成帧的起始位 */
    RS485_Init();                  /* PA1 = DE，上电默认接收态 */
    Usart_Init(USART_485, 9600);   /* USART2：PA2=TX PA3=RX，9600 8N1 */
    Modbus_Init(APP_DEV_ADDR);     /* 从站地址 = 学号后两位（见 APP_Task.h） */

    /* INA219 初始化：0 = 成功；1 = 无应答（查供电 / 接线 / 上拉 / 地址）、
       2 = 校准寄存器写失败、3 = 回读配置寄存器失败、
       4 = 回读值与写入值不符（器件被复位或型号不对）。
       ★ 错误码无条件写到 t5：成功也写 "INA219 0"，
         这样屏上永远有一行能看出传感器状态，不用"空白 = 正常"这种要猜的约定。
         冷启动时这一条会被屏丢掉，Task_Display 会在开机窗口内用同一个来源重发。 */
    {
        uint8_t err = INA219_Init();              //初始化电流芯片，拿到错误码

        sprintf(buf, "INA219 %u", (unsigned)err); //拼成 "INA219 0" / "INA219 1"
        HMI_SetTextObj(HMI_OBJ_ERR, buf);         //写到 t5
    }

    /* 从站地址写在屏上，答辩时一眼能看出这块板子是几号机 */
    sprintf(buf, "0x%02X", (unsigned)APP_DEV_ADDR);   //拼成 "0x12"
    HMI_SetTextObj(HMI_OBJ_ADDR, buf);            //写到 t3

    /* 取任务表。表在 APP_Task.c 里，加任务不用改本文件 */
    tab = Task_Table();                           //拿到任务表首地址
    n   = Task_Count();                           //拿到任务个数

    last = Timer_GetTick();                       //记下调度起点

    /* ---------------- 主循环：全文唯一的一处 while(1) ---------------- */
    while (1)                                     //死循环，永不退出
    {
        now = Timer_GetTick();                    //读当前毫秒数

        /* 同一个毫秒内不重复扫描。
           这句话等价于"每个 1ms 节拍只工作一次，其余时间直接让开" */
        if (now == last)                          //还没到下一个毫秒
        {
            continue;                             //直接回去再读
        }
        last = now;                               //进入新的 1ms 节拍，更新基准

        /* 遍历任务表，谁到期就执行谁 */
        for (i = 0; i < n; i++)                   //逐个检查 4 个任务
        {
            /* 无符号减法比较：
               - 天然处理 32 位回绕（49.7 天）；
               - 用 >= 而不是 ==，即使主循环偶尔晚了几毫秒也不会漏掉任务；
               - 不要写成 if (now >= tab[i].last_ms + tab[i].period_ms)：
                 那样在回绕点附近会算错 */
            if ((uint32_t)(now - tab[i].last_ms) >= (uint32_t)tab[i].period_ms)   //到期了
            {
                /* ★ 先更新时间戳，再执行任务。
                   如果反过来（执行完再记时间），任务本身耗时就会被算进周期，
                   实际周期 = 设定周期 + 任务耗时，越跑越偏。
                   先更新还有一个好处：任务超时也不会连续补跑好几次 */
                tab[i].last_ms = now;             //先记下这次执行的时刻
                tab[i].fn();                      //再调用任务函数
            }
        }
    }
}
