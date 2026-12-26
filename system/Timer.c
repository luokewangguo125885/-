#include "stm32f10x.h"                           //芯片寄存器定义、TIM 与 NVIC 的库函数

/* ==========================================================================
 * Timer.c —— 1ms 硬件时基（TIM2）
 *
 * 一、这个文件干什么
 *     用一个硬件定时器产生"每 1ms 加 1"的计数器，全工程所有需要计时的地方
 *     都读它。没有它，就只能用 Delay_ms() 死等，那样 CPU 什么都干不了。
 *
 * 二、1ms 是怎么算出来的（答辩常问，务必会推）
 *     STM32F103 主频 72MHz。APB1 总线最高只能跑 36MHz，所以 RCC 配置里
 *     APB1 分频 = 2，PCLK1 = 36MHz。
 *     但 STM32 有个硬件细节：APB1 预分频 ≠ 1 时，挂在 APB1 上的定时器
 *     时钟会被自动 ×2，所以 TIM2CLK = 36MHz × 2 = 72MHz。
 *
 *         计数频率 = TIM2CLK / (PSC + 1) = 72MHz / 7200 = 10kHz
 *                  → 每 0.1ms 计一个数
 *         中断周期 = (ARR + 1) / 10kHz = 10 / 10kHz = 1ms
 *
 *     ★ 上一次的版本 ARR 写的是 100-1，实际是 10ms 中断一次，
 *       但下面又把每次中断当成 1ms 去累加 s_tick_ms，
 *       结果"1ms 计数"其实是 10ms → 全系统慢 10 倍
 *       （10ms 采样变成 100ms，100ms 刷屏变成 1 秒）。
 *       现在改成 ARR = 10-1，中断真的是 1ms，计数才算数。
 *
 * 三、为什么用 32 位计数器而不是 8 位标志
 *     见 Timer.h 顶部说明：8 位标志"读一次清一次"会丢拍、有竞态。
 *     32 位计数器只增不减，主循环做减法比较，丢不掉也错不了。
 * ========================================================================== */

static volatile uint32_t s_tick_ms   = 0;   /* 毫秒计数：中断里 +1，主循环只读 */

/* volatile 的含义：告诉编译器"这个变量可能被中断改掉"，
   每次使用都必须老老实实从内存重新读，不许缓存到寄存器里优化掉。
   漏写 volatile 的后果：主循环 while (!flag); 会变成死循环，因为编译器
   认为 flag 在循环里没被修改过，直接优化成 if (!flag) while(1); */

/**
  * 函    数：定时器2初始化（1ms 中断）
  * 参    数：无
  * 返 回 值：无
  * 说    明：PSC = 7200-1、ARR = 10-1  →  72MHz/7200/10 = 1000Hz = 1ms
  */
void Timer2_Init(void)                                 //TIM2 初始化：产生 1ms 时基
{
    TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure; //时基配置结构体（PSC/ARR/计数模式）
    NVIC_InitTypeDef        NVIC_InitStructure;        //中断优先级配置结构体

    /* TIM2 挂在 APB1 总线上，必须先开它的时钟，否则写寄存器全部无效 */
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);   //打开 TIM2 时钟

    TIM_TimeBaseInitStructure.TIM_ClockDivision     = TIM_CKD_DIV1;      /* 死区/滤波时钟不分频 */
    TIM_TimeBaseInitStructure.TIM_CounterMode       = TIM_CounterMode_Up;/* 向上计数：0 → ARR → 溢出 */
    TIM_TimeBaseInitStructure.TIM_Period            = 10 - 1;            /* ARR：数到 10 溢出 = 1ms */
    TIM_TimeBaseInitStructure.TIM_Prescaler         = 7200 - 1;          /* PSC：72MHz → 10kHz */
    TIM_TimeBaseInitStructure.TIM_RepetitionCounter = 0;                 /* 高级定时器才用，TIM2 填 0 */
    TIM_TimeBaseInit(TIM2, &TIM_TimeBaseInitStructure);                  //把上面 5 个参数写进 TIM2

    /* 允许"更新事件"产生中断，也就是计数器溢出时进 TIM2_IRQHandler */
    TIM_ITConfig(TIM2, TIM_IT_Update, ENABLE);          //打开更新（溢出）中断，UG：产生更新事件 (Update generation)

    /* NVIC：抢占优先级 1 / 子优先级 1。
       分组是 NVIC_PriorityGroup_2（在 main 里设置），即 2 位抢占 + 2 位子优先级。
       抢占优先级数字越小越优先。以后 Modbus 串口中断若要比时基更急，
       就把它设成抢占 0，这样能打断时基中断。 */
	
    NVIC_InitStructure.NVIC_IRQChannel                   = TIM2_IRQn;  //中断通道：TIM2
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;          //抢占优先级 1（数字小=优先）
    NVIC_InitStructure.NVIC_IRQChannelSubPriority        = 1;          //子优先级 1（同抢抢占时比较）
    NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;     //使能该中断通道
    NVIC_Init(&NVIC_InitStructure);                                    //把优先级配置写入 NVIC

    /* 最后才启动定时器：配置没写完就启动，会先跑进几次中断 */
    TIM_Cmd(TIM2, ENABLE);                                             //启动 TIM2 开始计数
}

/**
  * 函    数：TIM2 中断服务函数（每 1ms 进来一次）
  * 说    明：中断里只做加减法。
  *           ★ 铁律：不许延时、不许 printf、不许读 I2C/ADC、不许刷屏。
  *             中断里多花 100us，主循环就少 100us，而且会拖慢所有同优先级中断。
  */
void TIM2_IRQHandler(void)                                  //1ms 到点，进这里
{
    /* 先判断是不是"更新"中断，再清标志。
       清标志必须放在业务之前：万一业务里又触发一次，标志不会被误清 */
    if (TIM_GetITStatus(TIM2, TIM_IT_Update) != RESET)       //确认是更新（溢出）中断，每次溢出中断72MHZ/PSC/ARR=1ms
    {
        TIM_ClearITPendingBit(TIM2, TIM_IT_Update);          //清挂起标志，否则会反复进中断

        s_tick_ms++;                        /* 全工程唯一的时间源，就这么简单 */
    }
}

/**
  * 函    数：读毫秒计数
  * 返 回 值：当前毫秒数
  * 说    明：32 位变量在 Cortex-M3 上读取不是原子操作（要两条 LDR 指令），
  *           如果读到低 16 位后、读高 16 位前正好被中断打断且高位进位，
  *           会读出一个"高低位拼接错"的野值（比如 0x0000FFFF 变成 0x00010000）。
  *           加一小段临界区即可，代价是几十个时钟周期。
  */
uint32_t Timer_GetTick(void)                               //先关中断，再读当前毫秒计数，再开
{
    uint32_t value;                                        //存放读到的值
    uint32_t primask = __get_PRIMASK();   /* 先记住"原来中断是开还是关" */

    __disable_irq();                      /* 关中断 */
    value = s_tick_ms;                    /* 此刻读取一定完整 */
    __set_PRIMASK(primask);               /* 恢复原状态：
                                             原来开就开，原来关就保持关。
                                             不要直接写 __enable_irq()，
                                             否则会把上层特意关掉的临界区提前打开 */

    return value;                                          //返回这一时刻的毫秒数
}

/**
  * 函    数：求 t0 到现在过去了多少毫秒
  * 参    数：t0 —— 之前用 Timer_GetTick() 取的时刻
  * 返 回 值：已经过去的毫秒数
  * 说    明：【回绕安全】32 位无符号数最大 4294967295，约 49.7 天后归零。
  *           假设 t0 = 4294967000，now = 200（已经回绕），
  *           直接 now - t0 会得到负数吗？不会——无符号减法按模 2^32 计算：
  *               200 - 4294967000 = 200 + (2^32 - 4294967000) = 200 + 296 = 496
  *           正好是真实经过的毫秒数。
  *           但如果写成 if (now > t0)，回绕那一刻判断就失效了。
  */
uint32_t Timer_Elapsed(uint32_t t0)                        //算经过了多少毫秒
{
    return (uint32_t)(Timer_GetTick() - t0);               //无符号相减，回绕也正确
}
