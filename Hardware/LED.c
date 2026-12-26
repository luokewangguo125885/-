#include "stm32f10x.h"                   //GPIO / RCC 寄存器定义
#include "LED.h"                         //本驱动的对外接口

/* ==========================================================================
 * LED.c —— 板载 LED 驱动
 *
 * 一、引脚怎么选
 *   默认用板载 PC13：蓝 Pill 板上是 3.3V → 470Ω → LED → PC13，低电平点亮，
 *   所以"亮"对应 GPIO 输出低，"灭"对应输出高。
 *   ★ 为什么不放在 PA6：PA6 是 TIM3_CH1，任务书要求的频率采集要用它，
 *     现在占了，等写频率时还得再搬一次脚（PB6 自环测试也要用 PA6 收）。
 *   ★ 如果板上没有 PC13 LED，改成外接 LED，只改下面四个宏：
 *        LED_RCC        → RCC_APB2Periph_GPIOA
 *        LED_PORT       → GPIOA
 *        LED_PIN        → GPIO_Pin_7
 *        LED_LIT_LEVEL  → 1      （PA7 → 1kΩ → LED → GND，高电平点亮）
 *
 * 二、PC13 的电气限制（答辩可能问）
 *   数据手册规定 PC13 只能灌/拉 3mA 左右，输出速度最高 2MHz。
 *   所以它只能点一颗指示 LED，不能直接驱动蜂鸣器或继电器线圈。
 * ========================================================================== */

#define LED_RCC          RCC_APB2Periph_GPIOC   /* LED 所在端口的时钟 */
#define LED_PORT         GPIOC                  /* LED 所在端口 */
#define LED_PIN          GPIO_Pin_13            /* LED 引脚 */
#define LED_LIT_LEVEL    0                      /* 点亮时的电平：0 = 低电平点亮 */

static uint8_t s_led_on = 0;                    /* 1 = 灯亮，0 = 灯灭 */

/**
  * 函    数：LED 初始化（由 main 调用一次）
  * 说    明：推挽输出，上电默认熄灭。PC13 速度只能开到 2MHz。
  */
void LED_Init(void)
{
    GPIO_InitTypeDef g;                        /* GPIO 配置结构体 */

    RCC_APB2PeriphClockCmd(LED_RCC, ENABLE);   /* 开 GPIOC 时钟 */

    g.GPIO_Pin   = LED_PIN;                    /* 选中 PC13 */
    g.GPIO_Mode  = GPIO_Mode_Out_PP;           /* 推挽输出 */
    g.GPIO_Speed = GPIO_Speed_2MHz;            /* PC13 最高只允许 2MHz */
    GPIO_Init(LED_PORT, &g);                   /* 写入配置 */

    LED_Set(0);                                /* 上电默认熄灭 */
}

/**
  * 函    数：设置 LED 亮灭
  * 参    数：on = 1 点亮，0 熄灭
  * 说    明：只改 s_led_on 和引脚电平，三个入口（屏按钮 / Modbus / 以后的按键）
  *           都走这里，保证"谁改的"不影响状态一致性。
  */
void LED_Set(uint8_t on)
{
    uint8_t level;                             /* 真正要写到引脚上的电平 */

    s_led_on = (uint8_t)(on ? 1u : 0u);        /* 记下逻辑状态 */

    /* 点亮和熄灭的电平互补：异或 1 就取反。
       换成高电平点亮的板子，只要改 LED_LIT_LEVEL 一个宏，这里不用动 */
    level = (uint8_t)(s_led_on ? LED_LIT_LEVEL : (uint8_t)(LED_LIT_LEVEL ^ 1u));

    GPIO_WriteBit(LED_PORT, LED_PIN, (BitAction)level);   /* level=1 → Bit_SET */
}

/**
  * 函    数：读 LED 当前状态
  * 返 回 值：1 = 亮，0 = 灭
  * 说    明：读的是逻辑状态，不是引脚电平 —— 低电平点亮时，
  *           引脚为 0 恰恰表示"亮"，直接读引脚会得到相反的结果。
  */
uint8_t LED_IsOn(void)
{
    return s_led_on;
}
