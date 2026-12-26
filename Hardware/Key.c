#include "stm32f10x.h"
#include "Key.h"

void Key_Init(void)
{
    GPIO_InitTypeDef gpio;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    gpio.GPIO_Pin   = GPIO_Pin_5 | GPIO_Pin_1;
    gpio.GPIO_Mode  = GPIO_Mode_IPU;        /* 上拉输入，未接按键也保持高电平 */
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &gpio);
}

uint8_t Key_Scan(void)
{
    return KEY_NONE;                        /* 板载按键已取消，实际只用串口屏按钮 */
}
