#include "stm32f10x.h"                 //芯片寄存器定义与 uint32_t 等基础类型
#include "Delay.h"                     //本模块的函数声明，保证声明与定义一致

/**
  * @brief  微秒级延时
  * @param  xus 延时时长，范围：0~233015
  * @retval 无
  */
void Delay_us(uint32_t xus)            //用 SysTick 定时器做忙等待延时
{
	SysTick->LOAD = 72 * xus;				//设置定时器重装值
	SysTick->VAL = 0x00;					//清空当前计数值
	SysTick->CTRL = 0x00000005;				//设置时钟源为HCLK，启动定时器
	while(!(SysTick->CTRL & 0x00010000));	//等待计数到0
	SysTick->CTRL = 0x00000004;				//关闭定时器
}

/**
  * @brief  毫秒级延时
  * @param  xms 延时时长，范围：0~4294967295
  * @retval 无
  */
void Delay_ms(uint32_t xms)            //毫秒延时：循环调用微秒延时
{
	while(xms--)                       //每循环一次减 1，共循环 xms 次
	{
		Delay_us(1000);                //一次 1000us = 1ms
	}
}
 
