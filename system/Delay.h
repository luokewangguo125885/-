#ifndef __DELAY_H                  //条件编译：防止本头文件被重复包含
#define __DELAY_H                  //第一次包含时定义宏，作为"已包含"标记

void Delay_us(uint32_t us);        //微秒级延时函数声明，参数单位：微秒
void Delay_ms(uint32_t ms);        //毫秒级延时函数声明，参数单位：毫秒

#endif                             //条件编译结束
