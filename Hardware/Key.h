#ifndef __KEY_H
#define __KEY_H

#include <stdint.h>

/* 物理按键已取消（改用触摸屏按钮）。
 * 这里保留 Key_Init / Key_Scan 的最小接口，保证 APP_Task.c 里原有引用能编译，
 * 以及 PB5/PB1 维持上拉输入；Key_Scan 永远返回 KEY_NONE。 */

#define KEY_NONE    0u
#define KEY_RUN     1u
#define KEY_RESET   2u

void    Key_Init(void);
uint8_t Key_Scan(void);

#endif
