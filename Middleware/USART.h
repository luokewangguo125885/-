#ifndef __USART_H                              
#define __USART_H                               

#include <stdint.h>                             //用到 uint8_t / uint16_t / uint32_t

/* ==========================================================================
 * USART.h —— 通用串口收发层（屏和 Modbus 共用，不属于任何一个业务）
 *
 * 一、为什么要有这一层
 *    串口屏和 Modbus 的差别只在"怎么判断一帧结束"，而"收字节、存起来、
 *    发出去不阻塞"这三件事完全一样。抽出来写一次，两边各写几十行业务即可。
 *    以后要加 USART3 调试口，也只是在这里多注册一个端口。
 *
 * 二、三个设计要点（答辩可以直接讲）
 *    ① 收：中断里只把字节塞进缓冲区，不做任何解析。
 *       中断服务程序越短越好，解析放在主循环的任务里做。
 *    ② 断帧：靠 IDLE 中断（总线空闲一个字节时间）。
 *       比"用定时器数 3.5 个字符"可靠，因为它由硬件判定，不受主循环忙闲影响。
 *    ③ 发：DMA 搬运，函数立即返回。
 *
 * 三、端口分配（C8T6 只有 3 个 USART，必须提前定死）
 *      USART_HMI  USART1  PA9=TX  PA10=RX   115200   淘晶驰串口屏
 *      USART_485  USART2  PA2=TX  PA3 =RX    9600    Modbus RTU（RS485）
 *      USART3 的 PB10/PB11 被 INA219 的软件 I2C 占用，后面可以更改
 * ========================================================================== */

/* 端口编号：数组下标，0 和 1 */
#define USART_HMI        0    //淘晶驰串口屏（USART1）
#define USART_485        1    //Modbus RTU（USART2）
#define USART_NUM        2    //端口总数，决定内部状态数组的大小

/* 单帧最大长度。Modbus 最长 256，屏的按键帧只有 8 字节，
   取 128 足够，RAM 占用 = 2 个端口 × 128 字节 */
#define USART_RX_MAX     128          //每个端口的接收缓冲大小（字节）

/* 单次发送最大长度。屏的一条指令约 20 字节，留足余量 */
#define USART_TX_MAX     96           //每个端口的发送缓冲大小（字节）

/* ---------------- 初始化 ----------------
 * port：USART_HMI / USART_485
 * baud：波特率。屏必须 115200，Modbus 常用 9600
 * 注意：本函数会配置 GPIO、DMA、NVIC，每个端口只需调用一次 */
void Usart_Init(uint8_t port, uint32_t baud);        //初始化指定串口（GPIO+DMA+中断）

/* ---------------- 发送（非阻塞） ----------------
 * 把数据拷进内部缓冲后启动 DMA，立即返回。
 * 返回值：0 = 已启动，1 = 参数错误，2 = 上一帧还没发完 */
uint8_t Usart_Send(uint8_t port, const uint8_t *data, uint16_t len);   //启动一次 DMA 发送

/* 上一帧是否还在发送中。*/
uint8_t Usart_IsTxBusy(uint8_t port);                //1=还在发，0=已彻底发完

/* ---------------- 接收 ----------------*/
uint8_t Usart_IsFrameReady(uint8_t port);        //返回1，有整帧待取

/* 取走一帧。
 * out/max：用户缓冲区及其容量；返回实际长度，0 表示当前没有帧。
 * ★ 取走即清空，重复调用不会拿到同一帧两次 */
uint16_t Usart_ReadFrame(uint8_t port, uint8_t *out, uint16_t max);    //拷贝一帧并清标志，返回这一帧字节数


void Usart_Flush(uint8_t port);                  //丢掉当前帧，重新开始收


uint32_t Usart_GetOverflow(uint8_t port);        //读溢出次数，用于诊断

#endif
