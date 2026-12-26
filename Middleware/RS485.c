#include "stm32f10x.h"                   /* GPIO / RCC 寄存器与库函数 */
#include "RS485.h"                       /* 本模块接口 */
#include "USART.h"                       /* 复用 USART_485 的收发与"是否发完"判断 */

/* ==========================================================================
 * RS485.c —— RS485 半双工方向控制实现
 *
 * 【一句话原理】
 *   RS485 是"两根线、多个设备、同一时刻只能一个人说话"的总线。
 *   MAX485 这类收发器把 UART 的 TX/RX 变成差分信号 A/B，
 *   但它只管电平转换，不会自己判断"什么时候该闭嘴" ——
 *   所以必须由 MCU 用 DE 引脚告诉它：现在是发还是收。
 *
 * 【为什么方向控制不能写在 Modbus.c 里】
 *   Modbus 是协议，RS485 是物理层。换成了 RS232 或 TTL，Modbus 代码一行都不用改，
 *   只是这个文件整个删掉。分层清楚，答辩也好讲。
 * ========================================================================== */

/* ---------------- 引脚定义（换脚只改这三行） ---------------- */
#define RS485_DE_PORT   GPIOA                    /* DE 接在 GPIOA 上 */
#define RS485_DE_PIN    GPIO_Pin_1               /* PA1 = DE/RE */
#define RS485_DE_RCC    RCC_APB2Periph_GPIOA     /* 对应时钟 */

/* 1 = 有一帧正在发，等它彻底发完才释放 DE。
 * 用 static 而不是局部变量：这个状态要跨多次函数调用保持 */
static uint8_t s_tx_pending = 0;

/**
  * 函    数：RS485 初始化
  * 说    明：只配一个推挽输出脚，上电立刻拉低（接收态）。
  *           ★ 顺序很重要：先把它拉低，再调 Usart_Init 开串口。
  *             否则串口一使能、TX 脚变成空闲高电平，DE 若恰好是高，
  *             总线上会冒出一小段无意义的电平，主机可能误判成帧起始。
  */
void RS485_Init(void)                            //初始化 DE 控制脚
{
    GPIO_InitTypeDef gpio;                       //GPIO 配置结构体

    RCC_APB2PeriphClockCmd(RS485_DE_RCC, ENABLE);    //开 GPIOA 时钟

    gpio.GPIO_Pin   = RS485_DE_PIN;              //PA1
    gpio.GPIO_Mode  = GPIO_Mode_Out_PP;          /* 推挽输出：要能主动拉高拉低 */
    gpio.GPIO_Speed = GPIO_Speed_50MHz;          //50MHz 足够，DE 不需要陡沿
    GPIO_Init(RS485_DE_PORT, &gpio);             //写入配置

    GPIO_ResetBits(RS485_DE_PORT, RS485_DE_PIN); /* 低电平 = 接收态，先当好听众 */
    s_tx_pending = 0;                            //没有任何待发的帧
}

void RS485_TxEnable(void)                        //切到发送态
{
    GPIO_SetBits(RS485_DE_PORT, RS485_DE_PIN);   //置高电平，DE=1，驱动器打开
}

void RS485_TxDisable(void)                       //切回接收态
{
    GPIO_ResetBits(RS485_DE_PORT, RS485_DE_PIN); //DE=0，驱动器变高阻
}

/**
  * 函    数：发一帧（非阻塞）
  * 参    数：data 数据首地址，len 字节数
  * 返 回 值：0 = 已启动，1 = 参数错误，2 = 上一帧还没发完
  * 说    明：这里只负责"拉高 DE + 启动 DMA"，不等发完。
  *           真正释放 DE 的动作在 RS485_Poll() 里，由主循环周期性调用。         
  *             9600 波特率下发 8 个字节要 8.3ms，1/9600*80，串口发一个字节10位，起始位+数据位+停止位
  */
uint8_t RS485_Send(const uint8_t *data, uint16_t len)   //发送一帧
{
    uint8_t r;

    if ((data == 0) || (len == 0u)) return 1;     // 参数非法
    if (Usart_IsTxBusy(USART_485)) return 2;      // 上一帧没发完：DE 保持不动，别掐断它

    RS485_TxEnable();                             // 先开驱动器，再启动 DMA

    r = Usart_Send(USART_485, data, len);         // 只调一次，返回1参数非法，2是上一帧没发完

    if (r == 0)                                   // 启动成功
    {
        s_tx_pending = 1;                         // 记下"有一帧在发"，等 RS485_Poll 释放 DE
        return 0;
    }

    /* ★ 启动失败时必须把 DE 收回接收态，否则驱动器一直占着总线，
       主站后面发来的每一个请求都会被顶掉，现象是"这块板子彻底失联"。
       但收回之前要先确认串口真的空闲 —— 如果确实还有一帧在发（r == 2），
       这时拉低 DE 会把那一帧拦腰截断，只能保持原状等它发完。 */
    if (!Usart_IsTxBusy(USART_485))
    {
        RS485_TxDisable();                        // 没有在发的帧，安全退回接收态
    }

    return (uint8_t)((r == 2) ? 2u : 1u);         // 如实把原因报给上层
}
/**
  * 函    数：推进发送状态机
  * 说    明：由 Modbus 任务每 2ms 调一次。
  *           Usart_IsTxBusy 内部同时检查"DMA 搬完"和"TC 置位"，
  *           返回 0 才代表最后一个停止位真的移出总线，此时拉低 DE 才安全。
  *           ★ 为什么周期必须小于 4ms：
  *             协议规定两帧之间至少隔 3.5 个字符时间，
  *             9600 波特率下约 4ms。如果 DE 释放得比这还慢，
  *             主机紧接着发来的下一个请求，首字节就会被我们的驱动器顶掉，
  *             现象是"偶尔丢一帧，重发就好"—— 这种毛病最难查。
  *             取 2ms 就有 2ms 的余量。
  */
void RS485_Poll(void)                            //检查是否可以释放 DE
{
    if (!s_tx_pending) return;                   //没有待发的帧

    if (!Usart_IsTxBusy(USART_485))              //确实发完了（DMA完 + TC置位）
    {
        RS485_TxDisable();                       //释放总线，回到接收态
        s_tx_pending = 0;                        //清标志
    }
}
