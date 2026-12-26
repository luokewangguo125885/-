#include "stm32f10x.h"                   //USART/DMA/GPIO/NVIC 寄存器与库函数
#include "USART.h"                       //本模块接口声明
#include <string.h>                      //memcpy

/* ==========================================================================
 * USART.c —— 通用串口收发实现
 *
 * 数据通路（以屏为例，Modbus 完全一样，只是换端口）：
 *
 *   屏 --TX--> PA10 --RXNE 中断--> s_port[0].rx[] --IDLE 中断--> rx_ready=1
 *                                                                  |
 *                          主循环 HMI_Poll → Usart_ReadFrame <-----+
 *
 *   TX: HMI 组帧 → Usart_Send 拷入 s_port[0].tx[] → 启动 DMA1_CH4 → 立即返回
 *       最后一个字节移出后，USART 的 TC 标志置位，Usart_IsTxBusy 才返回 0
 *
 * 【为什么发送完成要等 TC 而不是 DMA 的"传输完成"】
 *   DMA 的 TC 只表示"数据已经全部写进 USART 的发送数据寄存器 DR"，
 *   此时最后一个字节可能还在移位寄存器里没发完（9600 波特率下差 1ms 多）。
 *   如果这时就拉低 RS485 的 DE，最后一字节会被拦腰截断，
 *   主机收到的是长度不足的帧 → 表现为"偶尔 CRC 错"或"没有应答"。
 *   所以必须等 USART 自己的 TC。本层把这件事封在 Usart_IsTxBusy 里，
 *   上层（将来的 RS485.c）只要看到返回 0 就可以安全释放 DE。
 * ========================================================================== */

/* 一个端口的全部运行状态 */
typedef struct
{
    USART_TypeDef       *reg;       /* USART1 / USART2 */
    DMA_Channel_TypeDef *dma;       /* 对应的发送 DMA 通道 */

    uint8_t  rx[USART_RX_MAX];      /* 接收缓冲：一帧未取走之前都留在这里 */
    volatile uint16_t rx_len;       /* 当前已收到的字节数（中断写） */
    volatile uint8_t  rx_ready;     /* 1 = 有一帧待取（中断置位，取帧时清零） */
    volatile uint32_t rx_overflow;  /* 缓冲写满仍未断帧的次数 */

    uint8_t  tx[USART_TX_MAX];      /* 发送缓冲：DMA 直接从这块内存搬运，必须常驻 */
    volatile uint8_t tx_busy;       /* 1 = 发送进行中 */
    volatile uint8_t dma_done;      /* 1 = DMA 已搬完，但末字节可能还在移位寄存器 */
} Port_t;                           //t代表Type建表格

static Port_t s_port[USART_NUM];     //port前面s代表static  只能在这个文件用

static void Port_Isr(uint8_t port);                              //串口中断的公共处理函数
static void DMA_Isr(uint8_t port, uint32_t it_flag, DMA_Channel_TypeDef *channel);   //DMA 发送完成处理

/* ==========================================================================
 * 初始化
 * ========================================================================== */
void Usart_Init(uint8_t port, uint32_t baud)     //初始化一个串口端口   baud波特率
{
    Port_t *pt = &s_port[port];                  //取出该端口的状态结构体
    GPIO_InitTypeDef  gpio;                      //GPIO 配置
    USART_InitTypeDef us;                        //串口参数配置
    DMA_InitTypeDef   dma;                       //DMA 配置
    NVIC_InitTypeDef  nvic;                      //中断优先级配置

    /* 端口与 DMA 通道的对应关系是芯片定死的，不能随便选：
       USART1_TX → DMA1 通道 4；USART2_TX → DMA1 通道 7 */
    pt->reg = (port == USART_HMI) ? USART1 : USART2;              //选寄存器基址
    pt->dma = (port == USART_HMI) ? DMA1_Channel4 : DMA1_Channel7; //选发送 DMA 通道

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_AFIO, ENABLE);  //开 GPIOA/复用功能时钟
    RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA1, ENABLE);            //DMA1 挂在 AHB 上

    gpio.GPIO_Speed = GPIO_Speed_50MHz;                         
    gpio.GPIO_Mode  = GPIO_Mode_AF_PP;          /* TX：复用推挽输出 */

    if (port == USART_HMI)                       //USART1：PA9/PA10      陶静吃串口屏
    {
        RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1, ENABLE);    //开 USART1 时钟

        gpio.GPIO_Pin = GPIO_Pin_9;             /* PA9  = USART1_TX */
        GPIO_Init(GPIOA, &gpio);                                  

        gpio.GPIO_Pin  = GPIO_Pin_10;           /* PA10 = USART1_RX */
        gpio.GPIO_Mode = GPIO_Mode_IN_FLOATING; /* RX 必须浮空输入，接收外部电平 */
        GPIO_Init(GPIOA, &gpio);                                  
    }
    else                                         //USART2：PA2/PA3      RES485总线
    {
        RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE);    //开 USART2 时钟（APB1）

        gpio.GPIO_Pin = GPIO_Pin_2;             /* PA2 = USART2_TX */
        GPIO_Init(GPIOA, &gpio);                                  //PA2 配成复用推挽

        gpio.GPIO_Pin  = GPIO_Pin_3;            /* PA3 = USART2_RX */
        gpio.GPIO_Mode = GPIO_Mode_IN_FLOATING;
        GPIO_Init(GPIOA, &gpio);                                  //PA3 配成浮空输入
    }

    /* 8 位数据、1 位停止、无校验、无流控 —— Modbus RTU 和淘晶驰屏都是这个格式 */
    USART_StructInit(&us);                                 //先填一组默认值
    us.USART_BaudRate            = baud;                  //波特率由调用方决定，串口屏要115200，RES485要9600
    us.USART_WordLength          = USART_WordLength_8b;   //8 位数据位
    us.USART_StopBits            = USART_StopBits_1;      //1 位停止位
    us.USART_Parity              = USART_Parity_No;       //无校验
    us.USART_HardwareFlowControl = USART_HardwareFlowControl_None;  //无硬件流控
    us.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;   //收发都开
    USART_Init(pt->reg, &us);                    //写入串口寄存器

    /* 只开两个中断：收到字节、总线空闲。
       注意：IDLE 中断是"断帧"的关键，漏开它就要靠定时器数间隔，麻烦十倍 */
    USART_ITConfig(pt->reg, USART_IT_RXNE, ENABLE);   //收到一个字节就进中断
    USART_ITConfig(pt->reg, USART_IT_IDLE, ENABLE);   //总线空闲（一帧结束）进中断

    /* 发送 DMA：内存 → 外设（DR），普通模式，每次发送重新设长度 */
    DMA_DeInit(pt->dma);                         //先把该通道复位成默认值
    DMA_StructInit(&dma);                       
    dma.DMA_PeripheralBaseAddr = (uint32_t)&(pt->reg->DR);      //目标：串口数据寄存器
    dma.DMA_MemoryBaseAddr     = (uint32_t)pt->tx;              //源：本端口的发送缓冲，数组
    dma.DMA_DIR                = DMA_DIR_PeripheralDST;         //方向：内存 → 外设
    dma.DMA_BufferSize         = 1;                             /* 每次发送前重设，这里填 1 即可，对应传输数量寄存器*/
    dma.DMA_PeripheralInc      = DMA_PeripheralInc_Disable;     //外设地址固定
    dma.DMA_MemoryInc          = DMA_MemoryInc_Enable;          /* 内存地址自增 */
    dma.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte;   //外设按字节访问
    dma.DMA_MemoryDataSize     = DMA_MemoryDataSize_Byte;       //内存按字节访问
    dma.DMA_Mode               = DMA_Mode_Normal;               //普通模式，发一次传一次
    dma.DMA_Priority           = DMA_Priority_Medium;           //中等优先级
    dma.DMA_M2M                = DMA_M2M_Disable;               //不是内存到内存
    DMA_Init(pt->dma, &dma);                    
    DMA_ITConfig(pt->dma, DMA_IT_TC, ENABLE);   /* 搬完了通知一声，好去等 TC，TC是传输完成标志位 */

    /* 允许 USART 发出 DMA 请求。*/
    USART_DMACmd(pt->reg, USART_DMAReq_Tx, ENABLE);   

    /* 中断优先级：抢占级 2，低于 1ms 时基（抢先级 1）。
       这样即使串口正在处理一帧，1ms 计时中断也能立刻打断它，
       计时永远不会因为通信忙而丢拍 —— 这是"非阻塞"能成立的前提 */
    nvic.NVIC_IRQChannel = (port == USART_HMI) ? USART1_IRQn : USART2_IRQn;  //选串口中断通道
    nvic.NVIC_IRQChannelPreemptionPriority = 2;   //抢占优先级 2（低于时基的 1）
    nvic.NVIC_IRQChannelSubPriority        = 1;   //子优先级 1
    nvic.NVIC_IRQChannelCmd                = ENABLE;   //使能
    NVIC_Init(&nvic);                             

    nvic.NVIC_IRQChannel = (port == USART_HMI) ? DMA1_Channel4_IRQn : DMA1_Channel7_IRQn;  //DMA 中断通道
    nvic.NVIC_IRQChannelPreemptionPriority = 2;   //与串口同抢占级
    nvic.NVIC_IRQChannelSubPriority        = 2;   //子优先级低一点
    NVIC_Init(&nvic);                             

    USART_Cmd(pt->reg, ENABLE);                   //最后才使能串口
}

/* ==========================================================================
 * 发送
 * ========================================================================== */
uint8_t Usart_Send(uint8_t port, const uint8_t *data, uint16_t len)  //启动一次 DMA 发送  返回1参数非法，2是上一帧没发完
{
    Port_t *pt = &s_port[port];                   //取出端口状态

    if (data == 0 || len == 0 || len > USART_TX_MAX) return 1;   //参数非法直接返回 1

    /* 顺手回收上一帧的状态：如果上一帧其实已经发完了，这里会把它清掉，
       避免出现"明明空闲却一直返回忙"的假死 */
    (void)Usart_IsTxBusy(port);           
    if (pt->tx_busy) return 2;            //说明上一次没有发完，返回错误值

    /* 必须拷贝：DMA 是后台搬运，函数返回后调用方的缓冲区可能被覆盖 */
    memcpy(pt->tx, data, len);                    //把要发的数据拷进常驻缓冲

    pt->dma_done = 0;                             //清"DMA 搬完"标志
    pt->tx_busy  = 1;                             //标记"正在发送"

    DMA_Cmd(pt->dma, DISABLE);                    //改参数前必须先关 DMA
    pt->dma->CMAR  = (uint32_t)pt->tx;     //CMAR是DMA 的“存储器地址寄存器”
    pt->dma->CNDTR = len;                  //CNDTR是DMA 的“数据传输数量寄存器”


    USART_ClearFlag(pt->reg, USART_FLAG_TC);      //清发送完成标志，避免误判

    DMA_Cmd(pt->dma, ENABLE);                     //启动 DMA，开始搬运

    return 0;                                     //0 = 已成功启动
}

uint8_t Usart_IsTxBusy(uint8_t port)        //判定发送上一次是否完成，恢复开始状态函数
{
    Port_t *pt = &s_port[port];                   

    if (!pt->tx_busy) return 0;                   //传送完成的结果

    /* 两个条件都满足才算真的发完：
       dma_done==1 —— DMA 搬砖工把内存里的数据，全部搬运到了串口的 DR 寄存器
	   TC       —— 传送带上字节已经全部传走*/
    if (pt->dma_done && USART_GetFlagStatus(pt->reg, USART_FLAG_TC) != RESET)       
    {
        pt->tx_busy  = 0;                         //清除"正在发送"标志
        pt->dma_done = 0;                         //清除"搬运完成"标志
        return 0;                                 //告诉上层：可以发下一条了
    }

    return 1;                                     //还在发，上层等下一拍再来
}

/* ==========================================================================
 * 接收
 * ========================================================================== */
uint8_t Usart_IsFrameReady(uint8_t port)    //只读不写，绝不改变任何状态
{
    return s_port[port].rx_ready;                 //1 = 有一整帧等着取
}

uint16_t Usart_ReadFrame(uint8_t port, uint8_t *out, uint16_t max)     //*out主循环传进来的数组，正常读取
{
    Port_t  *pt = &s_port[port];                  
    uint16_t n;                                   //这一帧的长度
    uint32_t primask;                             //保存原中断状态

    if (out == 0 || max == 0 || !pt->rx_ready) return 0;   //没帧或参数错，返回 0

    primask = __get_PRIMASK();                    
    __disable_irq();                             

    n = pt->rx_len;                               //取这一帧的实际长度

    /* ★ 帧比调用方的缓冲区还长：整帧丢弃，绝不交半截出去。
       以前是 n > max 就截断到 max 再返回，调用方拿到的是一个"短了的帧"——
       它可能正好满足某个更宽松的长度判断，被当成合法帧处理。
       宁可丢一帧（下一帧马上就补上），也不能让上层看到残缺数据。 */
    if (n > max)
    {
        pt->rx_len   = 0;                         //丢弃整帧
        pt->rx_ready = 0;
        pt->rx_overflow++;                        //记一次"超长"，诊断时能看出来
        if (!primask) __enable_irq();
        return 0;
    }

    memcpy(out, pt->rx, n);                       //把数据拷给调用方

    pt->rx_len   = 0;                             //清长度，表示已取走
    pt->rx_ready = 0;                             //清"有帧"标志

    if (!primask) __enable_irq();                 //原来开着才重新开

    return n;                                     //返回这一帧的字节数
}

void Usart_Flush(uint8_t port)    //异常丢弃，清理乱码
{
    Port_t  *pt = &s_port[port];                  
    uint32_t primask = __get_PRIMASK();           

    __disable_irq();                             
    pt->rx_len   = 0;                             //丢弃已收字节
    pt->rx_ready = 0;                             //丢弃整帧标志
    if (!primask) __enable_irq();                
}

uint32_t Usart_GetOverflow(uint8_t port)          //读溢出次数
{
    return s_port[port].rx_overflow;              //正常应恒为 0
}

/* ==========================================================================
 * 中断服务程序
 * ========================================================================== */

/**
  * 函    数：串口公共中断处理
  * 说    明：只做三件事 —— 存字节、判帧尾、清标志。绝不解析、绝不发送。
  */
static void Port_Isr(uint8_t port)                //USART1/USART2 共用的中断处理
{
    Port_t *pt = &s_port[port];                   //取出端口状态

    /* ---- ① 收到一个字节 ---- */
    if (USART_GetITStatus(pt->reg, USART_IT_RXNE) != RESET)    //接收数据非空
    {
        uint8_t d = (uint8_t)(pt->reg->DR & 0xFFu);   /* 读 DR 同时清 RXNE */

        /* 上一帧还没被主循环取走，又来了新的一帧：丢旧留新。 */
        if (pt->rx_ready)                         //上一帧还在缓冲里没被取走
        {
            pt->rx_len   = 0;                     //丢掉旧帧
            pt->rx_ready = 0;                     //清标志，重新开始收
        }

        if (pt->rx_len < USART_RX_MAX)            //缓冲还有空间
        {
            pt->rx[pt->rx_len++] = d;             //存下这个字节，长度加 1
        }
        else
        {
            /* 缓冲满了还没断帧：多半是波特率不对，或对方一直在发。
               清空重来，别让后面的数据永远接不进来 */
            pt->rx_len = 0;                       //清空缓冲
            pt->rx_overflow++;                    //记一次溢出，方便诊断
        }
    }

    /* ---- ② 总线空闲：一帧结束 ---- */
    if (USART_GetITStatus(pt->reg, USART_IT_IDLE) != RESET)   //总线空闲了一个字节时间
    {
        volatile uint16_t dummy;                  //只为了完成"读 SR 再读 DR"的清除序列

        /* IDLE 的清除序列是"先读 SR 再读 DR"，少读一次标志不会消失，
           中断会一直重进，主循环再也跑不动 */
        dummy = pt->reg->SR;                      //先读状态寄存器
        dummy = pt->reg->DR;                      //再读数据寄存器，IDLE 才被清掉
        (void)dummy;      

        if (pt->rx_len > 0)                       //确实收到了数据才算一帧
        {
            pt->rx_ready = 1;        /* 交给主循环去解析 */
        }
    }
}

void USART1_IRQHandler(void)     //启动文件只认USART1_IRQHandler，包装函数名字
{
    Port_Isr(USART_HMI);                          //转给公共处理函数，端口号 0
}

void USART2_IRQHandler(void)                     //USART2（485）中断入口
{
    Port_Isr(USART_485);                          //转给公共处理函数，端口号 1
}

/* ==========================================================================
 * DMA 发送完成中断
 * 只置一个标志就退出：真正的"发完"判断在 Usart_IsTxBusy 里做，
 * 中断里绝不去等 TC 标志（9600 下要等 1ms 以上，会把时基拖垮）
 * ========================================================================== */
static void DMA_Isr(uint8_t port, uint32_t it_flag, DMA_Channel_TypeDef* channel)   //DMA 传输完成
{
    if (DMA_GetITStatus(it_flag) != RESET)        //确认是自己这个通道的 TC 中断
    {
        DMA_ClearITPendingBit(it_flag);           //清中断标志
        DMA_Cmd(channel, DISABLE);                //关掉通道，等待下一次发送
        s_port[port].dma_done = 1;                //置"搬运完成"，配合 TC 判断真正发完
    }
}
// 然后门面里就写一行：
void DMA1_Channel4_IRQHandler(void) { DMA_Isr(USART_HMI, DMA1_IT_TC4, DMA1_Channel4); }   //USART1 的 DMA 中断
void DMA1_Channel7_IRQHandler(void) { DMA_Isr(USART_485, DMA1_IT_TC7, DMA1_Channel7); }   //USART2 的 DMA 中断
