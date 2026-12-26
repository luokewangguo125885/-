#include "Modbus.h"                      /* 本模块接口、寄存器表、功能码 */
#include "RS485.h"                       /* 回帧时要用 RS485_Send（含 DE 控制） */
#include "USART.h"                       /* 收帧：Usart_IsFrameReady / Usart_ReadFrame */
#include <string.h>                      /* memcpy */

/* ==========================================================================
 * Modbus.c —— Modbus RTU 从站协议实现
 *
 * 一、一帧长什么样（RTU 模式，全部二进制）
 *
 *      请求：[从站地址 1B][功能码 1B][数据 nB][CRC 低 1B][CRC 高 1B]
 *      CRC 覆盖"地址 + 功能码 + 数据"，不含 CRC 自己，低字节先发。
 *
 *      0x03 读保持寄存器                 一个寄存器两个字节
 *        TX：  02 03 00 00 00 02 CRC           id+功能码+起始地址    +寄存器数量+CRC
 *        RX：  02 03 04 [高][低][高][低] CRC   id+功能码+寄存器字节数+数据      +CRC
 
 *      0x04 读输入寄存器                 一个寄存器两个字节
 *        TX：  02 03 00 00 00 02 CRC           id+功能码+起始地址    +寄存器数量+CRC
 *        RX：  02 03 04 [高][低][高][低] CRC   id+功能码+寄存器字节数+数据      +CRC
 
 *      0x06 写单个寄存器
 *        请求：02 06 00 00 04 B0 CRC           id+功能码+起始地址+写入数据+CRC
 *              （写 40001 = 1200 mV；地址换 00 01 就是写运行状态、00 02 写 LED）
 *        应答：原样回显请求的前 6 字节 + CRC
 *
 *      0x10 写多个寄存器
 *        请求：02 10 00 00 00 02 04 [d1h d1l d2h d2l] CRC    id+功能码+起始地址+寄存器数量+字节数+写入数据+CRC
 *              （一次写 40001、40002：设定值 + LED，两个都连续且在可写区）
 *        应答：02 10 00 00 00 02 CRC                         id+功能码+起始地址+寄存器数量+CRC
 *
 *        ★ 0x10 是"事务式"的：应用层先整段校验，全部合法才逐个写入。
 *          只要有一个地址不存在或值越界，一个寄存器都不会被改动，
 *          主站收到的异常码与"什么都没发生"完全对应。
 *
 *      异常应答：[地址][功能码 | 0x80][异常码][CRC]
 *
 *        · 0x03 / 0x04 要求帧长严格等于 8，否则回异常码 03
 *        · 0x10 要求"寄存器个数 = 字节数/2"且帧长严格匹配
 *        · 写只读寄存器 → 异常码 02（非法地址）
 *
 * 三、广播（地址 0）
 *      协议规定：地址 0 是广播，所有从站都要执行，但**谁也不许应答**，
 *      否则总线上多个从站同时开口会撞车。本文件用 s_reply 统一拦截。
 *      ★ 广播只对"写"功能码有意义（0x05 / 0x06 / 0x0F / 0x10）。
 *        0x03 / 0x04 是"点名要数据"，广播读没有任何语义，直接忽略，
 *        连解析都不做 —— 这也是协议规范的要求。
 * ========================================================================== */

#define MB_ADDR_BROADCAST   0x00         /* 广播地址 */
#define MB_FRAME_MAX        128          /* 与 USART_RX_MAX 保持一致 */

/* ---------------- 编译期自检 ----------------
 * 这几条在编译阶段就会报错，比运行到现场才发现"回帧被截断"要省事得多。
 * 预处理阶段只能算常量表达式，所以全部用宏参与运算。 */
#if (MB_FRAME_MAX > USART_RX_MAX)
#error "Modbus 帧缓冲大于串口接收缓冲，长帧会被截断"
#endif

#if (MB_MAX_REG_COUNT < 1) || (MB_MAX_REG_COUNT > 16)
#error "MB_MAX_REG_COUNT 超出合理范围（1~16）"
#endif

/* 读应答最长 = 地址1 + 功能码1 + 字节数1 + 2N + CRC2，必须装得进发送缓冲 */
#if ((3 + 2 * MB_MAX_REG_COUNT + 2) > USART_TX_MAX)
#error "Modbus 读应答超出 USART_TX_MAX，需要加大发送缓冲"
#endif

/* 0x10 请求最长 = 地址1 + 功能码1 + 起始2 + 数量2 + 字节数1 + 2N + CRC2 */
#if ((9 + 2 * MB_MAX_REG_COUNT) > MB_FRAME_MAX)
#error "Modbus 写多寄存器请求超出 MB_FRAME_MAX"
#endif

static uint8_t  s_addr   = 1;            /* 本机从站地址，由 Modbus_Init 设定 */
static uint8_t  s_rx[MB_FRAME_MAX];      /* 收到的一帧 */
static uint8_t  s_tx[MB_FRAME_MAX];      /* 要回的帧（不含 CRC，发送前再补） */
static uint8_t  s_reply  = 1;            /* 1 = 需要应答，0 = 广播不回 */
static uint32_t s_frames = 0;            /* 收到并校验通过的帧数 */
static uint32_t s_errors = 0;            /* CRC / 长度错误被丢掉的帧数 */

/**
  * 函    数：CRC16（Modbus 专用）
  * 参    数：buf 数据首地址，len 字节数
  * 返 回 值：16 位 CRC，低字节先发
  * 说    明：多项式 0xA001（0x8005 的位反转），初值 0xFFFF，不取反。
  *           逐位算虽然比查表慢，但 9600 波特率下一帧最多 256 字节，
  *           算一次不到 0.2ms，完全不值得为它多占 512 字节 Flash。
  */
static uint16_t MB_CRC16(const uint8_t *buf, uint16_t len)
{
    uint16_t crc = 0xFFFFu;                  /* 初值固定 0xFFFF */
    uint8_t  i;

    while (len--)                            /* 逐字节 */
    {
        crc ^= (uint16_t)(*buf++);           /* 异或进低 8 位 */
        for (i = 0; i < 8u; i++)             /* 逐位处理 */
        {
            if (crc & 0x0001u)               /* 最低位是 1 */
            {
                crc = (uint16_t)((crc >> 1) ^ 0xA001u);   /* 右移后异或多项式 */
            }
            else
            {
                crc = (uint16_t)(crc >> 1);  /* 否则只右移 */
            }
        }
    }

    return crc;                              /* 高字节在 bits15~8，低字节在 bits7~0 */
}

/**
  * 函    数：补 CRC 并发出
  * 说    明：调用方给的 len 不含 CRC，本函数在末尾补两字节再交给 RS485。
  *           s_reply == 0（广播）时直接返回，一个字节都不发。
  */
static void MB_SendFrame(uint8_t *frame, uint16_t len)
{
    uint16_t crc;

    if (!s_reply) return;                    /* 广播：执行但不回答 ，1表示需要应答*/

    crc = MB_CRC16(frame, len);              /* 只对前面 len 字节算 */

    frame[len]      = (uint8_t)(crc & 0x00FFu);   /* ★ CRC 低字节先发 */
    frame[len + 1u] = (uint8_t)(crc >> 8);        /* 再发高字节 */

    (void)RS485_Send(frame, (uint16_t)(len + 2u));    /* 非阻塞发送 */
}

/**
  * 函    数：回一个异常应答
  * 参    数：fc 原功能码，code 异常码
  * 说    明：功能码最高位置 1 表示"这是异常应答"，
  *           主站据此区分"正常数据"和"出错了"。
  */
static void MB_SendException(uint8_t fc, uint8_t code)
{
    uint8_t f[5];                            /* 地址+功能码+异常码 = 3 字节，+CRC = 5 */

    f[0] = s_addr;                           /* 用本机地址，不用广播地址 */
    f[1] = (uint8_t)(fc | 0x80u);            /* ★ 功能码最高位置 1 ，|按位或*/
    f[2] = code;                             /* 异常码 */

    MB_SendFrame(f, 3u);                     /* 补 CRC 后发出 */
}

/**
  * 函    数：把应用层的返回值翻译成异常码并发出
  * 参    数：fc 原功能码，r 应用层回调的返回值
  */
static void MB_SendWriteException(uint8_t fc, uint8_t r)
{
    if (r == MB_ERR_VALUE)
    {
        MB_SendException(fc, MB_EX_ILLEGAL_VALUE);    /* 值超范围 → 03 */
    }
    else
    {
        MB_SendException(fc, MB_EX_ILLEGAL_ADDRESS);  /* 地址不存在/只读 → 02 */
    }
}

/**
  * 函    数：处理 0x03 / 0x04（读寄存器）
  * 说    明：两个功能码查两张不同的表 ——
  *             0x04 读 3 区输入寄存器（采集量，只读），
  *             0x03 读 4 区保持寄存器（参数 + 设备信息）。
  *           帧格式完全一样，只有回调不同，所以合并成一个函数处理。
  */
static void MB_HandleRead(uint8_t fc, uint16_t len)     //id 功能码 起始地址 寄存器数量 CRC
{
    uint16_t start;                          /* 起始寄存器地址 */
    uint16_t cnt;                            /* 要读几个 */
    uint16_t i;
    uint16_t v;                              /* 读出来的值 */
    uint8_t  r;                              /* 应用层回调的返回值 */

    /* 0x03 / 0x04 请求都固定 8 字节：地址1+功能1+起始2+数量2+CRC2 */
    if (len != 8u)
    {
        MB_SendException(fc, MB_EX_ILLEGAL_VALUE);     /* 帧长不对 → 返回异常码 03 */
        return;
    }
	//s_rx[]是本文件的静态全局数组，此处是接收主机的
    start = (uint16_t)(((uint16_t)s_rx[2] << 8) | (uint16_t)s_rx[3]);   //起始地址两个字节16位
    cnt   = (uint16_t)(((uint16_t)s_rx[4] << 8) | (uint16_t)s_rx[5]);   //寄存器数量两个字节16位

    /* 数量必须是 1~MB_MAX_REG_COUNT，0 个或超上限都算非法   MB_MAX_REG_COUNT是寄存器最大数量*/
    if ((cnt < 1u) || (cnt > MB_MAX_REG_COUNT))
    {
        MB_SendException(fc, MB_EX_ILLEGAL_VALUE);
        return;
    }

    /* 起始地址 + 数量 不能越过 16 位地址空间（防回绕） */
    if (((uint32_t)start + (uint32_t)cnt) > 0x10000u)    //最后一个寄存器地址==起始地址+寄存器数量-1最多0x9999
    {
        MB_SendException(fc, MB_EX_ILLEGAL_ADDRESS);     //寄存器地址不存在
        return;
    }

    s_tx[0] = s_addr;                        /* 从站地址 */
    s_tx[1] = fc;                            /* 功能码原样带回 */
    s_tx[2] = (uint8_t)(cnt * 2u);           /* 数据字节数 = 个数 × 2 */

    for (i = 0; i < cnt; i++)                /* 逐个取寄存器 */
    {
        /* ★ 3 区和 4 区是两张独立的表，按功能码选回调：
             0x04 → MB_AppReadInput   （电压/电流/频率/在线/错误码，只读）
             0x03 → MB_AppReadHolding （设定值/运行/地址/版本/LED）
           两个区各自从 0x0000 开始编号，互不影响 */
        if (fc == MB_FC_READ_INPUT)       //对应读三区，输入寄存器
        {
            r = MB_AppReadInput((uint16_t)(start + i), &v);
        }
        else                              //四区
        {
            r = MB_AppReadHolding((uint16_t)(start + i), &v);
        }

        if (r != MB_OK)
        {
            /* 有一个地址不存在，整帧作废，回异常 02（不能只回一半数据） */
            MB_SendException(fc, MB_EX_ILLEGAL_ADDRESS);
            return;
        }

        s_tx[3u + 2u * i] = (uint8_t)(v >> 8);        /* 高字节在前 */
        s_tx[4u + 2u * i] = (uint8_t)(v & 0x00FFu);   /* 低字节在后 */
    }

    MB_SendFrame(s_tx, (uint16_t)(3u + 2u * cnt));    /* 3 字节头 + 数据 */
}

/**
  * 函    数：处理 0x06（写单个寄存器）
  */
static void MB_HandleWriteSingle(uint8_t fc, uint16_t len)
{
    uint16_t addr;                           //起始地址
    uint16_t val;                            //写的数据
    uint8_t  r;                              //应用层回调的返回值

    if (len != 8u)                           /* 请求固定 8 字节 */
    {
        MB_SendException(fc, MB_EX_ILLEGAL_VALUE);
        return;
    }

    addr = (uint16_t)(((uint16_t)s_rx[2] << 8) | (uint16_t)s_rx[3]);
    val  = (uint16_t)(((uint16_t)s_rx[4] << 8) | (uint16_t)s_rx[5]);

    r = MB_AppWriteHolding(addr, val);       /* 交给应用层：单笔，校验+执行 */
    if (r != MB_OK)
    {
        MB_SendWriteException(fc, r);        /* 02 / 03 由返回值决定 */
        return;
    }

    /* 0x06 的正常应答就是"把请求原样回显"，主站拿它做确认 */
    (void)memcpy(s_tx, s_rx, 6u);
    MB_SendFrame(s_tx, 6u);
}

/**
  * 函    数：处理 0x10（写多个寄存器）
  * 说    明：应答只回"起始地址 + 数量"，不回数据，所以只有 6 字节。
  *
  * 【为什么先解包、再一次性提交】
  *   Modbus 本身没有事务，协议层的责任是"把这一批寄存器当成一个整体
  *   交给应用层"，而不是自己边拆边写。本函数只做三件事：
  *     ① 拆帧并做与业务无关的校验（数量、字节数、帧长、地址回绕）；
  *     ② 把大端字节流解成 uint16_t 数组（影子缓冲，尚未生效）；
  *     ③ 调用一次 MB_AppWriteMultiple，由应用层完成"全量校验 → 逐个执行"。
  *
  *   这样就不会再出现"写第 3 个失败时，第 1 个已经生效"的中间状态：
  *   只要应用层返回非 0，一个寄存器都没动过，主站看到的异常码
  *   和设备的真实状态是严格对应的。
  *
  *   s_vals[] 只有 32 字节（16 × uint16_t），在 20KB RAM 的板子上可忽略；
  *   它同时也是标准做法里的"影子寄存器"——校验针对它，执行也来自它。
  */
static void MB_HandleWriteMultiple(uint8_t fc, uint16_t len)
{
    uint16_t start;
    uint16_t cnt;
    uint8_t  bytes;                          /* 请求里声明的数据字节数 */
    uint16_t i;
    uint16_t vals[MB_MAX_REG_COUNT];         /* 影子缓冲：先解开，后统一提交 */
    uint8_t  r;                              /* 应用层事务接口的返回值 */

    /* 最短 9 字节：地址1+功能1+起始2+数量2+字节数1+CRC2 */
    if (len < 9u)
    {
        MB_SendException(fc, MB_EX_ILLEGAL_VALUE);   //数量不对
        return;
    }

    start = (uint16_t)(((uint16_t)s_rx[2] << 8) | (uint16_t)s_rx[3]);   //起始地址
    cnt   = (uint16_t)(((uint16_t)s_rx[4] << 8) | (uint16_t)s_rx[5]);   //寄存器数量
    bytes = s_rx[6];                                                    //字节数，一个寄存器两个字节

    /* 三重校验：数量在范围内、字节数 = 2×数量、帧长 = 9 + 字节数。
       这三条都只跟帧本身有关，不需要问应用层，所以放在提交之前。 */
    if ((cnt < 1u) || (cnt > MB_MAX_REG_COUNT) ||
        (bytes != (uint8_t)(cnt * 2u)) ||
        (len != (uint16_t)(9u + (uint16_t)bytes)))
    {
        MB_SendException(fc, MB_EX_ILLEGAL_VALUE);
        return;
    }

    if (((uint32_t)start + (uint32_t)cnt) > 0x10000u)    //防止地址回绕
    {
        MB_SendException(fc, MB_EX_ILLEGAL_ADDRESS);
        return;
    }

    /* ① 拆包：主机发的是大端，这里只是换成本机的 uint16_t，
          还没有碰到任何一个真实寄存器 */
    for (i = 0; i < cnt; i++)
    {
        vals[i] = (uint16_t)(((uint16_t)s_rx[7u + 2u * i] << 8) |
                             (uint16_t)s_rx[8u + 2u * i]);
    }

    /* ② 整段提交：应用层内部先校验全部，再执行全部 */
    r = MB_AppWriteMultiple(start, vals, cnt);
    if (r != MB_OK)
    {
        MB_SendWriteException(fc, r);        /* 一个都没写，回 02 或 03 */
        return;
    }

    (void)memcpy(s_tx, s_rx, 6u);            /* 回显地址、功能码、起始、数量 */
    MB_SendFrame(s_tx, 6u);                  //补CRC发出
}

/**
  * 函    数：初始化
  * 参    数：slaveAddr 本机从站地址（APP_DEV_ADDR）
  */
void Modbus_Init(uint8_t slaveAddr)
{
    s_addr   = slaveAddr;                    /* 记下自己的地址 */
    s_frames = 0;                            /* 计数清零 */
    s_errors = 0;                            /* CRC / 长度错误被丢掉的帧数 */
    s_reply  = 1;                            /* 1 = 需要应答，0 = 广播不回 */

    Usart_Flush(USART_485);                  /* 丢掉上电瞬间收到的乱码 */
}

/**
  * 函    数：Modbus 从站轮询（每 2ms 一次）
  * 说    明：顺序不能乱 ——
  *           ① 先推 RS485 的发送状态机（该放 DE 就放）
  *           ② 再看有没有整帧
  *           ③ 地址过滤放在 CRC 之前：不是自己的帧连算都不算，省 CPU
  */
void Modbus_Poll(void)
{
    uint16_t n;                              /* 这一帧的长度 */
    uint16_t crc;                            /* 算出来的 CRC */

    RS485_Poll();                            /* ① 上一帧发完了就释放 DE */

    if (!Usart_IsFrameReady(USART_485))      /* ② 没有整帧，直接返回 */
    {
        return;
    }

    n = Usart_ReadFrame(USART_485, s_rx, (uint16_t)sizeof(s_rx));
    if (n < 4u)                              /* 地址+功能码+CRC 最少 4 字节 */
    {
        s_errors++;                          /* 太短，是噪声或半个帧 */
        return;
    }

    /* ③ 地址过滤：不是自己的、也不是广播，直接丢，不浪费 CPU 算 CRC */
    if ((s_rx[0] != s_addr) && (s_rx[0] != MB_ADDR_BROADCAST))
    {
        return;
    }

    /* ④ 校验：CRC 覆盖除最后两字节以外的全部内容，低字节在前 */
    crc = MB_CRC16(s_rx, (uint16_t)(n - 2u));
    if ((s_rx[n - 2u] != (uint8_t)(crc & 0x00FFu)) ||
        (s_rx[n - 1u] != (uint8_t)(crc >> 8)))
    {
        s_errors++;                          /* CRC 错：协议规定静默丢弃，不回异常 */
        return;
    }

    s_frames++;                              /* 收到一帧合法请求 */

    /* 广播（地址 0）要执行，但绝不能应答 */
    s_reply = (uint8_t)((s_rx[0] == s_addr) ? 1u : 0u);

    /* ★ 广播只对"写"功能码有意义。
       0x03 / 0x04 是"点名要数据"，广播读没有任何语义：
       执行了也没人接收，还白占一次解码时间。协议规范要求从站忽略它，
       这里在分派之前就丢掉，后面的读处理函数不用再判断广播。 */
    if ((s_rx[0] == MB_ADDR_BROADCAST) &&
        ((s_rx[1] == MB_FC_READ_HOLDING) || (s_rx[1] == MB_FC_READ_INPUT)))
    {
        return;
    }

    /* ⑤ 按功能码分派 */
    switch (s_rx[1])
    {
        case MB_FC_READ_HOLDING:             /* 0x03 */
        case MB_FC_READ_INPUT:               /* 0x04 */
            MB_HandleRead(s_rx[1], n);
            break;

        case MB_FC_WRITE_SINGLE:             /* 0x06 */
            MB_HandleWriteSingle(s_rx[1], n);
            break;

        case MB_FC_WRITE_MULTIPLE:           /* 0x10 */
            MB_HandleWriteMultiple(s_rx[1], n);
            break;

        default:                             /* 不支持的功能码 → 异常 01 */
            MB_SendException(s_rx[1], MB_EX_ILLEGAL_FUNCTION);
            break;
    }
}

uint32_t Modbus_GetFrameCount(void)          /* 收到多少帧合法请求 */
{
    return s_frames;
}

uint32_t Modbus_GetErrorCount(void)          /* 多少帧因为长度/CRC 被丢 */
{
    return s_errors;
}
