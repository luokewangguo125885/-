#include "stm32f10x.h"                 
#include "HMI.h"                        
#include "USART.h"                     
#include "Timer.h"                      
#include <string.h>                     //strlen / memcpy / memset / strncpy
#include <stdio.h>                      //sprintf

/* ==========================================================================
 * HMI.c —— 淘晶驰串口屏协议实现
 *
 * 发送链路：
 *   HMI_SetTextObj(HMI_OBJ_CURR, "12.34")
 *      → 拼成 main.t0.txt="12.34" 并入队（此时不碰串口）
 *      → HMI_Flush() 在任务里被调用，队列非空且串口空闲才真正发
 *      → Usart_Send 启动 DMA，函数立即返回
 *
 * 为什么要排队，而不是直接发：
 *   一次刷屏要更新电压/电流/设定值/状态 4 个控件，如果直接发，
 *   第一条刚开始 DMA（约 1.7ms），第二条就会因为"串口忙"被丢掉，
 *   结果屏上只有第一个数在动 —— 这种 bug 看起来像"屏坏了"，其实是被丢了。
 *   排队 + 每拍发一条，4 个控件 40ms 内全部更新完，人眼完全看不出。
 * ========================================================================== */

#define HMI_Q_NUM     12     /* 队列深度：开机清屏 + 刷一次全屏约 9 条，留余量 */

/* 单条指令的缓冲区大小（含结尾 '\0'）。
 * 最长的一条由 HMI_SetTextObj 决定：
 *      "main." (5) + 控件名 (16) + ".txt=\"" (6) + 文本 (20) + "\"" (1) + '\0' (1)
 *      = 49 字节，取 64 留足余量。
 * ★ 队列格和局部缓冲必须用同一个上限：以前队列取 44、局部缓冲取 56，
 *   一旦有人在屏上把控件名或显示文本加长，sprintf 能拼出来，
 *   Queue_Push 却因为 44 装不下而静默丢弃 —— 现象是"这个数永远不刷新"，
 *   而且不报任何错。现在两者都由 HMI_CMD_MAX 决定，编译期就能对齐。 */
#define HMI_CMD_MAX   64     /* 单条指令最大长度（含 '\0'） */
#define HMI_Q_LEN     HMI_CMD_MAX   /* 队列每格的大小，与指令上限保持一致 */

/* 下面的解析代码直接用到 f[5]~f[7] 作为帧尾，等价于"帧长固定 8"。
   一旦有人在 HMI.h 里改了 HMI_FRAME_LEN 却忘了改解析，这里立刻编译报错，
   不会等到上板才发现按键没反应。 */
#if (HMI_FRAME_LEN != 8)
#error "HMI_Poll 按 8 字节帧解析，修改 HMI_FRAME_LEN 时必须同步修改解析代码"
#endif

static char    s_q[HMI_Q_NUM][HMI_Q_LEN];           //指令队列本体：每条一格
static uint8_t s_qlen[HMI_Q_NUM];        /* 每条的实际长度：不能靠 strlen，
                                            因为帧尾是 0xFF，不是字符串结束符 '\0' */
static uint8_t s_head;                   /* 写入位置 */
static uint8_t s_tail;                   /* 读出位置 */
static uint8_t s_cnt;                    /* 当前积压条数 */

static uint8_t s_ev_id;                  /* 最近一次按键的控件 ID */
static uint8_t s_ev_val;                 /* 附加数据：1=按下/启动，0=松开/停止 */
static uint8_t s_ev_flag;                /* 1 = 有未取走的事件 */


/* ---------------- 内部：入队 ---------------- */
static uint8_t Queue_Push(const char *cmd, uint16_t len)     //把一条指令放进队列
{
    uint8_t i;                                    //拷贝用的下标

    if (len + 3 > HMI_Q_LEN) return 1;   /* 指令太长，是代码写错了，不该发生 */

    /* 队列满：丢最旧的一条，保证屏幕上最终显示的是最新值。 */
    if (s_cnt >= HMI_Q_NUM)                       //队列已满
    {
        s_tail = (uint8_t)((s_tail + 1) % HMI_Q_NUM);   //读指针后移，等于丢掉最旧那条
        s_cnt--;                                  //条数减 1
    }

    for (i = 0; i < len; i++) s_q[s_head][i] = cmd[i];       //写指令

    /* 淘晶驰的帧尾：三个 0xFF， */
    s_q[s_head][len + 0] = (char)0xFF;            
    s_q[s_head][len + 1] = (char)0xFF;            
    s_q[s_head][len + 2] = (char)0xFF;          

    s_qlen[s_head] = (uint8_t)(len + 3);          //记下实际长度（含帧尾）

    s_head = (uint8_t)((s_head + 1) % HMI_Q_NUM); //写指针后移，循环使用
    s_cnt++;                                      //条数加 1

    return 0;                                     //0 = 入队成功
}

/* ==========================================================================
 * 初始化
 * ========================================================================== */
void HMI_Init(void)                               //屏协议层初始化
{
    s_head = s_tail = s_cnt = 0;     //写入位置读出位置堆积条数清零
    s_ev_flag = 0;                                //清按键事件标志

    Usart_Init(USART_HMI, 115200);       /* 任务书要求：屏与主板 115200 */

    {
        uint8_t sync[9];                          //9 个 0xFF
        memset(sync, 0xFF, sizeof(sync));         //全部填 0xFF变成1111 1111
        (void)Usart_Send(USART_HMI, sync, (uint16_t)sizeof(sync));   //直接经 DMA 发出去
    }
}

/* ==========================================================================
 * 按控件名发送
 * ========================================================================== */
uint8_t HMI_SetTextObj(const char *obj, const char *txt)   //按控件名设置文本
{
    char cmd[HMI_CMD_MAX];              /* 与队列格同上限，拼出来一定装得下 */

    if (obj == 0) return 1;             /* 没给控件名 */
    if (txt == 0) txt = "";             /* 允许传 0，当作"清空这个控件" */

    /* 拼成 main.t1.txt="3.30"
       %s      → 页面前缀（HMI_PAGE_MAIN）
       %s      → 控件名
       \"      → 字符串里的双引号（C 语言里必须转义）
       %.20s   → 最多写 20 个字符，防止调用方传超长串把 cmd[] 冲掉*/

    sprintf(cmd, "%s.%.16s.txt=\"%.20s\"", HMI_PAGE_MAIN, obj, txt);   

    return Queue_Push(cmd, (uint16_t)strlen(cmd));   /* 入队，自动补 FF FF FF 帧尾 */
}

/* ==========================================================================
 * 波形（曲线控件）
 *
 * 指令格式：add <控件名>.id,<通道>,<数值>
 *   例：add s0.id,0,128  →  往 s0 的通道 0 加一个点，高度 128（约中间）
 *   ★ 必须写成 s0.id：屏的串口解析器只认"数字 id"，直接写控件名
 *     s0 会被静默丢弃（不报错、不画线），详见 HMI_AddWave 里的说明。
 *
 * 【为什么只发一个点，而不是整条曲线】
 *   曲线控件内部有一条环形缓冲，新点从右边进来，旧点自动往左移一格。
 *   所以 MCU 只需要"每 100ms 补一个点"，屏自己就画出历史趋势。
 *   如果每帧都重画整条线，115200 的带宽根本不够，而且会和文本刷新抢时间片。
 * ========================================================================== */
uint8_t HMI_AddWave(const char *obj, uint8_t ch, uint8_t val)   //给曲线补一个点
{
    char cmd[HMI_CMD_MAX];              /* "add " + 16 字符控件名 + ".id,0,255" 也装得下 */

    if (obj == 0) return 1;                       //控件名为空，报错

    sprintf(cmd, "add %.16s.id,%u,%u", obj, (unsigned)ch, (unsigned)val);   //拼 add 指令

    return Queue_Push(cmd, (uint16_t)strlen(cmd));   //入队
}

uint8_t HMI_ClearWave(const char *obj, uint8_t ch)   //清空某条曲线
{
    char cmd[HMI_CMD_MAX];                        //拼好的指令

    if (obj == 0) return 1;                       //控件名为空，报错

    /* cle 是 clear 的缩写：清空指定通道的全部历史点。
       和 add 一样，控件要用 <名>.id 引用，理由见 HMI_AddWave */
    sprintf(cmd, "cle %.16s.id,%u", obj, (unsigned)ch);   //拼 cle 指令

    return Queue_Push(cmd, (uint16_t)strlen(cmd));   //入队
}

/* ==========================================================================
 * 接收：解析按键帧
 * ========================================================================== */
void HMI_Poll(void)                               //取一帧并解析
{
    uint8_t  f[16];                               //暂存这一帧
    uint16_t n;                                   //实际长度
    uint8_t  id;                                  //控件 ID
    uint8_t  val;                                 //数据字节

    n = Usart_ReadFrame(USART_HMI, f, (uint16_t)sizeof(f));   //取一帧（没有就返回 0）
    if (n == 0) return;                       /* 这一拍没有新数据 */

    /* ★ 长度必须是 8 的整数倍，不能只判"小于 8"。
       只判下限的话，一帧 12 字节的干扰数据只要头两字节碰巧是 5A A5、
       尾三字节碰巧是 FF FF FF，就会被当成合法按键帧 ——
       因为帧尾检查只看最后三个字节。
       而要求"整数倍"还能兼容一种真实情况：两次按键间隔太短时，
       两个 8 字节帧会被 IDLE 合成一次读上来（16 字节），
       这时解析第一帧即可，第二帧本来也是重复事件。 */
    if ((n < HMI_FRAME_LEN) || ((n % HMI_FRAME_LEN) != 0u)) return;   /* 长度不对 */

    /* 帧头不对：可能是屏上电时吐出的乱码，或串口线受干扰，直接丢 */
    if (f[0] != HMI_H1 || f[1] != HMI_H2) return;   //帧头必须是 5A A5

    /* 帧尾必须是三个 FF。IDLE 断帧只保证"这一串字节传完了"，
       不保证内容对，所以帧尾和校验都要查。
       ★ 固定检查第 1 帧的 f[5..7]，而不是 f[n-3..n-1]：
         后者在 n == 16 时检查的是第二帧的尾巴，和前面的 f[2]/f[3] 不是同一帧，
         逻辑上就串了。 */
    if (f[5] != 0xFF || f[6] != 0xFF || f[7] != 0xFF) return;   //帧尾不对就丢

    id  = f[2];                                   //第 3 字节：哪个控件
    val = f[3];                                   //第 4 字节：什么值

    /* 校验 = 控件 ID 异或 数据。屏那边是手算好的常量，
       这里算一遍能挡掉绝大多数干扰导致的误触发 */
    if (f[4] != (uint8_t)(id ^ val)) return;      //校验不过就丢

    s_ev_id   = id;                               //记下这次按键的控件 ID
    s_ev_val  = val;                              //记下数据字节
    s_ev_flag = 1;                                //置"有事件"标志，等上层来取
}

uint8_t HMI_GetEvent(uint8_t *id, uint8_t *val)   //取出按键事件
{
    if (!s_ev_flag) return 0;                     //没有事件

    s_ev_flag = 0;                 /* 取走即清，避免同一次按键被反复处理 */

    if (id)  *id  = s_ev_id;                      //把控件 ID 交给调用方
    if (val) *val = s_ev_val;                     //把数据字节交给调用方

    return 1;                                     //1 = 取到了一个事件
}

/* ==========================================================================
 * 调度：把队列里的一条指令发出去
 *
 *   这里是全工程唯一的下行出口，所有指令（刷屏、波形、诊断信息）都必须
 *   经过本函数才能上串口。没有门控、没有页面判断：指令都带 main. 前缀，
 *   屏停在哪一页都只写主页控件，登录页永远收不到东西。
 *
 *   队列只在"串口忙"时短暂停留，不会积压：每 10ms 一定发掉一条。
 * ========================================================================== */
void HMI_Flush(void)                              //每 10ms 调一次，发一条
{
    if (s_cnt == 0) return;                       //队列空，没什么可发

    /* 串口还在发上一条就等下一拍。
       屏是 115200，一条 20 字节的指令约 1.7ms，10ms 一拍足够发完 */
    if (Usart_IsTxBusy(USART_HMI)) return;        //上一帧没发完，等下一拍

    {
        uint8_t r = Usart_Send(USART_HMI, (const uint8_t *)s_q[s_tail], s_qlen[s_tail]);   //发队头那条

        /* r == 0：已启动 DMA，正常出队
           r == 2：串口正忙，下一拍重试（不出队）
           r == 1：参数错误（长度超 USART_TX_MAX 或指针为空）。
                   这种指令永远发不出去，必须扔掉，
                   否则队列会永久卡在这一条上，后面全部堵死。 */
        if (r == 0 || r == 1)                     //启动成功，或是永远发不出去的坏指令
        {
            s_tail = (uint8_t)((s_tail + 1) % HMI_Q_NUM);   //出队，读指针后移
            s_cnt--;                              //条数减 1
        }
    }
}
