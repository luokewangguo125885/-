#include "stm32f10x.h"                 
#include "HMI.h"                       
#include "AD.h"                        
#include "INA219.h"                    
#include "Key.h"                      
#include "LED.h"           
#include "Timer.h"         
#include "APP_Task.h"                  
#include "Modbus.h"        
#include "USART.h"                      /* Usart_GetOverflow：串口溢出计数（诊断用） */
#include <stdio.h>                     //sprintf

/* ==========================================================================
 * APP_Task.c —— 应用层任务
 *
 * 这里只做三件事：把传感器数据采回来、把按键事件翻译成设定值、把结果送到屏上。
 * 不初始化任何外设（那是 main 的活），也不包含主循环（那是调度器的活）。
 *
 * 
 *   本层只负责"什么时候调它"，不碰 GPIO 寄存器。 */

/* ---------------- 采样结果（对外只读，通过 App_GetXxx 访问） ---------------- */

static uint16_t s_voltage_mv = 0;       /* 电压，单位 mV。3300 表示 3.300V */
static int16_t  s_current_ma = 0;       /* 电流，单位 0.1mA。1234 表示 123.4mA */

/* 设定值与运行状态：屏上的按钮改的就是这两个 */

static uint16_t s_setpoint_mv = APP_SET_DEFAULT_MV;   /* 默认 1.20V， */
static uint8_t  s_running     = 0;                    /* 0 = 停止，1 = 运行 */

/* INA219 降频计数器：软件 I2C 读一次约 0.3ms，没必要每 10ms 都读 */

static uint8_t  s_ina_div    = 0;       //数到 5 才读一次电流（50ms）

/* ---------------- ADC 换算常量 ---------------- */

#define ADC_VREF_MV       3300u         /* 参考电压 3.3V，写成 mV 方便整数运算 */
#define ADC_FULL_SCALE    4096u         /* 12 位 ADC 的码总数 = 2^12 */

/* ---------------- 编译期自检：参数不能自相矛盾 ----------------
 * 这几个宏分布在 APP_Task.h 里，改错一个不会报错、只会让行为变得莫名其妙，
 * 所以在编译阶段就把明显不合理的组合挡下来。 */
#if (APP_SET_MAX_MV > 3300)
#error "设定值上限超过 ADC 满量程 3300mV，写进去也永远达不到"
#endif

#if (APP_SET_MIN_MV > APP_SET_MAX_MV)
#error "设定值下限大于上限"
#endif

#if (APP_SET_STEP_MV == 0)
#error "设定值步进为 0，按 +/- 不会有任何反应"
#endif

/* ---------------- 刷屏死区（防止"值抖一点点就狂发"）*/
 
#define DISP_DV_MV        20u           /* 电压变化 ≥ 20mV（0.02V）才刷新 */
#define DISP_DI_MA10      5             /* 电流变化 ≥ 0.5mA 才刷新 */

#define DISP_UNIT_EN      1              //1=显示时带单位，0=只显示数字

/* ---------------- 屏的冷启动窗口 ----------------
 *
 * 所以前 2.5 秒不做死区判断，每 100ms 重发一次：
 *   · 屏一启动完成，立刻就能收到并显示；
 *   · MCU 单独复位（屏已经开着）时，第一帧 100ms 就上屏，不用白等。
 * 2.5 秒后恢复正常的死区判断，不再多发一个字节。 */
 
#define DISP_BOOT_MS      2500u          //上电后 2.5s 内强制重发，绕过屏的冷启动

/* 开机横幅（从站地址）的补发时刻。
 * main 里那条是上电 0ms 发的，冷启动时屏还没起来，必定丢；
 * 这里等 3 秒、屏彻底稳定后补一次，保证 "0x02" 一定看得见。
 * 错误码不在这里补：它由 Task_Display 的"错误码变化"逻辑负责，
 * 在 2.5 秒的冷启动窗口内每拍都发，比这里更早、也更准。 */
 
#define DISP_BANNER_MS    3000u          //3s 后补发地址和错误码

/* 下面四个函数在任务表里被引用，先声明 */

static void Task_Key(void);              //按键任务
static void Task_Sample(void);           //采样任务
static void Task_Display(void);          //刷屏任务
static void Task_Wave(void);             //波形任务
static void Task_Modbus(void);           //Modbus 从站任务


static Task_t s_task[] =
{
    /* period   last    功能   */
    {   10,      0,     Task_Key     },     /* 每 10ms：按键 + 队列发送，响应要快 */
    {   10,      0,     Task_Sample  },     /* 每 10ms：采样 + 换算 */
    {  100,      0,     Task_Display },     /* 每 100ms：刷屏（值不变就不发） */
    {  100,      0,     Task_Wave    },     /* 每 100ms：给波形补一个点，即 10Hz */
    {    2,      0,     Task_Modbus  },     /* 每 2ms：Modbus 收帧/回帧 + RS485 方向控制 */
};

#define TASK_NUM   ((uint8_t)(sizeof(s_task) / sizeof(s_task[0])))         //任务个数由编译器算，现在是5个

/* ---------------- 对外接口 ---------------- */

Task_t *Task_Table(void)                  //返回任务表首地址
{
    return s_task;                        //main 拿它去遍历
}

uint8_t Task_Count(void)                  //返回任务个数
{
    return TASK_NUM;                     
}

/**
  * 函    数：按函数指针在任务表里找一项
  * 参    数：fn 任务函数
  * 返 回 值：找到返回表项指针，没找到返回 0
  * 说    明：★ 不靠数组下标定位任务。
  *           以前写的是 s_task[2].last_ms = 0，只要有人往表里插一行，
  *           下标就整体错位，而且编译不会报错 —— 现象是"按了键屏不刷新"，
  *           查起来完全没有线索。改成按函数指针找，插多少行都不会错。
  */
static Task_t *Task_Find(TaskFn fn)
{
    uint8_t i;

    for (i = 0; i < TASK_NUM; i++)
    {
        if (s_task[i].fn == fn)           //函数指针相同就是同一个任务
        {
            return &s_task[i];
        }
    }

    return 0;                             //表里没有这个任务
}

/**
  * 函    数：让某个任务"下一拍立刻执行"
  * 参    数：fn 任务函数
  * 说    明：把 last_ms 设成 now - period，下一轮遍历时
  *           now - last_ms 正好等于 period，条件成立，立即到期。
  *
  *           ★ 为什么不用 last_ms = 0：
  *             开机后的前 100ms 里 now < period，条件不成立，
  *             这时候按键不会立刻刷屏；32 位计数回绕到 0 附近时同理。
  *             用 now - period 在任何一个时刻都成立，不依赖 now 的大小。
  */
static void Task_Trigger(TaskFn fn)
{
    Task_t *t = Task_Find(fn);

    if (t != 0)
    {
        t->last_ms = (uint32_t)(Timer_GetTick() - (uint32_t)t->period_ms);
    }
}

uint8_t App_IsSensorOk(void)              //读传感器在线状态,1为在线
{
    
    return INA219_IsPresent();           
}

/* ==========================================================================
 * 设定值与运行状态：全工程唯一的写入口
 *
 * 一、为什么要收口
 *   改 s_setpoint_mv 的地方有三处：板载按键、串口屏 +/−、Modbus 写寄存器。
 *   如果三处各写一遍边界判断，早晚会出现"这里限 3300、那里限 4096"，
 *   表现是屏上最多调到 3.3V、Modbus 却能写进 4.0V —— 同一台设备两套量程。
 *   所以边界只在下面写一次，三个入口全部走这几个函数。
 *
 * 二、为什么 Set 返回"接受/拒绝"，而 Step 自动钳位
 *   Modbus 写超量程必须回异常码 03，不能悄悄改成 3300 —— 主站会以为写成功了。
 *   而按键一直按着 "＋"，用户期望的是"停在上限"，不是报错。
 *   两种语义不同，所以拆成两个函数，各自符合调用方的预期。
 * ========================================================================== */

#define APP_SET_ACCEPT   0u    /* 值在量程内，已写入 */
#define APP_SET_REJECT   1u    /* 超出 0 ~ APP_SET_MAX_MV，未写入 */

/**
  * 函    数：设置设定值（越界拒绝）
  * 参    数：mv 目标值，单位 mV
  * 返 回 值：APP_SET_ACCEPT 已写入；APP_SET_REJECT 超量程，一个字节都没改
  * 说    明：下限是 0，uint16_t 不可能小于 0，所以只需判上限
  */
static uint8_t App_SetSetpoint(uint16_t mv)
{
    if (mv > (uint16_t)APP_SET_MAX_MV)    //超过 3.3V 量程
    {
        return APP_SET_REJECT;            //拒绝，保持原值
    }

    s_setpoint_mv = mv;
    return APP_SET_ACCEPT;
}

/**
  * 函    数：设定值加/减一档（到头停住）
  * 参    数：delta 增量，可正可负，单位 mV
  * 说    明：中间用 int32_t 计算，避免 uint16_t 相减回绕成 6 万多
  */
static void App_StepSetpoint(int16_t delta)
{
    int32_t v = (int32_t)s_setpoint_mv + (int32_t)delta;

    if (v > (int32_t)APP_SET_MAX_MV)          v = (int32_t)APP_SET_MAX_MV;
    else if (v < (int32_t)APP_SET_MIN_MV)     v = (int32_t)APP_SET_MIN_MV;

    s_setpoint_mv = (uint16_t)v;
}

/**
  * 函    数：设置运行状态
  * 参    数：on 非 0 = 运行，0 = 停止
  * 说    明：统一在这里把任意非 0 值收敛成 1，
  *           避免 s_running 里出现 7 这种"看起来像运行、判断又不等 1"的脏值
  */
static void App_SetRunning(uint8_t on)
{
    s_running = (uint8_t)(on ? 1u : 0u);
}

/**
  * 函    数：翻转运行状态（板载按键用）
  */
static void App_ToggleRunning(void)
{
    s_running = (uint8_t)(s_running ? 0u : 1u);
}

/* ==========================================================================
 * Modbus 寄存器回调（协议层要读写寄存器时调这三个函数）
 *
 * ★ 为什么放在应用层，而不是放在 Modbus.c：
 *   Modbus.c 是"通用协议"，它不知道电压、电流这些业务概念，
 *   换一个项目（比如做温湿度采集）只改这三个函数，协议层一个字不用动。
 *   这就是 FreeModbus 用 eMBRegInputCB / eMBRegHoldingCB 两个回调
 *   把业务剥离出去的原因。
 *
 * ★ 为什么"读"要分成两个函数：
 *   3 区（输入寄存器）放现场采集量，只读，功能码 0x04；
 *   4 区（保持寄存器）放参数与设备信息，可读可写，功能码 0x03。
 *   两个区各自从 0x0000 编号，所以同一个地址在两边的含义不同：
 *       0x04 读 0x0000 = 电压；0x03 读 0x0000 = 设定值。
 *   这正是协议里"输入寄存器"和"保持寄存器"的本意，答辩可以直接照这句讲。
 * ========================================================================== */

/**
  * 函    数：读 3 区输入寄存器（0x04，只读）
  * 参    数：addr 寄存器地址，val 读出值放这里
  * 返 回 值：MB_OK = 成功，MB_ERR_ADDRESS = 地址不存在（协议层回异常码 02）
  * 说    明：这里全是"采集结果"，写不进来 —— 写操作只有 0x06/0x10 能发起，
  *           而它们查的是 4 区那张表，物理上到不了这里。
  */
uint8_t MB_AppReadInput(uint16_t addr, uint16_t *val)      //协议层来读输入寄存器
{
    if (val == 0) return MB_ERR_ADDRESS;                   //指针为空，容错

    switch (addr)
    {
        case MB_IREG_VOLTAGE:                              //30001 电压 3*10000+1
            *val = s_voltage_mv;                           //单位 mV
            return MB_OK;

        case MB_IREG_CURRENT:                              //30002 电流 3*10000+2
            *val = (uint16_t)s_current_ma;   /* int16 直接转 uint16 就是补码形式，真实电流12.3mA，s_current_ma=123
                                                上位机按有符号解析即可 */
            return MB_OK;

        case MB_IREG_SENSOR:                               //30003 传感器在线
            *val = (uint16_t)INA219_IsPresent();           //0=掉线 1=在线
            return MB_OK;

        case MB_IREG_ERRCODE:                              //30004 INA219 错误码
            *val = (uint16_t)INA219_GetLastError();        //和屏上 t5 同源
            return MB_OK;

        default:                                           //3 区地址越界
            return MB_ERR_ADDRESS;                         //协议层回异常码 02
    }
}

/**
  * 函    数：读 4 区保持寄存器（0x03，只读）
  * 参    数：addr 寄存器地址，val 读出值放这里
  * 返 回 值：MB_OK = 成功，MB_ERR_ADDRESS = 地址不存在（协议层回异常码 02）
  */
uint8_t MB_AppReadHolding(uint16_t addr, uint16_t *val)    //协议层来读保持寄存器
{
    if (val == 0) return MB_ERR_ADDRESS;                  //指针为空，容错

    switch (addr)
    {
        case MB_REG_SETPOINT:                             //40001 设定值
            *val = s_setpoint_mv;                         //单位 mV
            return MB_OK;

        case MB_REG_LED:                                  //40002 LED 状态
            *val = (uint16_t)LED_IsOn();                  //0=灭 1=亮
            return MB_OK;

        case MB_REG_SLAVE_ADDR:                           //40003 从站地址
            *val = (uint16_t)APP_DEV_ADDR;                //让上位机读到"几号机"
            return MB_OK;

        case MB_REG_VERSION:                              //40004 固件版本
            *val = 0x0100u;                               /* V1.00，高字节主版本、低字节次版本 */
            return MB_OK;

        default:                                          //4 区地址越界
            return MB_ERR_ADDRESS;                        //协议层回异常码 02
    }
}

/* ==========================================================================
 * 4 区写操作：校验与执行分开
 *
 * ★ 为什么拆成"Check / Apply"两个函数，而不是一个函数里边判边写：
 *
 *   0x06 只有一笔，边判边写没问题；但 0x10 一次要写 N 个，如果也是边判边写，
 *   就会出现"第 1 个写成功、第 3 个发现越界、回异常码"的局面 ——
 *   主站认为整段失败，设备其实已经改了两个寄存器。现场表现是
 *   "上位机报写入失败，屏上的设定值却变了"，非常难解释。
 *
 *   拆开以后：
 *     Check 是纯函数，只读不写，不可能留下痕迹；
 *     Apply 进来时地址和值都已保证合法，只负责执行、不返回错误。
 *   协议层先用 Check 把 N 个全过一遍，全通过才调用 Apply，
 *   于是"要么全成、要么全不成"这个语义就成立了。
 *
 * ★ 契约（以后改代码必须守住）：
 *   所有写操作只能出现在 MB_AppApplyHolding 里；
 *   MB_AppCheckHolding 里一个赋值、一次点灯都不许有。
 *   一旦有人在 Check 里顺手写了 LED_Set()，预校验就变成预执行，
 *   事务性立刻失效 —— 而且它在"全部合法"的成功路径上看起来完全正常。
 * ========================================================================== */

/**
  * 函    数：校验一个 4 区寄存器是否可写（纯函数，无副作用）
  * 参    数：addr 寄存器地址，val 要写入的值
  * 返 回 值：MB_OK 可写；MB_ERR_VALUE 值超范围；MB_ERR_ADDRESS 地址不存在或只读
  * 说    明：只开放两个可写寄存器 —— 设定值、LED。
  *           从站地址、固件版本是只读的，按 Modbus 惯例返回 MB_ERR_ADDRESS
  *           （协议层回异常码 02），而不是"默默忽略"——
  *           默默忽略会让上位机以为写成功了，排查起来更痛苦。
  */
uint8_t MB_AppCheckHolding(uint16_t addr, uint16_t val)   //0x10 第一遍：只判不写
{
    switch (addr)
    {
        case MB_REG_SETPOINT:                             //40001 设定值
            if (val > (uint16_t)APP_SET_MAX_MV)           //超过 3.3V 量程
            {
                return MB_ERR_VALUE;                      //→ 异常码 03
            }
            return MB_OK;

        case MB_REG_LED:                                  //40002 LED，只认 0/1
            if (val > 1u)
            {
                return MB_ERR_VALUE;                      //→ 异常码 03
            }
            return MB_OK;

        default:                                          //只读寄存器或地址越界
            return MB_ERR_ADDRESS;                        //→ 异常码 02
    }
}

/**
  * 函    数：执行一个 4 区寄存器的写入（进来前已保证合法）
  * 参    数：addr 寄存器地址，val 要写入的值
  * 说    明：不返回错误 —— 走到这里说明 Check 已经放行了。
 *           两个可写寄存器都是幂等的纯 RAM 赋值（LED 是"写即生效"的执行器），
 *           连续执行几次的结果和执行一次相同，所以提交阶段不需要回滚。
  */
void MB_AppApplyHolding(uint16_t addr, uint16_t val)      //0x10 第二遍：只写不判
{
    switch (addr)
    {
        case MB_REG_SETPOINT:                             //40001 设定值
            (void)App_SetSetpoint(val);                   //合法性已由 Check 保证
            break;

        case MB_REG_LED:                                  //40002 LED
            /* 1 = 亮，0 = 灭。和屏上两个按钮走同一个函数，
               所以"谁改的"不影响状态一致性 */
            LED_Set((uint8_t)val);
            break;

        default:                                          //理论上进不来，防御性返回
            break;
    }

    /* 上位机改完，让刷屏任务下一拍立刻执行，屏上马上能看到变化。
       ★ 和按键那条路径保持一致：设定值的四个入口（板载按键 / 串口屏 / 0x06 / 0x10）
         改的都是同一份 s_setpoint_mv；LED 也只有一个出口 LED_Set，
         不存在"两边不同步"的问题。
         运行状态不再开放 Modbus 写入口，只剩板载按键和屏按钮两条路，
         因为本机没有真正的启停执行机构，写了也看不出效果 */
    Task_Trigger(Task_Display);
}

/**
  * 函    数：写 4 区保持寄存器（0x06，单笔）
  * 参    数：addr 寄存器地址，val 要写入的值
  * 返 回 值：MB_OK 成功；MB_ERR_ADDRESS 地址不存在或只读；MB_ERR_VALUE 值超范围
  * 说    明：单笔写不存在"写一半"的可能，所以就是 Check + Apply 的简单组合。
  *           校验规则只有 MB_AppCheckHolding 一份，0x06 和 0x10 共用，
  *           不会出现"改了一处、忘了另一处"。
  */
uint8_t MB_AppWriteHolding(uint16_t addr, uint16_t val)   //0x06：单笔写
{
    uint8_t r = MB_AppCheckHolding(addr, val);            //先判

    if (r == MB_OK)
    {
        MB_AppApplyHolding(addr, val);                    //再写
    }

    return r;                                             //把"能不能写"如实报给协议层
}

/**
  * 函    数：写多个 4 区寄存器（0x10，事务）
  * 参    数：start 起始地址，vals 值数组，cnt 个数
  * 返 回 值：MB_OK 全部写入；MB_ERR_VALUE / MB_ERR_ADDRESS 一个都没写
  * 说    明：两遍扫描 —— 第一遍只校验，第二遍才执行。
  *
  * 【为什么第一遍用 vals[] 而不是直接读 s_rx[]】
  *   应用层不该知道报文长什么样。协议层把大端字节流解开成 uint16_t 数组，
  *   应用层只管"这一串值合不合法"，两边职责清楚，也方便单独测试。
  *
  * 【提交阶段是原子的吗】
  *   不是严格原子的：它仍然是连续 N 次赋值，中间可以被中断打断。
  *   但本工程是前后台结构，Modbus_Poll 和所有任务都在主循环里串行执行，
  *   没有任何中断会去写这几个寄存器，所以外部观察不到中间状态，
  *   对主站而言等价于"一次性完成"。
  *   ★ 以后若移植到 RTOS，或把这几个变量改成在中断里写，
  *     这里就必须加临界区（关中断或互斥量），否则事务性不再成立。
  */
uint8_t MB_AppWriteMultiple(uint16_t start, const uint16_t *vals, uint16_t cnt)
{
    uint16_t i;
    uint8_t  r;

    if ((vals == 0) || (cnt == 0u))                       //防御：参数不可能为空
    {
        return MB_ERR_VALUE;
    }

    /* ① 全量校验：任何一个不合法就立刻返回，此时一个寄存器都没动 */
    for (i = 0; i < cnt; i++)
    {
        r = MB_AppCheckHolding((uint16_t)(start + i), vals[i]);
        if (r != MB_OK)
        {
            return r;
        }
    }

    /* ② 全部提交：到这里已经保证每个地址、每个值都合法 */
    for (i = 0; i < cnt; i++)
    {
        MB_AppApplyHolding((uint16_t)(start + i), vals[i]);
    }

    return MB_OK;
}

/* ==========================================================================
 * 任务函数
 * ========================================================================== */

/**
  * 函    数：按键任务（每 10ms 一次）
  * 说    明：两件事 —— 把队列里的显示指令送出去、把屏发来的按键帧解析掉。
  *           两件事都不等待：串口忙就跳过，下一拍再来。
  */
static void Task_Key(void)                        //10ms 任务：发队列 + 收按键
{
    uint8_t id;                                   //按键事件：控件 ID
    uint8_t val;                                  //按键事件：数据字节
    uint8_t k;                                    //板载按键键值

    HMI_Flush();        /* 队列里积压的显示指令，发一条 */
    HMI_Poll();         /* 收屏发来的按键帧 */

    /* ---------------- ① 板载按键（可选件，没接也不影响） ----------------
       和屏上的按钮走同一套业务逻辑：按一下 PB5 就等于点了屏上的"启动/停止"。
       没有外接按键时，PB5/PB1 靠内部上拉保持高电平，Key_Scan 永远返回 0 */
	
    k = Key_Scan();                               //扫一次板载按键

    if (k == KEY_RUN)                       /* PB5：启动 / 停止 */
    {
        App_ToggleRunning();                /* 翻转运行状态 */
    }
    else if (k == KEY_RESET)                /* PB1：设定值回到默认 */
    {
        (void)App_SetSetpoint(APP_SET_DEFAULT_MV);   //设定值恢复 1.20V
    }

    /* ---------------- ② 屏上发来的按键帧 ---------------- */
    if (!HMI_GetEvent(&id, &val))           /* 没有屏按键，这一拍结束 */
    {
        /* 但板载按键可能刚改过状态，也要立刻刷一次屏，手感才跟手 */
        if (k != KEY_NONE) Task_Trigger(Task_Display);   //把刷屏任务提前到下一拍
        return;                                   //本拍结束
    }

    switch (id)                                   //按控件 ID 分派
    {
        case HMI_KEY_ADD:                         //屏上"+"按钮0x21
            /* 加一档，到头自动停在上限（App_StepSetpoint 内部钳位） */
            App_StepSetpoint((int16_t)APP_SET_STEP_MV);
            break;

        case HMI_KEY_SUB:                         //屏上"−"按钮0x22
            /* 减一档，到头自动停在下限 */
            App_StepSetpoint((int16_t)(-(int16_t)APP_SET_STEP_MV));
            break;

        case HMI_KEY_RUN:                         //屏上"启动/停止"按钮0x23
            /* 数据字节 1 = 启动，0 = 停止。
               屏上按钮做成"双态按钮"，按一次它自己会翻转 val */
            App_SetRunning((uint8_t)(val != 0));  //按数据字节决定运行还是停止
            break;

        case HMI_KEY_LED_ON:                      //屏上"LED_ON"按钮0x24
            /* 所见即所得：点 LED_ON 就点亮。
               改之前这里是反的（点 ON 反而灭），因为当初按"按键翻转"的思路
               接的；现在两个按钮各自负责一个确定状态，不再有翻转逻辑，
               连点两次也不会变回来 —— 这符合按钮上印的字 */
            LED_Set(1);                           //灯亮
            break;

        case HMI_KEY_LED_OFF:                     //屏上"LED_OFF"按钮0x25
            LED_Set(0);                           //灯灭
            break;

        default:
            /* 未知控件：直接忽略，不要复位或报错 —— 屏上多画一个按钮不该影响运行 */
            break;
    }

    /* 按键后不等 100ms 的刷屏周期，立刻把新值推上去，手感才跟手。
       把该任务的时间戳回拨一个周期，下一次遍历它必然到期 */
    Task_Trigger(Task_Display);                   //让刷屏任务下一拍立刻执行
}

/**
  * 函    数：Modbus 从站任务（每 2ms 一次）
  * 说    明：只有一行 Modbus_Poll()，真正的事都在协议层里做完了。
  *
  * 【周期为什么取 2ms】
  *   这个任务里其实有两件事要靠"被调用的频率"来保证：
  *     ① 收到请求后尽快回帧。主机响应超时一般 100ms 以上，2ms 绰绰有余。
  *     ② 回帧发完后尽快把 DE 拉低（RS485_Poll）。
  *        这一条才是关键：Modbus 规定两帧之间至少隔 3.5 个字符时间，
  *        9600 波特率下约 4ms。如果 DE 释放得比这还慢，
  *        主机紧接着发来的下一个请求，第一个字节就会被我们的驱动器顶掉，
  *        表现为"偶尔丢一帧，重发就好"——这种毛病最难查。
  *        取 2ms 就稳稳落在 4ms 以内。
  *
  * 【为什么不做成 10ms 和其它任务一起】
  *   10ms > 4ms，正好踩在上面那个坑里。通信任务的周期要按协议的时间约束算，
  *   不能按"看起来差不多"拍脑袋。
  */
static void Task_Modbus(void)                     //2ms 任务：Modbus 收帧 / 回帧
{
    Modbus_Poll();                                //协议层轮询（内部已含 RS485_Poll）
}

/**
  * 函    数：采样任务（每 10ms 一次）
  * 说    明：只做"取数 + 换算"，不显示、不碰串口，保证执行时间短。
  *           任务函数有一条铁律：单次执行必须远小于自己的周期，
  *           否则会把后面的任务全部拖慢。
  */
static void Task_Sample(void)                     //10ms 任务：采样与换算
{
    uint16_t adc;                                 //ADC 平均值

    /* AD_GetAverage 返回最近 16 次转换的平均值（0~4095），已经滤掉了大部分噪声 */
    adc = AD_GetAverage(0);                       //读 PA0 的 16 点平均

    /* 换算公式：电压(mV) = adc × 3300 / 4096
       先把 adc 强制转成 uint32_t 再乘，否则 uint16_t × 3300 会溢出
       （4095 × 3300 = 13,513,500，远超 16 位上限 65535） */
	
    s_voltage_mv = (uint16_t)(((uint32_t)adc * ADC_VREF_MV) / ADC_FULL_SCALE);   //换算成 mV

    /* 数 5 次（5 × 10ms = 50ms）读一次电流，既够快又省时间片 */
    if (++s_ina_div >= 5)                         //每 50ms 才读一次电流
    {
        s_ina_div = 0;                            //分频计数清零

        /* 直接调，掉线处理全在驱动内部：
           读失败 → 自己标记掉线并返回 0；同时按固定间隔尝试重连，
           连上之后下一次调用就能读到真实值，这里一个字都不用改。
           ★ 千万不要在这外面加 if (初始化成功) 之类的判断：
             那样开机没插好就会永远进不来，等于把"自动恢复"的路堵死。 */
        s_current_ma = INA219_GetCurrent_mA10();  //读电流（0.1mA）
    }
}

/**
  * 函    数：刷屏任务（每 100ms 一次）
  * 说    明：值没变就一条指令都不发（冷启动前 2.5 秒除外，见 DISP_BOOT_MS）。
  *           屏是 115200，一条指令约 1.7ms，看着不多；
  *           但"每 100ms 无脑全刷 4 个控件"会白白占掉串口带宽和 CPU，
  *           而画面上根本没有变化 —— 那就是白干活。
  */
static void Task_Display(void)                    //100ms 任务：刷屏
{
    
    static uint16_t last_v    = 0xFFFFu;          //屏幕上当前的电压
    static int16_t  last_i    = 0x7FFF;           //屏幕上当前的电流
    static uint16_t last_set  = 0xFFFFu;          //屏幕上当前的设定值
    static uint8_t  last_run  = 0xFFu;            //屏幕上当前的状态字
    static uint8_t  last_ok   = 0xFFu;            //上一次的传感器在线标志
    static uint8_t  last_err  = 0xFFu;            //屏幕上当前的错误码，0xFF = 还没刷过
    static uint32_t last_ovf_hmi = 0xFFFFFFFFu;   //屏幕上当前的屏口溢出次数（0xFFFFFFFF = 还没刷过）
    static uint32_t last_ovf_485 = 0xFFFFFFFFu;   //屏幕上当前的 485 口溢出次数
    static uint8_t  boot_init = 0;      /* 是否已经记下"本任务第一次运行的时刻" */
    static uint32_t boot_ms   = 0;                //本任务第一次运行的时刻
    static uint8_t  banner_done = 0;    /* 开机横幅是否已经补发过 */
    static uint8_t  banner_init = 0;              //是否记下了横幅计时起点
    static uint32_t banner_ms   = 0;              //横幅计时起点

    char    buf[20];                              //拼显示字符串用
    uint8_t ok;                                   //传感器是否在线
    uint8_t boot;       /* 1 = 还在屏的冷启动窗口内，这一拍要强制重发 */
    int32_t dv;         /* 电压变化量（可能为负，取绝对值再和死区比） */
    int32_t di;         /* 电流变化量 */

    ok = App_IsSensorOk();                        //查一次传感器在线状态，1在线

    /* ---------------- 判断是否还在屏的冷启动窗口内 ----------------
       前 2.5 秒强制重发（见文件头的 DISP_BOOT_MS 说明），
       否则屏还没启动完的那一帧会被丢掉，而 last_v 已经认为"发过了" */
    if (!boot_init)                               //第一次运行本任务
    {
        boot_init = 1;                            //标记已初始化
        boot_ms   = Timer_GetTick();        /* 从本任务第一次运行开始计时 */
    }
    boot = (uint8_t)((Timer_Elapsed(boot_ms) < DISP_BOOT_MS) ? 1u : 0u);   //1=还在冷启动窗口，经过时间小于2.5s为真

    /* ---------------- 开机横幅补发（只做一次） ----------------
       main 在 0ms 写 t3 时屏还没起来，冷启动必定丢，这里等 3 秒补一次。
       t5 不在这里补：它由下面"错误码变化就刷新"那段统一负责，
       而那段在 2.5 秒的冷启动窗口内每拍都发，比这里更早、也更准。 */
    if (!banner_done)                             //还没补发过
    {
        if (!banner_init)                         //第一次进来先记时刻
        {
            banner_init = 1;                      //标记已初始化
            banner_ms   = Timer_GetTick();        //记下横幅计时起点
        }

        if (Timer_Elapsed(banner_ms) >= DISP_BANNER_MS)   //满 3 秒了
        {
            banner_done = 1;                      //只补发一次

            sprintf(buf, "0x%02X", (unsigned)APP_DEV_ADDR);   //拼从站地址文本，%02最小宽度为2，大写X：把变量转换成大写的十六进制
            HMI_SetTextObj(HMI_OBJ_ADDR, buf);    //写到 t3
        }
    }

    /* ---------------- 电压（t1）：12.34 → 两位小数 ----------------
       死区判断：变化量不足 DISP_DV_MV 就当没变，不发送。
       初值 last_v = 0xFFFF，第一拍差值极大，必然通过 —— 开机第一帧一定能刷上去 */
    dv = (int32_t)s_voltage_mv - (int32_t)last_v; //算变化量（有符号）
    if (dv < 0) dv = -dv;                         //取绝对值

    if (boot || dv >= (int32_t)DISP_DV_MV)        //冷启动期或电压变化够大，boot=1，最开始2.5s
    {
        last_v = s_voltage_mv;                    //记住这次发出去的值
        /* 整数部分 = mV/1000，小数部分 = 余数/10（保留两位，末位是 10mV 的倍数）
           ★ 单位直接拼进字符串：屏只是"把这一串字符显示出来"，
             它不关心里面是数字还是字母，所以 U= 和 V 都能一起发。
             但只能用 ASCII（U  =  .  V）——t1 的 font 是"英文24"，
             中文没有字形，写"伏"会变成空白或者乱码 */
#if DISP_UNIT_EN                                     
        sprintf(buf, "U=%u.%02uV",                 //带单位的格式
                (unsigned)(s_voltage_mv / 1000u),  //整数部分
                (unsigned)((s_voltage_mv % 1000u) / 10u));   //两位小数
#else
        sprintf(buf, "%u.%02u",                    //只显示数字
                (unsigned)(s_voltage_mv / 1000u),  //整数部分
                (unsigned)((s_voltage_mv % 1000u) / 10u));   //两位小数
#endif
        /* 这里改用 HMI_SetTextObj（不补前导空格）。
           带单位以后长度本来就会变（U=0.4V / U=12.34V），
           再按固定宽度补空格，反而会让 V 这个字左右跳 */
        HMI_SetTextObj(HMI_OBJ_VOLT, buf);        //写到 t1
    }

    /* ---------------- 电流（t0）：123.4 → 一位小数 ---------------- */
    if (ok)                                       //传感器在线才显示电流
    {
        /* 同电流：变化量不足 0.5mA 就当没变。
           last_ok != 1 是"刚恢复连接"，必须无条件刷一次，
           否则重连后屏幕上还挂着掉线时的 "--" */
		
        di = (int32_t)s_current_ma - (int32_t)last_i;   //算变化量
        if (di < 0) di = -di;                     //取绝对值

        if (boot || di >= (int32_t)DISP_DI_MA10 || last_ok != 1)   //需要刷新
        {
            int32_t ma = (int32_t)s_current_ma;   //取出电流值，准备打印

            last_i = s_current_ma;                //记住这次发出去的值

            /* 电流可能为负（分流电阻方向接反或能量回馈），
               先取绝对值再手工加负号，比用 %d 直接打印更可控。
               单位 mA 同样是 ASCII，可以和数字一起发 */
            if (ma < 0)                           //负电流
            {
                ma = -ma;                         //取绝对值
#if DISP_UNIT_EN
                sprintf(buf, "I=-%d.%dmA", (int)(ma / 10), (int)(ma % 10));   //带单位
#else
                sprintf(buf, "-%d.%d", (int)(ma / 10), (int)(ma % 10));       //只数字
#endif
            }
            else
            {
#if DISP_UNIT_EN
                sprintf(buf, "I=%d.%dmA", (int)(ma / 10), (int)(ma % 10));    //带单位
#else
                sprintf(buf, "%d.%d", (int)(ma / 10), (int)(ma % 10));        //只数字
#endif
            }
            HMI_SetTextObj(HMI_OBJ_CURR, buf);    //写到 t0
        }
    }
    else if (boot || last_i != 0x7FFF)            //不在线，且屏幕上还不是 "--"
    {
        /* 掉线：画 -- 而不是 0.0。
           "没有数据"和"数据是零"在屏幕上必须能区分开，
           否则传感器拔了你会以为真的是没电流 */
        last_i = 0x7FFF;                          //标记"屏幕上是 --"
#if DISP_UNIT_EN
        HMI_SetTextObj(HMI_OBJ_CURR, "I=--");   /* 单位省掉，一眼看出是"没数" */
#else
        HMI_SetTextObj(HMI_OBJ_CURR, "--");       //只画两个横线
#endif
    }

    /* ---------------- 设定值（t2）：两位小数 ----------------
       ★ t2 原来是"频率 50.00"的位置。频率采集（TIM3_CH1 + PA6）还没做，
         那个字段永远是 0，摆着反而误导；改成显示设定值，按 +/- 就有反馈。
         发的是整串 "SET=1.20V"，会覆盖控件原有文字，屏上不用改控件 */
    if (boot || s_setpoint_mv != last_set)        //冷启动期或设定值变了
    {
        last_set = s_setpoint_mv;                 //记住这次发出去的值
#if DISP_UNIT_EN
        sprintf(buf, "SET=%u.%02uV",               //带单位的格式
                (unsigned)(s_setpoint_mv / 1000u), //整数部分
                (unsigned)((s_setpoint_mv % 1000u) / 10u));   //两位小数
#else
        sprintf(buf, "%u.%02u",                    //只显示数字
                (unsigned)(s_setpoint_mv / 1000u), //整数部分
                (unsigned)((s_setpoint_mv % 1000u) / 10u));   //两位小数
#endif
        HMI_SetTextObj(HMI_OBJ_SET, buf);         //写到 t2
    }

    /* ---------------- 运行状态（t4） ---------------- */
    {
        uint8_t st = ok ? (uint8_t)(s_running ? 2u : 1u) : 0u;   //0=故障 1=停止 2=运行

        if (boot || st != last_run)               //状态变了才刷
        {
            last_run = st;                        //记住这次的状态
            if      (st == 0) HMI_SetTextObj(HMI_OBJ_RUN, "ERR ");    //传感器掉线
            else if (st == 2) HMI_SetTextObj(HMI_OBJ_RUN, "RUN ");    //运行中
            else              HMI_SetTextObj(HMI_OBJ_RUN, "STOP");    //已停止
        }
    }

    last_ok = ok;                                 //记下这次的在线状态（电流段用它判断"刚恢复"）

    /* ---------------- 故障码（t5）：把"错在哪"直接写在屏上 ----------------
       INA219_GetLastError() 是最近一次探测（Init / Probe）的结果：
         0 = 正常、1 = 无应答（断线 / 没供电）、2 = 校准写失败、
         3 = 回读失败、4 = 回读值与写入不符。
       驱动每 500ms 重试一次初始化，所以运行中拔线后这个码会自动更新成 1。
       一条规则覆盖全部场景，不再需要单独的"掉线 / 恢复"分支：
         开机正常 → INA219 0；插头松了 → INA219 1；插回去 → 回到 INA219 0。
       只在错误码变化时发，避免每 100ms 重复写同一个字符串。 */
    {
        uint8_t e = INA219_GetLastError();        //取最近一次的错误码

        if (boot || e != last_err)                //冷启动窗口内，或错误码变了
        {
            last_err = e;                         //记住这次发出去的值

            sprintf(buf, "INA219 %u", (unsigned)e);   //拼成 "INA219 0" / "INA219 1"
            HMI_SetTextObj(HMI_OBJ_ERR, buf);     //写到 t5
        }
    }

    /* ---------------- 串口溢出计数（t6）：接收缓冲写满仍未断帧的次数 ----------------
       正常应恒为 0。一旦不为 0，说明那一路的波特率对不上，或对端发来的帧超长，
       现场表现是"偶尔丢一帧 / 偶发 CRC 错"—— 只看现象根本查不出来，
       有这个计数器就能一眼定位是哪一路出的问题。
       HMI = 屏（USART1），485 = Modbus（USART2），两路分开记。
       ★ 只在数值变化时发，避免每 100ms 重复写同一个字符串。 */
    {
        uint32_t o_hmi = Usart_GetOverflow(USART_HMI);    //屏这一路的溢出次数
        uint32_t o_485 = Usart_GetOverflow(USART_485);    //Modbus 这一路的溢出次数

        if (boot || o_hmi != last_ovf_hmi || o_485 != last_ovf_485)
        {
            last_ovf_hmi = o_hmi;                         //记住这次发出去的值
            last_ovf_485 = o_485;

            if ((o_hmi == 0u) && (o_485 == 0u))
            {
                HMI_SetTextObj(HMI_OBJ_RXOVF, "OK");      //两路都干净
            }
            else if (o_hmi != 0u)
            {
                sprintf(buf, "HMI %lu", (unsigned long)o_hmi);
                HMI_SetTextObj(HMI_OBJ_RXOVF, buf);       //屏口溢出，优先报它
            }
            else
            {
                sprintf(buf, "485 %lu", (unsigned long)o_485);
                HMI_SetTextObj(HMI_OBJ_RXOVF, buf);       //Modbus 口溢出
            }
        }
    }
}

/**
  * 函    数：波形任务（每 100ms 一次）
  * 说    明：给曲线控件补两个点 —— 通道 0 是实际电压，通道 1 是设定电压。
  *
  * 【为什么是"补点"而不是"画整条线"】
  *   淘晶驰的曲线控件自己维护一条历史缓冲：新点从右边进来，旧点往左移一格。
  *   MCU 只要按固定间隔补一个点，屏自己就画出趋势。
  *   如果每次都重发整条曲线，115200 的带宽根本不够，还会把文本刷新挤掉。
  *
  * 【为什么两条线必须"同量纲"】
  *   曲线控件的纵轴只有一根，范围 0~255，两条线共用它。
  *   所以只能画"实际电压 vs 设定电压"——两者都是 mV，比例才有意义，
  *   两条线的垂直距离就是误差。
  *   不要把电流也塞进来：电流是 0.1mA 单位，量级差十倍，
  *   要么被压成贴着底边的一条线，要么把电压挤成一条直线，纵轴完全失去意义。
  *
  * 【为什么系数是 13，以及它的局限】
  *   add 指令的数值 = 距控件底部的像素数，协议允许 0~255，
  *   但真正画得出来的上限是【控件高度 h】——超过 h 的部分会贴在顶部。
  *   3300 / 13 = 253，能保证 3.3V 不超出协议上限；
  *   可如果你的 s0 高度只有 196px，那么 2.55V 以上就会顶到上边不动。
  *
  *   想让满量程正好顶到控件上沿：系数 = 3300 / h。
  *   例如 h = 196 → 17；h = 220 → 15。改 HMI.h 里的
  *   HMI_WAVE_MV_PER_LSB 一个数即可，别的地方不用动。
  *   现在保留 13 是为了让低电压段的波形更"陡"、看得更清楚，
  *   代价是高电压段会截顶 —— 答辩时按实际需要选一个即可。
  *
  *   如果换成 5 倍分压（量程 16.5V），系数要改成 16500/255 ≈ 64。
  */
static void Task_Wave(void)                       //100ms 任务：给曲线补点
{
    static uint8_t  cle_done = 0;   /* 是否已经清过一次曲线 */
    static uint8_t  cle_init = 0;   /* 是否已经记下"该清曲线的时刻" */
    static uint32_t cle_ms   = 0;   /* 该清曲线的时刻 */

    uint8_t v_act;      /* 实际电压，压缩到 0~255 */
    uint8_t v_set;      /* 设定电压，压缩到 0~255 */

    /* 曲线指令（add / cle）只作用于【当前页】：
       屏停在登录页时 LOGIN 页上没有 s0，这两条会被屏静默丢弃（无副作用）；
       切到主页后正常画点。所以这里不需要任何门控判断。 */

    /* ---------------- 第一次清空曲线 ----------------
       屏是独立供电的，MCU 复位时屏不会复位，上一次运行画的线还留在缓冲里，
       不清的话上电会看到一条"凭空出现"的曲线，以为程序在跑。

       ★ 为什么要等一会儿再清：
         屏冷启动要 1~2 秒（背光先亮、固件后跑），这段时间串口收到的字节
         会被直接丢掉。本任务是上电 100ms 就跑的，如果立刻发 cle，
         指令正好落在屏还没起来的窗口里，等于白发 —— 曲线上一次的数据
         就一直留着。所以先等 HMI_WAVE_BOOT_MS，再清。

       ★ 为什么要判断返回值：
         Queue_Push 在"指令过长"时返回非 0（正常不会发生）。
         两条 cle 都返回 0 才算清过了，否则下一拍重来 ——
         这样将来就算改了队列策略，这里也不会误判成"已经清过"。
         （队列满时 HMI 层会丢掉最旧的一条并仍然接收新指令，正常返回 0） */
    if (!cle_done)                                //还没清过曲线
    {
        if (!cle_init)                            //第一次进来先记时刻
        {
            cle_init = 1;                         //标记已初始化
            cle_ms   = Timer_GetTick();     /* 从第一次跑本任务开始计时 */
        }

        if (Timer_Elapsed(cle_ms) < HMI_WAVE_BOOT_MS) return;   /* 屏还没起来，等着 */

        if (HMI_ClearWave(HMI_OBJ_WAVE, 0) == 0 &&   //清通道 0
            HMI_ClearWave(HMI_OBJ_WAVE, 1) == 0)     //清通道 1
        {
            cle_done = 1;                   /* 两条都进去了才算完成 */
        }

        return;                             /* 清屏这一拍不画点，避免刚清完又冒一个点 */
    }

    /* 先除系数再转 uint8_t。
       如果先转 uint8_t 再除，3300 会先被截成 228（0xE4），后面全错 */
    v_act = (uint8_t)(s_voltage_mv  / HMI_WAVE_MV_PER_LSB);   //实际电压压缩到 0~255
    v_set = (uint8_t)(s_setpoint_mv / HMI_WAVE_MV_PER_LSB);   //设定电压压缩到 0~255

    /* 双保险：除数改成很小的值时也不会越界。
       曲线控件收到超过 255 的值会按 255 处理，但显式钳位更好读 */
    if (v_act > 255) v_act = 255;                 //钳位到协议上限
    if (v_set > 255) v_set = 255;                 //钳位到协议上限

    /* 通道 0：实际电压。
       如果这一拍队列满（返回非 0），就整拍跳过 ——
       宁可少一个点让曲线出现一个小缺口，也不要两条线错位 */
    if (HMI_AddWave(HMI_OBJ_WAVE, 0, v_act) != 0) //通道 0 补点失败
    {
        return;                                   //这一拍不画，等下一拍
    }

    /* 通道 1：设定电压。这一拍失败没关系，下一点就补上了 */
    (void)HMI_AddWave(HMI_OBJ_WAVE, 1, v_set);    //通道 1 补点，失败也不管
}
