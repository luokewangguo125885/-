#include "stm32f10x.h"                   //ADC/DMA/GPIO/RCC 的寄存器与库函数
#include "AD.h"                          //AD_CH_NUM、AD_SAMPLE_COUNT 与函数声明

/* ==========================================================================
 * AD.c —— ADC1 连续转换 + DMA 循环搬运
 *
 * 一、整条数据通路长什么样
 *
 *     模拟电压 → PA0 → ADC1 采样保持 → 12 位转换结果写入 ADC1->DR
 *                                        ↓ 硬件自动发出 DMA 请求
 *                              DMA1 通道1 把 DR 的值搬进 s_ad_buf[0]
 *                                        ↓ 缓冲区下标 +1（硬件自动）
 *                              s_ad_buf[1] → ... → s_ad_buf[15] → 回到 [0]
 *
 *     全程无需 CPU 干预。你要数据时直接去数组里读，读到的是"最近 16 次"的采样。
 *
 * 二、采样速度算一遍（答辩会被问"采样率多少"）
 *     ADCCLK = 72MHz / 6 = 12MHz（F103 的 ADC 时钟上限 14MHz，不能再高）
 *     一次转换 = 采样时间 + 12.5 个周期固定开销
 *              = 55.5 + 12.5 = 68 个 ADCCLK
 *              = 68 / 12MHz ≈ 5.7us
 *     → 单通道采样率约 176kHz，装满 16 个点的缓冲只要 91us。
 *     每 10ms 读一次平均值，读到的绝对是"新鲜数据"，不会拿到旧值。
 *
 * 三、为什么不用"每次要数据时软件启动一次转换"
 *     软件启动要等转换完成（轮询 EOC 标志），属于阻塞等待。
 *     连续转换 + DMA 是纯后台运行，CPU 永远不用等 ADC。
 * ========================================================================== */

static uint16_t s_ad_buf[AD_SAMPLE_COUNT];   /* DMA 循环写入的缓冲区，硬件直接改它 */

/**
  * 函    数：AD初始化
  * 参    数：无
  * 返 回 值：无
  * 说    明：初始化顺序有讲究：时钟 → GPIO → ADC 参数 → DMA → 使能 → 校准 → 启动
  */
void AD_Init(void)                                //ADC1+DMA 初始化
{
    GPIO_InitTypeDef GPIO_InitStructure;          //GPIO 配置结构体
    ADC_InitTypeDef  ADC_InitStructure;           //ADC 配置结构体
    DMA_InitTypeDef  DMA_InitStructure;           //DMA 配置结构体

    /* ---------- 1. 开时钟：ADC1、GPIOA、DMA1（DMA 挂在 AHB 上，不是 APB） ---------- */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_ADC1,  ENABLE);     //开 ADC1 时钟
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);     //开 GPIOA 时钟
    RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA1,    ENABLE);     //开 DMA1 时钟

    /* ADCCLK = 72MHz / 6 = 12MHz。超 14MHz 转换结果会失真，这条不能省 */
    RCC_ADCCLKConfig(RCC_PCLK2_Div6);                         //ADC 时钟 6 分频

    /* ---------- 2. GPIO：模拟输入模式 ----------
     * 模拟输入会断开内部上下拉和施密特触发器，让引脚直接连到 ADC 采样电容。
     * 配成浮空输入也能凑合，但会引入额外漏电，规范写法就是 GPIO_Mode_AIN */
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AIN;            //模拟输入
    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_0;          /* 只用了 PA0 一路 */
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;    /* 模拟模式下该项无意义，填了不影响 */
    GPIO_Init(GPIOA, &GPIO_InitStructure);                    //PA0 配成模拟输入

    /* ---------- 3. 规则组通道配置 ----------
     * 参数含义：ADC1 / 通道0 / 放在序列第 1 个 / 采样时间 55.5 个 ADCCLK
     * 采样时间越长，对高阻抗信号源越友好（采样电容充电更充分）。
     * 你的分压电阻若在 100k 量级，必须用最长的 239.5 周期，否则读数偏低 */
    ADC_RegularChannelConfig(ADC1, ADC_Channel_0, 1, ADC_SampleTime_55Cycles5);  //PA0 排在序列第 1 位

    /* ---------- 4. ADC 基本参数 ---------- */
    ADC_InitStructure.ADC_Mode               = ADC_Mode_Independent;      /* 只用 ADC1，不搞双 ADC */
    ADC_InitStructure.ADC_DataAlign          = ADC_DataAlign_Right;       /* 右对齐：结果就在低 12 位，直接读 */
    ADC_InitStructure.ADC_ExternalTrigConv   = ADC_ExternalTrigConv_None; /* 不用外部触发，软件启动一次后自己跑 */
    ADC_InitStructure.ADC_ContinuousConvMode = ENABLE;                    /* 连续转换：转换完立刻开始下一次 */
    ADC_InitStructure.ADC_ScanConvMode       = DISABLE;                   /* 单通道，不需要扫描 */
    ADC_InitStructure.ADC_NbrOfChannel       = AD_CH_NUM;                 /* 规则组序列长度 */
    ADC_Init(ADC1, &ADC_InitStructure);                                   //写入 ADC1

    /* ---------- 5. DMA 配置（ADC1 固定用 DMA1 通道1，这是硬件定死的） ---------- */
    DMA_InitStructure.DMA_PeripheralBaseAddr = (uint32_t)&ADC1->DR;              /* 源：ADC 数据寄存器 */
    DMA_InitStructure.DMA_PeripheralDataSize = DMA_PeripheralDataSize_HalfWord;  /* 每次搬 16 位 */
    DMA_InitStructure.DMA_PeripheralInc      = DMA_PeripheralInc_Disable;        /* 源地址固定，永远是 DR */
    DMA_InitStructure.DMA_MemoryBaseAddr     = (uint32_t)s_ad_buf;               /* 目的：内存数组 */
    DMA_InitStructure.DMA_MemoryDataSize     = DMA_MemoryDataSize_HalfWord;      /* 目的也是 16 位 */
    DMA_InitStructure.DMA_MemoryInc          = DMA_MemoryInc_Enable;             /* ★ 目的地址自增，
                                                                                    否则 16 次全写进 [0] */
    DMA_InitStructure.DMA_DIR                = DMA_DIR_PeripheralSRC;            /* 方向：外设 → 内存 */
    DMA_InitStructure.DMA_BufferSize         = AD_SAMPLE_COUNT;                  /* 搬够 16 次算一轮 */
    DMA_InitStructure.DMA_Mode               = DMA_Mode_Circular;                /* ★ 循环模式：搬完自动回到开头，
                                                                                    不需要软件重启 */
    DMA_InitStructure.DMA_M2M                = DMA_M2M_Disable;                  /* 不是内存到内存 */
    DMA_InitStructure.DMA_Priority           = DMA_Priority_Medium;              //中等优先级
    DMA_Init(DMA1_Channel1, &DMA_InitStructure);                                 //写入 DMA1 通道 1

    /* ---------- 6. 使能顺序：DMA → ADC 的 DMA 请求 → ADC 本体 ----------
     * 必须先让 DMA 就绪，再打开 ADC 的 DMA 请求，最后才启动 ADC。
     * 顺序反了会丢掉最开始几个样本（虽然这里影响不大，但规范如此） */
    DMA_Cmd(DMA1_Channel1, ENABLE);                   //先让 DMA 通道就绪
    ADC_DMACmd(ADC1, ENABLE);                         //再打开 ADC 的 DMA 请求
    ADC_Cmd(ADC1, ENABLE);                            //最后给 ADC 上电

    /* ---------- 7. 上电校准（固定流程，不能省） ----------
     * ADC 内部有电容网络，出厂存在偏差。校准就是把偏差测出来存到内部寄存器，
     * 之后每次转换自动扣除。不校准的话读数可能整体偏几十个字。
     * 时序：复位校准 → 等硬件完成 → 启动校准 → 等硬件完成，两步都必须等 */
    ADC_ResetCalibration(ADC1);                       //复位校准寄存器
    while (ADC_GetResetCalibrationStatus(ADC1) == SET);   //等复位完成
    ADC_StartCalibration(ADC1);                       //启动校准
    while (ADC_GetCalibrationStatus(ADC1) == SET);    //等校准完成

    /* ---------- 8. 软件触发第一次转换 ----------
     * 连续模式下，只要触发这一次，之后 ADC 自己不停转，永远不用再管 */
    ADC_SoftwareStartConvCmd(ADC1, ENABLE);           //软件启动第一次转换
}

/**
  * 函    数：读某通道最近 AD_SAMPLE_COUNT 次的平均值
  * 参    数：Channel 通道号
  * 返 回 值：平均值，0~4095
  * 说    明：求和过程中 DMA 可能刚好写进几个新值（新旧数据混在一起），
  *           对平均值的影响不到 1 个字，完全可以忽略。
  *           所以这里既不用关中断，也不用关 DMA —— 这就是"循环缓冲 + 平均"
  *           比"单点 + 临界区"优雅的地方。
  */
uint16_t AD_GetAverage(uint8_t Channel)            //取 16 点平均，滤噪声
{
    uint8_t  i;                                    //循环变量
    uint32_t sum = 0;                              //累加和，必须用 32 位

    if (Channel >= AD_CH_NUM)                      //通道号越界
    {
        return 0;                                  //越界返回 0
    }

    for (i = 0; i < AD_SAMPLE_COUNT; i++)          //把 16 个点全部加起来
    {
        sum += s_ad_buf[i];          /* 16 个 12 位数相加，最大 65520，用 32 位存不会溢出 */
    }

    return (uint16_t)(sum / AD_SAMPLE_COUNT);      //除以点数得到平均值
}
