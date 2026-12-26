#include "stm32f10x.h"
#include "Delay.h"
#include "Timer.h"
#include "I2C.h"
#include "INA219.h"

#define INA219_ADDR_W        0x80      /* 7 位地址 0x40 左移一位，末位 0=写 */
#define INA219_ADDR_R        0x81      /* 末位 1=读 */

#define INA219_REG_CONFIG    0x00
#define INA219_REG_SHUNT     0x01
#define INA219_REG_BUS       0x02
#define INA219_REG_POWER     0x03
#define INA219_REG_CURRENT   0x04
#define INA219_REG_CALIB     0x05

#define INA219_CONFIG_VAL    0x399F    /* 默认配置：32V / PGA÷8 / 12bit / 连续 */
#define INA219_CALIB_VAL     4096      /* 0.1Ω、Current_LSB=0.1mA 时的校准值 */

#define INA219_RETRY_MS      500UL     /* 掉线后重连间隔（ms） */

static uint8_t  s_present    = 0;      /* 1=在线，0=掉线 */
static uint8_t  s_last_error = 0;      /* 最近一次错误码 */
static uint32_t s_retry_ms   = 0;      /* 上次尝试重连的 Timer tick */

uint8_t INA219_WriteReg(uint8_t reg, uint16_t data)
{
    I2C_Start();
    if (I2C_SendByteAck(INA219_ADDR_W))               { I2C_Stop(); return 1; }
    if (I2C_SendByteAck(reg))                         { I2C_Stop(); return 1; }
    if (I2C_SendByteAck((uint8_t)(data >> 8)))        { I2C_Stop(); return 1; }
    if (I2C_SendByteAck((uint8_t)(data & 0xFF)))      { I2C_Stop(); return 1; }
    I2C_Stop();
    return 0;
}

uint8_t INA219_ReadReg(uint8_t reg, uint16_t *pData)
{
    uint8_t hi;
    uint8_t lo;

    if (pData == 0)
    {
        return 1;
    }

    I2C_Start();
    if (I2C_SendByteAck(INA219_ADDR_W))               { I2C_Stop(); return 1; }
    if (I2C_SendByteAck(reg))                         { I2C_Stop(); return 1; }

    I2C_Start();                         /* 重复起始，切换到读方向 */
    if (I2C_SendByteAck(INA219_ADDR_R))               { I2C_Stop(); return 1; }

    hi = I2C_ReceiveByte();
    I2C_SendAck(0);                      /* 还要继续收，回 ACK */
    lo = I2C_ReceiveByte();
    I2C_SendAck(1);                      /* 最后一字节回 NACK */
    I2C_Stop();

    *pData = ((uint16_t)hi << 8) | (uint16_t)lo;
    return 0;
}

uint8_t INA219_Init(void)
{
    uint16_t check = 0;

    MY_I2C_Init();                       /* 内部已含总线恢复 */
    Delay_ms(1);

    s_present = 0;

    if (INA219_WriteReg(INA219_REG_CONFIG, INA219_CONFIG_VAL) != 0)
    {
        s_last_error = 1;
        return 1;
    }
    if (INA219_WriteReg(INA219_REG_CALIB, INA219_CALIB_VAL) != 0)
    {
        s_last_error = 2;
        return 2;
    }
    if (INA219_ReadReg(INA219_REG_CONFIG, &check) != 0)
    {
        s_last_error = 3;
        return 3;
    }
    if (check != INA219_CONFIG_VAL)
    {
        s_last_error = 4;
        return 4;
    }

    s_present    = 1;
    s_last_error = 0;
    return 0;
}

uint8_t INA219_IsPresent(void)
{
    return s_present;
}

uint8_t INA219_GetLastError(void)
{
    return s_last_error;
}

int16_t INA219_GetCurrent_mA10(void)
{
    uint16_t raw = 0;

    if (s_present)
    {
        if (INA219_ReadReg(INA219_REG_CURRENT, &raw) == 0)
        {
            return (int16_t)raw;         /* CURRENT 是有符号补码 */
        }
        /* 读失败：立即标记掉线，上层下一拍就能看到 INA219_IsPresent()==0 */
        s_present    = 0;
        s_last_error = 1;
        return 0;
    }

    /* 已掉线：按固定间隔尝试重连。Init 内部有 Delay_ms(1)，
       500ms 才走一次，平均占用可以忽略，又能支持热插拔自动恢复 */
    if ((uint32_t)(Timer_GetTick() - s_retry_ms) >= INA219_RETRY_MS)
    {
        s_retry_ms = Timer_GetTick();
        (void)INA219_Init();
    }
    return 0;
}

float INA219_GetCurrent(void)
{
    return (float)INA219_GetCurrent_mA10() * 0.1f;
}

uint8_t INA219_ReadBusVoltage_mV(uint16_t *mV)
{
    uint16_t raw = 0;

    if (mV == 0)
    {
        return 1;
    }
    if (!s_present)
    {
        return 2;
    }
    if (INA219_ReadReg(INA219_REG_BUS, &raw) != 0)
    {
        s_present    = 0;
        s_last_error = 1;
        return 3;
    }
    /* 总线电压寄存器：bit15:3 是电压，1 LSB = 4mV；低 3 位保留 */
    *mV = (uint16_t)(((raw >> 3) & 0x1FFFu) * 4u);
    return 0;
}

uint8_t INA219_ReadSample(ina219_sample_t *sample)
{
    int16_t  cur;
    uint16_t vbus = 0;
    uint32_t cur_abs;

    if (sample == 0)
    {
        return 1;
    }

    cur = INA219_GetCurrent_mA10();      /* 掉线时内部会尝试重连 */
    if (!s_present)
    {
        return 2;
    }
    if (INA219_ReadBusVoltage_mV(&vbus) != 0)
    {
        return 3;
    }

    cur_abs = (cur < 0) ? (uint32_t)(-(int32_t)cur) : (uint32_t)cur;

    sample->bus_mV       = vbus;
    sample->current_mA10 = cur;
    /* P(mW) = V(mV) * I(mA) / 1000 = V(mV) * I(0.1mA) / 10000 */
    sample->power_mW     = (uint32_t)(((uint32_t)vbus * cur_abs) / 10000UL);
    return 0;
}
