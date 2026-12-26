#include "stm32f10x.h"
#include <string.h>
#include "Timer.h"
#include "INA219.h"
#include "MFRC522.h"
#include "Pile_App.h"

/* ---------------- 引脚：USB 输出低边开关 Q1 ---------------- */
#define PWR_PORT            GPIOB
#define PWR_PIN             GPIO_Pin_6
#define PWR_ON()            GPIO_SetBits(PWR_PORT, PWR_PIN)
#define PWR_OFF()           GPIO_ResetBits(PWR_PORT, PWR_PIN)

#define SAMPLE_PERIOD_MS    10U
#define CARD_PERIOD_MS      100U
#define CARD_ABSENT_CONFIRM 3U     /* 连续 3 次(300ms) 没读到卡才认为离场 */

static pile_state_t s_state = PILE_STATE_IDLE;

/* 采样/计量 */
static uint32_t s_last_sample_ms = 0;
static uint32_t s_vbus_mv        = 0;
static int16_t  s_current_mA10   = 0;
static uint32_t s_power_mw       = 0;
static uint64_t s_energy_acc     = 0;   /* 累加每 10ms 的功率 mW，÷360000 得 mWh */
static uint8_t  s_fault_cnt      = 0;

/* 刷卡 */
static uint32_t s_last_card_ms   = 0;
static uint8_t  s_card_present   = 0;
static uint8_t  s_absent_cnt     = 0;
static uint8_t  s_last_uid[4]    = {0, 0, 0, 0};
static uint8_t  s_session_uid[4] = {0, 0, 0, 0};
static uint8_t  s_has_session    = 0;

static uint8_t uid_equal(const uint8_t a[4], const uint8_t b[4])
{
    return (uint8_t)((a[0] == b[0]) && (a[1] == b[1]) &&
                     (a[2] == b[2]) && (a[3] == b[3]));
}

static uint8_t card_authorized(const uint8_t uid[4])
{
#if PILE_ALLOW_ANY_CARD
    (void)uid;
    return 1;
#else
    /* 白名单：把要授权的卡 UID 填进来（4 字节） */
    static const uint8_t whitelist[][4] =
    {
        { 0xDE, 0xAD, 0xBE, 0xEF },     /* TODO: 换成实际卡号 */
    };
    uint8_t i;
    uint8_t n = (uint8_t)(sizeof(whitelist) / sizeof(whitelist[0]));

    for (i = 0; i < n; i++)
    {
        if (uid_equal(uid, whitelist[i]))
        {
            return 1;
        }
    }
    return 0;
#endif
}

static uint32_t current_abs(void)
{
    int32_t c = (int32_t)s_current_mA10;
    return (c < 0) ? (uint32_t)(-c) : (uint32_t)c;
}

static uint8_t handle_card_tap(const uint8_t uid[4])
{
    if (!card_authorized(uid))
    {
        return (uint8_t)PILE_EVT_DENIED;
    }

    switch (s_state)
    {
    case PILE_STATE_IDLE:
        if (!INA219_IsPresent())
        {
            return (uint8_t)PILE_EVT_SENSOR_FAULT;   /* 计量失效不允许充电 */
        }
        s_energy_acc = 0;
        s_fault_cnt  = 0;
        memcpy(s_session_uid, uid, 4);
        s_has_session = 1;
        PWR_ON();
        s_state = PILE_STATE_CHARGING;
        return (uint8_t)PILE_EVT_START;

    case PILE_STATE_CHARGING:
        if (uid_equal(uid, s_session_uid))
        {
            PWR_OFF();
            s_state = PILE_STATE_IDLE;
            s_fault_cnt = 0;
            return (uint8_t)PILE_EVT_STOP;
        }
        return (uint8_t)PILE_EVT_DENIED;

    case PILE_STATE_FAULT_OC:
        if (current_abs() > PILE_CLEAR_CURRENT_MA10)
        {
            return (uint8_t)PILE_EVT_DENIED;         /* 负载还短着，禁止重启 */
        }
        PWR_OFF();
        s_fault_cnt = 0;
        s_state = PILE_STATE_IDLE;
        return (uint8_t)PILE_EVT_FAULT_CLEARED;

    case PILE_STATE_FAULT_OV:
        PWR_OFF();
        s_fault_cnt = 0;
        s_state = PILE_STATE_IDLE;
        return (uint8_t)PILE_EVT_FAULT_CLEARED;

    case PILE_STATE_FAULT_SENSOR:
        if (!INA219_IsPresent())
        {
            return (uint8_t)PILE_EVT_SENSOR_FAULT;
        }
        s_state = PILE_STATE_IDLE;
        return (uint8_t)PILE_EVT_FAULT_CLEARED;

    default:
        s_state = PILE_STATE_IDLE;
        PWR_OFF();
        return (uint8_t)PILE_EVT_NONE;
    }
}

static uint8_t task_sample(void)
{
    ina219_sample_t sample;
    uint8_t evt = (uint8_t)PILE_EVT_NONE;

    if (INA219_ReadSample(&sample) != 0)
    {
        s_current_mA10 = 0;
        s_power_mw     = 0;
        if (s_state == PILE_STATE_CHARGING)
        {
            PWR_OFF();
            s_state = PILE_STATE_FAULT_SENSOR;
            return (uint8_t)PILE_EVT_SENSOR_FAULT;
        }
        return (uint8_t)PILE_EVT_NONE;
    }

    s_vbus_mv      = sample.bus_mV;
    s_current_mA10 = sample.current_mA10;
    s_power_mw     = sample.power_mW;

    if (s_state == PILE_STATE_CHARGING)
    {
        s_energy_acc += (uint64_t)s_power_mw;

        if ((current_abs() > PILE_OC_MA10) || (s_vbus_mv > PILE_OV_MV))
        {
            if (++s_fault_cnt >= PILE_TRIP_COUNT)
            {
                PWR_OFF();
                s_fault_cnt = 0;
                if (current_abs() > PILE_OC_MA10)
                {
                    s_state = PILE_STATE_FAULT_OC;
                    evt = (uint8_t)PILE_EVT_OC_TRIP;
                }
                else
                {
                    s_state = PILE_STATE_FAULT_OV;
                    evt = (uint8_t)PILE_EVT_OV_TRIP;
                }
            }
        }
        else
        {
            s_fault_cnt = 0;    /* 必须连续越限才跳闸 */
        }
    }

    return evt;
}

static uint8_t task_card(void)
{
    mfrc522_card_t card;
    uint8_t status;
    uint8_t is_new_tap = 0;

    status = MFRC522_ReadCard(&card);
    if (status == MFRC522_OK)
    {
        s_absent_cnt = 0;

        if (!s_card_present)
        {
            s_card_present = 1;
            is_new_tap = 1;
        }
        else if (!uid_equal(card.uid, s_last_uid))
        {
            is_new_tap = 1;     /* 300ms 内直接换了张卡，也按新刷卡处理 */
        }

        if (is_new_tap)
        {
            memcpy(s_last_uid, card.uid, 4);
            return handle_card_tap(card.uid);
        }
    }
    else if (status != MFRC522_ERR_COLLISION)
    {
        if (s_card_present)
        {
            if (++s_absent_cnt >= CARD_ABSENT_CONFIRM)
            {
                s_card_present = 0;
                s_absent_cnt = 0;
            }
        }
    }

    return (uint8_t)PILE_EVT_NONE;
}

uint8_t Pile_Init(void)
{
    GPIO_InitTypeDef gpio;
    uint8_t ret = 0;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    gpio.GPIO_Pin   = PWR_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(PWR_PORT, &gpio);
    PWR_OFF();                          /* 上电先保证 USB 断开 */

    s_state        = PILE_STATE_IDLE;
    s_card_present = 0;
    s_absent_cnt   = 0;
    s_fault_cnt    = 0;
    s_energy_acc   = 0;
    s_has_session  = 0;
    s_current_mA10 = 0;
    s_power_mw     = 0;

    s_last_sample_ms = Timer_GetTick();
    s_last_card_ms   = Timer_GetTick();

    if (INA219_Init() != 0)
    {
        ret |= 0x01;
    }
    if (MFRC522_Init() != MFRC522_OK)
    {
        ret |= 0x02;
    }
    return ret;
}

pile_event_t Pile_Task(uint32_t now_ms)
{
    pile_event_t evt = PILE_EVT_NONE;
    uint8_t e;

    if ((uint32_t)(now_ms - s_last_sample_ms) >= SAMPLE_PERIOD_MS)
    {
        s_last_sample_ms = now_ms;
        e = task_sample();
        if (e != (uint8_t)PILE_EVT_NONE)
        {
            evt = (pile_event_t)e;
        }
    }

    if ((uint32_t)(now_ms - s_last_card_ms) >= CARD_PERIOD_MS)
    {
        s_last_card_ms = now_ms;
        e = task_card();
        if ((e != (uint8_t)PILE_EVT_NONE) && (evt == PILE_EVT_NONE))
        {
            evt = (pile_event_t)e;
        }
    }

    return evt;
}

pile_state_t Pile_GetState(void)            { return s_state; }
uint8_t      Pile_IsSensorOnline(void)      { return INA219_IsPresent(); }
uint8_t      Pile_GetCardPresent(void)      { return s_card_present; }
uint16_t     Pile_GetVoltage_mV(void)       { return (uint16_t)s_vbus_mv; }
int16_t      Pile_GetCurrent_mA10(void)     { return s_current_mA10; }
uint32_t     Pile_GetPower_mW(void)         { return s_power_mw; }

uint32_t Pile_GetEnergy_mWh(void)
{
    return (uint32_t)(s_energy_acc / 360000ULL);
}

uint32_t Pile_GetCostMilliFen(void)
{
    uint64_t e_mwh = s_energy_acc / 360000ULL;
    return (uint32_t)((e_mwh * (uint64_t)PILE_PRICE_FEN_PER_KWH) / 1000ULL);
}

uint8_t Pile_GetSessionUid(uint8_t out[4])
{
    if (!s_has_session || (out == 0))
    {
        return 0;
    }
    memcpy(out, s_session_uid, 4);
    return 1;
}

void Pile_ResetEnergy(void)
{
    if (s_state != PILE_STATE_CHARGING)
    {
        s_energy_acc = 0;
    }
}
