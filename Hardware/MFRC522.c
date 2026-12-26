#include "stm32f10x.h"
#include "Delay.h"
#include "SPI.h"
#include "MFRC522.h"

/* ---------------- 引脚（与原理图 P2 一致） ---------------- */
#define RC522_CS_PORT       GPIOA
#define RC522_CS_PIN        GPIO_Pin_4
#define RC522_RST_PORT      GPIOB
#define RC522_RST_PIN       GPIO_Pin_7

#define RC522_CS_LOW()      GPIO_ResetBits(RC522_CS_PORT, RC522_CS_PIN)
#define RC522_CS_HIGH()     GPIO_SetBits(RC522_CS_PORT, RC522_CS_PIN)
#define RC522_RST_LOW()     GPIO_ResetBits(RC522_RST_PORT, RC522_RST_PIN)
#define RC522_RST_HIGH()    GPIO_SetBits(RC522_RST_PORT, RC522_RST_PIN)

/* ---------------- 寄存器地址 ---------------- */
#define REG_COMMAND         0x01
#define REG_COM_IRQ         0x04
#define REG_ERROR           0x06
#define REG_FIFO_DATA       0x09
#define REG_FIFO_LEVEL      0x0A
#define REG_CONTROL         0x0C
#define REG_BIT_FRAMING     0x0D
#define REG_COLL            0x0E
#define REG_MODE            0x11
#define REG_TX_MODE         0x12
#define REG_RX_MODE         0x13
#define REG_TX_CONTROL      0x14
#define REG_TX_ASK          0x15
#define REG_MOD_WIDTH       0x24
#define REG_TMODE           0x2A
#define REG_TPRESCALER      0x2B
#define REG_TRELOAD_L       0x2C
#define REG_TRELOAD_H       0x2D
#define REG_VERSION         0x37

/* ---------------- 命令与位 ---------------- */
#define CMD_IDLE            0x00
#define CMD_TRANSCEIVE      0x0C
#define CMD_SOFTRESET       0x0F

#define IRQ_RX              0x20
#define IRQ_IDLE            0x10
#define IRQ_TIMER           0x01

#define PICC_REQA           0x26
#define PICC_WUPA           0x52
#define PICC_ANTICOLL_CL1   0x93
#define PICC_SELECT_CL1     0x93
#define PICC_HALT           0x50
#define NVB_ANTICOLL        0x20
#define NVB_SELECT          0x70

#define RC522_TIMEOUT_LOOPS 30000UL

static uint8_t s_version = 0;

static void rc522_write(uint8_t reg, uint8_t value)
{
    RC522_CS_LOW();
    (void)SPI1_SwapByte((uint8_t)((reg << 1) & 0x7E));   /* 写：bit7=0 */
    (void)SPI1_SwapByte(value);
    RC522_CS_HIGH();
}

static uint8_t rc522_read(uint8_t reg)
{
    uint8_t value;

    RC522_CS_LOW();
    (void)SPI1_SwapByte((uint8_t)(((reg << 1) & 0x7E) | 0x80));  /* 读：bit7=1 */
    value = SPI1_SwapByte(0x00);
    RC522_CS_HIGH();
    return value;
}

/* ISO 14443A CRC_A：初值 0x6363，反射多项式 0x8408；发送时低字节在前 */
static uint16_t rc522_crc_a(const uint8_t *data, uint8_t len)
{
    uint16_t crc = 0x6363;
    uint8_t  i;
    uint8_t  b;

    for (i = 0; i < len; i++)
    {
        b = (uint8_t)(data[i] ^ (uint8_t)(crc & 0xFF));
        b ^= (uint8_t)(b << 4);
        crc = (uint16_t)((crc >> 8) ^ ((uint16_t)b << 8) ^
                         ((uint16_t)b << 3) ^ ((uint16_t)b >> 4));
    }
    return crc;
}

static uint8_t rc522_to_card(uint8_t cmd, const uint8_t *send, uint8_t send_len,
                             uint8_t *back, uint8_t *back_len, uint8_t tx_last_bits)
{
    uint8_t  irq;
    uint8_t  err;
    uint8_t  n;
    uint8_t  i;
    uint32_t guard;

    rc522_write(REG_COMMAND, CMD_IDLE);
    rc522_write(REG_COM_IRQ, 0x7F);
    rc522_write(REG_FIFO_LEVEL, 0x80);              /* 清空 FIFO */

    for (i = 0; i < send_len; i++)
    {
        rc522_write(REG_FIFO_DATA, send[i]);
    }

    rc522_write(REG_BIT_FRAMING, (uint8_t)(tx_last_bits & 0x07));
    rc522_write(REG_COMMAND, cmd);

    if (cmd == CMD_TRANSCEIVE)
    {
        rc522_write(REG_BIT_FRAMING, (uint8_t)((tx_last_bits & 0x07) | 0x80)); /* StartSend */
    }

    guard = RC522_TIMEOUT_LOOPS;
    irq = 0;
    while (guard--)
    {
        irq = rc522_read(REG_COM_IRQ);
        if (irq & (IRQ_RX | IRQ_IDLE))
        {
            break;
        }
        if (irq & IRQ_TIMER)
        {
            break;
        }
    }
    if ((irq & (IRQ_RX | IRQ_IDLE)) == 0)
    {
        rc522_write(REG_COMMAND, CMD_IDLE);
        return MFRC522_ERR_TIMEOUT;
    }

    err = rc522_read(REG_ERROR);
    if (err & 0x13)                                  /* BufferOvfl | ParityErr | ProtocolErr */
    {
        rc522_write(REG_COMMAND, CMD_IDLE);
        return MFRC522_ERR_IO;
    }
    if (err & 0x08)                                  /* CollErr */
    {
        rc522_write(REG_COMMAND, CMD_IDLE);
        return MFRC522_ERR_COLLISION;
    }

    if ((back != 0) && (back_len != 0))
    {
        n = rc522_read(REG_FIFO_LEVEL);
        if (n > *back_len)
        {
            rc522_write(REG_COMMAND, CMD_IDLE);
            return MFRC522_ERR_IO;
        }
        for (i = 0; i < n; i++)
        {
            back[i] = rc522_read(REG_FIFO_DATA);
        }
        *back_len = n;

        /* 本驱动的响应都应该是整字节 */
        if ((rc522_read(REG_CONTROL) & 0x07) != 0)
        {
            rc522_write(REG_COMMAND, CMD_IDLE);
            return MFRC522_ERR_IO;
        }
    }

    rc522_write(REG_COMMAND, CMD_IDLE);
    return MFRC522_OK;
}

static uint8_t rc522_request(uint8_t req_code, uint8_t atqa[2])
{
    uint8_t back[8];
    uint8_t len = sizeof(back);
    uint8_t status;

    rc522_write(REG_COLL, (uint8_t)(rc522_read(REG_COLL) & ~0x80));
    status = rc522_to_card(CMD_TRANSCEIVE, &req_code, 1, back, &len, 7);
    if (status == MFRC522_ERR_TIMEOUT)
    {
        return MFRC522_ERR_NO_CARD;
    }
    if (status != MFRC522_OK)
    {
        return status;
    }
    if (len != 2)
    {
        return MFRC522_ERR_IO;
    }
    atqa[0] = back[0];
    atqa[1] = back[1];
    return MFRC522_OK;
}

static uint8_t rc522_anticoll(uint8_t uid[4])
{
    uint8_t cmd[2];
    uint8_t back[8];
    uint8_t len = sizeof(back);
    uint8_t status;
    uint8_t bcc;

    cmd[0] = PICC_ANTICOLL_CL1;
    cmd[1] = NVB_ANTICOLL;

    rc522_write(REG_COLL, (uint8_t)(rc522_read(REG_COLL) & ~0x80));
    status = rc522_to_card(CMD_TRANSCEIVE, cmd, 2, back, &len, 0);
    if (status != MFRC522_OK)
    {
        return status;
    }
    if (len != 5)
    {
        return MFRC522_ERR_IO;
    }

    bcc = (uint8_t)(back[0] ^ back[1] ^ back[2] ^ back[3]);
    if (bcc != back[4])
    {
        return MFRC522_ERR_BCC;
    }

    uid[0] = back[0];
    uid[1] = back[1];
    uid[2] = back[2];
    uid[3] = back[3];
    return MFRC522_OK;
}

static uint8_t rc522_select(const uint8_t uid[4], uint8_t *sak)
{
    uint8_t  buf[9];
    uint8_t  back[6];
    uint8_t  len = sizeof(back);
    uint8_t  status;
    uint16_t crc;

    buf[0] = PICC_SELECT_CL1;
    buf[1] = NVB_SELECT;
    buf[2] = uid[0];
    buf[3] = uid[1];
    buf[4] = uid[2];
    buf[5] = uid[3];
    buf[6] = (uint8_t)(uid[0] ^ uid[1] ^ uid[2] ^ uid[3]);

    crc = rc522_crc_a(buf, 7);
    buf[7] = (uint8_t)(crc & 0xFF);
    buf[8] = (uint8_t)(crc >> 8);

    status = rc522_to_card(CMD_TRANSCEIVE, buf, 9, back, &len, 0);
    if (status != MFRC522_OK)
    {
        return status;
    }
    if (len != 3)
    {
        return MFRC522_ERR_IO;
    }

    crc = rc522_crc_a(back, 1);
    if ((back[1] != (uint8_t)(crc & 0xFF)) || (back[2] != (uint8_t)(crc >> 8)))
    {
        return MFRC522_ERR_CRC;
    }

    if (sak != 0)
    {
        *sak = back[0];
    }
    return MFRC522_OK;
}

/* HALT 没有应答：发完等约 1ms 直接回 Idle，避免白等硬件超时 */
static void rc522_halt(void)
{
    uint8_t  buf[4];
    uint16_t crc;
    uint8_t  i;

    buf[0] = PICC_HALT;
    buf[1] = 0x00;
    crc = rc522_crc_a(buf, 2);
    buf[2] = (uint8_t)(crc & 0xFF);
    buf[3] = (uint8_t)(crc >> 8);

    rc522_write(REG_COMMAND, CMD_IDLE);
    rc522_write(REG_COM_IRQ, 0x7F);
    rc522_write(REG_FIFO_LEVEL, 0x80);
    for (i = 0; i < 4; i++)
    {
        rc522_write(REG_FIFO_DATA, buf[i]);
    }
    rc522_write(REG_BIT_FRAMING, 0x00);
    rc522_write(REG_COMMAND, CMD_TRANSCEIVE);
    rc522_write(REG_BIT_FRAMING, 0x80);

    Delay_ms(1);

    rc522_write(REG_COMMAND, CMD_IDLE);
    rc522_write(REG_FIFO_LEVEL, 0x80);
    rc522_write(REG_COM_IRQ, 0x7F);
}

uint8_t MFRC522_Init(void)
{
    GPIO_InitTypeDef gpio;
    uint8_t tx;

    SPI1_Init();

    /* PB7 = RST/PD 控制脚，推挽输出 */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    gpio.GPIO_Pin   = RC522_RST_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(RC522_RST_PORT, &gpio);

    /* 硬件复位：RST 拉低 2ms 再拉高，等内部振荡器稳定 50ms */
    RC522_RST_HIGH();
    Delay_ms(2);
    RC522_RST_LOW();
    Delay_ms(2);
    RC522_RST_HIGH();
    Delay_ms(50);

    rc522_write(REG_COMMAND, CMD_SOFTRESET);
    Delay_ms(50);

    s_version = rc522_read(REG_VERSION);
    if ((s_version == 0x00) || (s_version == 0xFF))
    {
        return MFRC522_ERR_NOT_FOUND;
    }

    rc522_write(REG_TX_MODE, 0x00);
    rc522_write(REG_RX_MODE, 0x00);
    rc522_write(REG_MOD_WIDTH, 0x26);

    /* 定时器：0x8D/0x3E -> f_timer≈2kHz（0.5ms/tick），重装 5 ≈ 3ms 超时。
       无卡时最多阻塞约 3ms，不会把 2ms 的 Modbus 任务拖太久 */
    rc522_write(REG_TMODE, 0x8D);
    rc522_write(REG_TPRESCALER, 0x3E);
    rc522_write(REG_TRELOAD_L, 5);
    rc522_write(REG_TRELOAD_H, 0);

    rc522_write(REG_TX_ASK, 0x40);          /* 强制 100% ASK */
    rc522_write(REG_MODE, 0x3D);            /* CRC 初值 0x6363 */

    /* 开启天线 TX1/TX2 */
    tx = rc522_read(REG_TX_CONTROL);
    if ((tx & 0x03) != 0x03)
    {
        rc522_write(REG_TX_CONTROL, (uint8_t)(tx | 0x03));
    }

    return MFRC522_OK;
}

uint8_t MFRC522_GetVersion(void)
{
    return s_version;
}

uint8_t MFRC522_ReadCard(mfrc522_card_t *card)
{
    uint8_t status;
    uint8_t uid[4];

    if (card == 0)
    {
        return MFRC522_ERR_PARAM;
    }

    status = rc522_request(PICC_WUPA, card->atqa);
    if (status != MFRC522_OK)
    {
        return status;
    }

    status = rc522_anticoll(uid);
    if (status != MFRC522_OK)
    {
        return status;
    }

    status = rc522_select(uid, &card->sak);
    if (status != MFRC522_OK)
    {
        return status;
    }

    rc522_halt();

    card->uid[0] = uid[0];
    card->uid[1] = uid[1];
    card->uid[2] = uid[2];
    card->uid[3] = uid[3];
    return MFRC522_OK;
}
