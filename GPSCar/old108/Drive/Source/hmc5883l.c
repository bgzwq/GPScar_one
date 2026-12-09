#include "hmc5883l.h"
#include <math.h>
#include <string.h>

#define HMC_REG_CONFIG_A     0x00
#define HMC_REG_CONFIG_B     0x01
#define HMC_REG_MODE         0x02
#define HMC_REG_DATA_X_H     0x03
#define HMC_REG_STATUS       0x09
#define HMC_REG_ID_A         0x0A
/* 【超时次数从 100000 缩到 3000】原因同 mpu6050.c: 原来一次失败的 I2C 事件
 * 等待要空转 10 万次(10~20ms), 而这两个传感器都在 5 号优先级的 NavTask 里
 * 每 50ms 读一次; 只要有一个不在线, 超时就会把 CPU 占满, UI 被饿死。 */
#define HMC_I2C_TIMEOUT      3000
#define HMC_LSB_TO_UT        0.092f

static HMC5883L_DataTypeDef s_data;
static float s_offsetX;
static float s_offsetY;
static float s_scaleX = 1.0f;
static float s_scaleY = 1.0f;

static uint8_t HMC_WaitEvent(uint32_t event)
{
    uint32_t timeout = HMC_I2C_TIMEOUT;
    while (I2C_CheckEvent(HMC5883L_I2C, event) != SUCCESS)
        if (--timeout == 0) return 1;
    return 0;
}

static uint8_t HMC_WaitFlagClear(uint32_t flag)
{
    uint32_t timeout = HMC_I2C_TIMEOUT;
    while (I2C_GetFlagStatus(HMC5883L_I2C, flag) != RESET)
        if (--timeout == 0) return 1;
    return 0;
}

static uint8_t HMC_WriteReg(uint8_t reg, uint8_t value)
{
    if (HMC_WaitFlagClear(I2C_FLAG_BUSY)) return 1;
    I2C_GenerateSTART(HMC5883L_I2C, ENABLE);
    if (HMC_WaitEvent(I2C_EVENT_MASTER_MODE_SELECT)) return 1;
    I2C_Send7bitAddress(HMC5883L_I2C, HMC5883L_ADDR << 1, I2C_Direction_Transmitter);
    if (HMC_WaitEvent(I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED)) return 1;
    I2C_SendData(HMC5883L_I2C, reg);
    if (HMC_WaitEvent(I2C_EVENT_MASTER_BYTE_TRANSMITTED)) return 1;
    I2C_SendData(HMC5883L_I2C, value);
    if (HMC_WaitEvent(I2C_EVENT_MASTER_BYTE_TRANSMITTED)) return 1;
    I2C_GenerateSTOP(HMC5883L_I2C, ENABLE);
    return 0;
}

static uint8_t HMC_ReadRegs(uint8_t reg, uint8_t *buf, uint8_t len)
{
    if (HMC_WaitFlagClear(I2C_FLAG_BUSY)) return 1;
    I2C_GenerateSTART(HMC5883L_I2C, ENABLE);
    if (HMC_WaitEvent(I2C_EVENT_MASTER_MODE_SELECT)) return 1;
    I2C_Send7bitAddress(HMC5883L_I2C, HMC5883L_ADDR << 1, I2C_Direction_Transmitter);
    if (HMC_WaitEvent(I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED)) return 1;
    I2C_SendData(HMC5883L_I2C, reg);
    if (HMC_WaitEvent(I2C_EVENT_MASTER_BYTE_TRANSMITTED)) return 1;
    I2C_GenerateSTART(HMC5883L_I2C, ENABLE);
    if (HMC_WaitEvent(I2C_EVENT_MASTER_MODE_SELECT)) return 1;
    I2C_Send7bitAddress(HMC5883L_I2C, HMC5883L_ADDR << 1, I2C_Direction_Receiver);
    if (HMC_WaitEvent(I2C_EVENT_MASTER_RECEIVER_MODE_SELECTED)) return 1;
    I2C_AcknowledgeConfig(HMC5883L_I2C, ENABLE);
    while (len--)
    {
        if (len == 0)
        {
            I2C_AcknowledgeConfig(HMC5883L_I2C, DISABLE);
            I2C_GenerateSTOP(HMC5883L_I2C, ENABLE);
        }
        if (HMC_WaitEvent(I2C_EVENT_MASTER_BYTE_RECEIVED)) return 1;
        *buf++ = I2C_ReceiveData(HMC5883L_I2C);
    }
    return 0;
}

uint8_t HMC5883L_Init(void)
{
    GPIO_InitTypeDef gpio;
    I2C_InitTypeDef i2c;
    uint8_t id[3];

    memset(&s_data, 0, sizeof(s_data));
    RCC_AHB1PeriphClockCmd(HMC5883L_GPIO_CLK, ENABLE);
    RCC_APB1PeriphClockCmd(HMC5883L_I2C_CLK, ENABLE);

    gpio.GPIO_Mode = GPIO_Mode_AF;
    gpio.GPIO_OType = GPIO_OType_OD;
    gpio.GPIO_PuPd = GPIO_PuPd_UP;
    gpio.GPIO_Speed = GPIO_Speed_100MHz;
    gpio.GPIO_Pin = HMC5883L_SCL_PIN | HMC5883L_SDA_PIN;
    GPIO_Init(GPIOB, &gpio);
    GPIO_PinAFConfig(GPIOB, HMC5883L_SCL_PINSRC, GPIO_AF_I2C2);
    GPIO_PinAFConfig(GPIOB, HMC5883L_SDA_PINSRC, GPIO_AF_I2C2);

    I2C_DeInit(HMC5883L_I2C);
    i2c.I2C_Mode = I2C_Mode_I2C;
    i2c.I2C_DutyCycle = I2C_DutyCycle_2;
    i2c.I2C_OwnAddress1 = 0;
    i2c.I2C_Ack = I2C_Ack_Enable;
    i2c.I2C_AcknowledgedAddress = I2C_AcknowledgedAddress_7bit;
    i2c.I2C_ClockSpeed = 400000;
    I2C_Init(HMC5883L_I2C, &i2c);
    I2C_Cmd(HMC5883L_I2C, ENABLE);

    if (HMC_ReadRegs(HMC_REG_ID_A, id, 3)) return 1;
    if (id[0] != 'H' || id[1] != '4' || id[2] != '3') return 2;
    if (HMC_WriteReg(HMC_REG_CONFIG_A, 0x70)) return 3;
    if (HMC_WriteReg(HMC_REG_CONFIG_B, 0x20)) return 3;
    if (HMC_WriteReg(HMC_REG_MODE, 0x00)) return 3;
    s_data.online = 1;
    return 0;
}

uint8_t HMC5883L_Read(void)
{
    uint8_t buf[6];
    float x;
    float y;
    float heading;

    if (HMC_ReadRegs(HMC_REG_DATA_X_H, buf, 6))
    {
        s_data.errors++;
        if (s_data.errors > 5) s_data.online = 0;
        return 1;
    }

    s_data.rawX = (int16_t)((buf[0] << 8) | buf[1]);
    s_data.rawZ = (int16_t)((buf[2] << 8) | buf[3]);
    s_data.rawY = (int16_t)((buf[4] << 8) | buf[5]);
    x = (s_data.rawX - s_offsetX) * s_scaleX;
    y = (s_data.rawY - s_offsetY) * s_scaleY;
    s_data.xuT = x * HMC_LSB_TO_UT;
    s_data.yuT = y * HMC_LSB_TO_UT;
    s_data.zuT = s_data.rawZ * HMC_LSB_TO_UT;
    heading = atan2f(y, x) * 57.2957795131f;
    if (heading < 0) heading += 360.0f;
    s_data.heading = heading;
    s_data.samples++;
    s_data.errors = 0;
    s_data.online = 1;
    return 0;
}

HMC5883L_DataTypeDef *HMC5883L_GetData(void)
{
    return &s_data;
}

void HMC5883L_SetCalibration(float offsetX, float offsetY, float scaleX, float scaleY)
{
    s_offsetX = offsetX;
    s_offsetY = offsetY;
    s_scaleX = (scaleX == 0.0f) ? 1.0f : scaleX;
    s_scaleY = (scaleY == 0.0f) ? 1.0f : scaleY;
}
