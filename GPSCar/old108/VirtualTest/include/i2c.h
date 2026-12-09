#ifndef VIRTUAL_I2C_H
#define VIRTUAL_I2C_H
#include "stm32f4xx.h"
typedef struct { int GPIO_Mode, GPIO_OType, GPIO_PuPd, GPIO_Speed, GPIO_Pin; } GPIO_InitTypeDef;
typedef struct { int I2C_Mode, I2C_DutyCycle, I2C_OwnAddress1, I2C_Ack, I2C_AcknowledgedAddress, I2C_ClockSpeed; } I2C_InitTypeDef;
typedef struct { int dummy; } I2C_TypeDef;
static I2C_TypeDef i2c2;
static uint8_t i2cRegisters[16];
static uint8_t i2cRegister;
static uint8_t i2cRxIndex;
static uint8_t i2cTxCount;
static uint8_t i2cBusy;
#define I2C2 (&i2c2)
#define GPIOB 0
#define RCC_AHB1Periph_GPIOB 1
#define RCC_APB1Periph_I2C2 2
#define GPIO_Mode_AF 0
#define GPIO_OType_OD 1
#define GPIO_PuPd_UP 0
#define GPIO_Speed_100MHz 1
#define GPIO_Pin_10 10
#define GPIO_Pin_11 11
#define GPIO_PinSource10 10
#define GPIO_PinSource11 11
#define GPIO_AF_I2C2 4
#define I2C_Mode_I2C 0
#define I2C_DutyCycle_2 0
#define I2C_Ack_Enable 1
#define I2C_AcknowledgedAddress_7bit 0
#define I2C_Direction_Transmitter 0
#define I2C_Direction_Receiver 1
#define I2C_FLAG_BUSY 1
#define I2C_EVENT_MASTER_MODE_SELECT 2
#define I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED 3
#define I2C_EVENT_MASTER_BYTE_TRANSMITTED 4
#define I2C_EVENT_MASTER_RECEIVER_MODE_SELECTED 5
#define I2C_EVENT_MASTER_BYTE_RECEIVED 6
#define SUCCESS 1
static inline void RCC_AHB1PeriphClockCmd(int a, int b) {(void)a;(void)b;}
static inline void RCC_APB1PeriphClockCmd(int a, int b) {(void)a;(void)b;}
static inline void GPIO_Init(int a, GPIO_InitTypeDef *b) {(void)a;(void)b;}
static inline void GPIO_PinAFConfig(int a, int b, int c) {(void)a;(void)b;(void)c;}
static inline void I2C_DeInit(I2C_TypeDef *a) {(void)a;}
static inline void I2C_Init(I2C_TypeDef *a, I2C_InitTypeDef *b) {(void)a;(void)b;}
static inline void I2C_Cmd(I2C_TypeDef *a, int b) {(void)a;(void)b;}
static inline int I2C_CheckEvent(I2C_TypeDef *a, uint32_t b) {(void)a;(void)b;return SUCCESS;}
static inline FlagStatus I2C_GetFlagStatus(I2C_TypeDef *a, uint32_t b) {(void)a;return b==I2C_FLAG_BUSY&&i2cBusy?SET:RESET;}
static inline void I2C_GenerateSTART(I2C_TypeDef *a, int b) {(void)a;(void)b;}
static inline void I2C_GenerateSTOP(I2C_TypeDef *a, int b) {(void)a;(void)b;}
static inline void I2C_Send7bitAddress(I2C_TypeDef *a, uint8_t b, uint8_t c) {(void)a;(void)b;i2cTxCount=0;if(c==I2C_Direction_Receiver)i2cRxIndex=0;}
static inline void I2C_SendData(I2C_TypeDef *a, uint8_t b) {(void)a;if(i2cTxCount++==0)i2cRegister=b;else i2cRegisters[i2cRegister]=b;}
static inline uint8_t I2C_ReceiveData(I2C_TypeDef *a) {(void)a;return i2cRegisters[i2cRegister+i2cRxIndex++];}
static inline void I2C_AcknowledgeConfig(I2C_TypeDef *a, int b) {(void)a;(void)b;}
#endif
