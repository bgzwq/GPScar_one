#ifndef __TIMER_H
#define __TIMER_H
#include "stm32f4xx.h"
uint32_t Get_Ms(void);
typedef struct { int GPIO_Mode, GPIO_OType, GPIO_PuPd, GPIO_Speed, GPIO_Pin; } GPIO_InitTypeDef;
typedef struct { int USART_BaudRate, USART_WordLength, USART_StopBits, USART_Parity, USART_Mode, USART_HardwareFlowControl; } USART_InitTypeDef;
typedef struct { int DMA_Channel, DMA_DIR, DMA_BufferSize, DMA_PeripheralInc, DMA_MemoryInc, DMA_PeripheralDataSize, DMA_MemoryDataSize, DMA_Mode, DMA_Priority, DMA_FIFOMode, DMA_FIFOThreshold, DMA_MemoryBurst, DMA_PeripheralBurst; uint32_t DMA_PeripheralBaseAddr, DMA_Memory0BaseAddr; } DMA_InitTypeDef;
typedef struct { int NVIC_IRQChannel, NVIC_IRQChannelPreemptionPriority, NVIC_IRQChannelSubPriority, NVIC_IRQChannelCmd; } NVIC_InitTypeDef;
typedef struct { int TIM_Prescaler, TIM_CounterMode, TIM_Period, TIM_ClockDivision, TIM_RepetitionCounter; } TIM_TimeBaseInitTypeDef;
typedef struct { int TIM_OCMode, TIM_OutputState, TIM_OutputNState, TIM_Pulse, TIM_OCPolarity, TIM_OCNPolarity, TIM_OCIdleState, TIM_OCNIdleState; } TIM_OCInitTypeDef;
typedef struct { uint32_t DR; } USART_TypeDef;
typedef struct { int dummy; } TIM_TypeDef;
#ifndef LIDAR_DMA_SIZE
#define LIDAR_DMA_SIZE 1024
#endif
static USART_TypeDef usart1 __attribute__((unused));
static USART_TypeDef usart2 __attribute__((unused));
static USART_TypeDef usart3 __attribute__((unused));
static USART_TypeDef usart6 __attribute__((unused));
static TIM_TypeDef tim9 __attribute__((unused));
static uint16_t dma1Stream1Counter = LIDAR_DMA_SIZE;
static uint16_t gpsDmaCounter = 1024;
static uint16_t tim9Compare1;
static uint8_t testUsartRx[4];
static uint8_t testUsartTx[4][256];
static uint16_t testUsartTxLen[4];
static uint32_t testUsartBaud[4];
#define USART1 (&usart1)
#define USART2 (&usart2)
#define USART3 (&usart3)
#define USART6 (&usart6)
#define TIM9 (&tim9)
#define RCC_AHB1Periph_GPIOD 1
#define RCC_AHB1Periph_DMA1 2
#define RCC_AHB1Periph_GPIOE 4
#define RCC_AHB1Periph_GPIOG 8
#define RCC_AHB1Periph_DMA2 16
#define RCC_APB1Periph_USART2 2
#define RCC_APB1Periph_USART3 4
#define RCC_APB2Periph_TIM9 8
#define RCC_APB2Periph_USART6 16
#define RCC_AHB1Periph_GPIOB 32
#define GPIO_Mode_AF 0
#define GPIO_Mode_IN 1
#define GPIO_Mode_OUT 2
#define GPIO_OType_PP 0
#define GPIO_PuPd_UP 0
#define GPIO_PuPd_NOPULL 1
#define GPIO_Speed_50MHz 0
#define GPIO_Speed_100MHz 1
#define GPIO_Pin_0 0x0001
#define GPIO_Pin_1 0x0002
#define GPIO_Pin_4 0x0010
#define GPIO_Pin_5 5
#define GPIO_Pin_6 6
#define GPIO_Pin_8 8
#define GPIO_Pin_9 9
#define GPIO_Pin_14 14
#define GPIOD 0
#define GPIOE 1
#define GPIOG 2
#define GPIOB 3
static uint16_t testGpioOutput[4];
static uint16_t testGpioInput[4];
#define GPIO_PinSource5 5
#define GPIO_PinSource6 6
#define GPIO_PinSource8 8
#define GPIO_PinSource9 9
#define GPIO_PinSource14 14
#define GPIO_AF_USART2 7
#define GPIO_AF_USART3 7
#define GPIO_AF_USART6 8
#define GPIO_AF_TIM9 3
#define USART_WordLength_8b 0
#define USART_StopBits_1 0
#define USART_Parity_No 0
#define USART_Mode_Rx 1
#define USART_Mode_Tx 2
#define USART_HardwareFlowControl_None 0
#define USART_FLAG_TXE 0x80
#define DMA1_Stream1 0
#define DMA2_Stream2 2
#define DMA_Channel_4 4
#define DMA_Channel_5 5
#define DMA_DIR_PeripheralToMemory 0
#define DMA_PeripheralInc_Disable 0
#define DMA_MemoryInc_Enable 1
#define DMA_PeripheralDataSize_Byte 0
#define DMA_MemoryDataSize_Byte 0
#define DMA_Mode_Circular 1
#define DMA_Priority_High 1
#define DMA_Priority_VeryHigh 2
#define DMA_FIFOMode_Disable 0
#define DMA_FIFOThreshold_Full 0
#define DMA_MemoryBurst_Single 0
#define DMA_PeripheralBurst_Single 0
#define USART_DMAReq_Rx 1
#define USART_IT_IDLE 1
#define USART_IT_RXNE 2
#define USART1_IRQn 1
#define USART2_IRQn 2
#define USART3_IRQn 3
#define USART6_IRQn 6
#define TIM_CounterMode_Up 0
#define TIM_CKD_DIV1 0
#define TIM_OCMode_PWM1 6
#define TIM_OutputState_Enable 1
#define TIM_OutputNState_Disable 0
#define TIM_OCPolarity_High 0
#define TIM_OCNPolarity_High 0
#define TIM_OCIdleState_Reset 0
#define TIM_OCNIdleState_Reset 0
#define TIM_OCPreload_Enable 1
static inline void RCC_AHB1PeriphClockCmd(int a, int b) {(void)a;(void)b;}
static inline void RCC_APB1PeriphClockCmd(int a, int b) {(void)a;(void)b;}
static inline void RCC_APB2PeriphClockCmd(int a, int b) {(void)a;(void)b;}
static inline void GPIO_Init(int a, GPIO_InitTypeDef *b) {(void)a;(void)b;}
static inline void GPIO_SetBits(int port, uint16_t pin) { testGpioOutput[port] |= pin; }
static inline void GPIO_ResetBits(int port, uint16_t pin) { testGpioOutput[port] &= (uint16_t)~pin; }
static inline uint8_t GPIO_ReadInputDataBit(int port, uint16_t pin) { return (testGpioInput[port] & pin) ? 1 : 0; }
#define Bit_RESET 0
#define Bit_SET 1
static inline void GPIO_PinAFConfig(int a, int b, int c) {(void)a;(void)b;(void)c;}
static inline uint8_t TestUsartIndex(USART_TypeDef *a);
static inline void USART_Init(USART_TypeDef *a, USART_InitTypeDef *b) { testUsartBaud[TestUsartIndex(a)] = b->USART_BaudRate; }
static inline void DMA_DeInit(int a) {(void)a;}
static inline int DMA_GetCmdStatus(int a) {(void)a;return DISABLE;}
static inline void DMA_Init(int a, DMA_InitTypeDef *b) {(void)a;(void)b;}
static inline void DMA_Cmd(int a, int b) {(void)a;(void)b;}
static inline void USART_DMACmd(USART_TypeDef *a, int b, int c) {(void)a;(void)b;(void)c;}
static inline void USART_ITConfig(USART_TypeDef *a, int b, int c) {(void)a;(void)b;(void)c;}
static inline void NVIC_Init(NVIC_InitTypeDef *a) {(void)a;}
static inline void USART_Cmd(USART_TypeDef *a, int b) {(void)a;(void)b;}
static inline uint16_t DMA_GetCurrDataCounter(int a) { return a == DMA2_Stream2 ? gpsDmaCounter : dma1Stream1Counter; }
static inline FlagStatus USART_GetFlagStatus(USART_TypeDef *a, int b) {(void)a;(void)b;return SET;}
static inline uint8_t TestUsartIndex(USART_TypeDef *a) { return a == &usart1 ? 0 : a == &usart2 ? 1 : a == &usart3 ? 2 : 3; }
static inline void USART_SendData(USART_TypeDef *a, uint16_t b)
{
    uint8_t i = TestUsartIndex(a);
    if (testUsartTxLen[i] < sizeof(testUsartTx[i])) testUsartTx[i][testUsartTxLen[i]++] = (uint8_t)b;
}
static inline ITStatus USART_GetITStatus(USART_TypeDef *a, int b)
{
    (void)b;
    return TestUsartIndex(a) < 2 ? SET : RESET;
}
static inline uint16_t USART_ReceiveData(USART_TypeDef *a) { return testUsartRx[TestUsartIndex(a)]; }
static inline void TIM_TimeBaseInit(TIM_TypeDef *a, TIM_TimeBaseInitTypeDef *b) {(void)a;(void)b;}
static inline void TIM_OC1Init(TIM_TypeDef *a, TIM_OCInitTypeDef *b) {(void)a;(void)b;}
static inline void TIM_OC1PreloadConfig(TIM_TypeDef *a, int b) {(void)a;(void)b;}
static inline void TIM_ARRPreloadConfig(TIM_TypeDef *a, int b) {(void)a;(void)b;}
static inline void TIM_Cmd(TIM_TypeDef *a, int b) {(void)a;(void)b;}
static inline void TIM_SetCompare1(TIM_TypeDef *a, uint16_t b) {(void)a;tim9Compare1=b;}
#endif
