#ifndef _GPS_H
#define _GPS_H
#include "stm32f4xx.h"

#define GPS_BaudRate 115200
#define GPS_USART USART6
#define GPS_USART_CLK RCC_APB2Periph_USART6
#define GPS_IRQn USART6_IRQn
#define GPS_GPIO_CLK RCC_AHB1Periph_GPIOG
#define GPS_AF GPIO_AF_USART6
#define GPS_TX_PORT GPIOG
#define GPS_TX_PIN GPIO_Pin_14
#define GPS_TX_PINSRC GPIO_PinSource14
#define GPS_RX_PORT GPIOG
#define GPS_RX_PIN GPIO_Pin_9
#define GPS_RX_PINSRC GPIO_PinSource9
#define GPS_DMA_CLK RCC_AHB1Periph_DMA2
#define GPS_DMA_STREAM DMA2_Stream2
#define GPS_DMA_CHANNEL DMA_Channel_5
#define GPS_DMA_BUF_SIZE 1024
#define GPS_LINE_BUF_SIZE 96
#define GPS_LINE_QUEUE 10
#define GPS_PARSE_BURST 4

typedef struct
{
    uint8_t valid, fixQuality, satellites;
    float hdop, latitude, longitude;
    int32_t latE7, lonE7;
    float altitude, speedKnots, speedKmh, course;
    uint8_t hour, minute, second, day, month;
    uint16_t year;
    volatile uint8_t updated, fixUpdated;
} GPS_DataTypeDef;

void GPS_Init(void);
uint8_t GPS_Process(void);
GPS_DataTypeDef *GPS_GetData(void);
void GPS_SendString(char *str);
uint16_t GPS_GetQueueDropped(void);
uint32_t GPS_GetRmcCount(void);
uint32_t GPS_GetGgaCount(void);
uint32_t GPS_GetChecksumErrors(void);
const char *GPS_GetLastGGA(void);
const char *GPS_GetLastRMC(void);
const char *GPS_GetTalker(void);
#endif
