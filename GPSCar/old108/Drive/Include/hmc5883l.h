#ifndef __HMC5883L_H
#define __HMC5883L_H

#include "stm32f4xx.h"

#define HMC5883L_I2C             I2C2
#define HMC5883L_I2C_CLK         RCC_APB1Periph_I2C2
#define HMC5883L_GPIO_CLK        RCC_AHB1Periph_GPIOB
#define HMC5883L_SCL_PIN         GPIO_Pin_10
#define HMC5883L_SDA_PIN         GPIO_Pin_11
#define HMC5883L_SCL_PINSRC      GPIO_PinSource10
#define HMC5883L_SDA_PINSRC      GPIO_PinSource11
#define HMC5883L_ADDR            0x1E

typedef struct
{
    int16_t rawX;
    int16_t rawY;
    int16_t rawZ;
    float xuT;
    float yuT;
    float zuT;
    float heading;
    uint8_t online;
    uint32_t samples;
    uint32_t errors;
} HMC5883L_DataTypeDef;

uint8_t HMC5883L_Init(void);
uint8_t HMC5883L_Read(void);
HMC5883L_DataTypeDef *HMC5883L_GetData(void);
void HMC5883L_SetCalibration(float offsetX, float offsetY, float scaleX, float scaleY);

#endif
