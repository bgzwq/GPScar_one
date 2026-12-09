#ifndef __LIDAR_H
#define __LIDAR_H

#include "stm32f4xx.h"

#define LIDAR_SECTORS          360
#define LIDAR_DMA_SIZE         1024
#define LIDAR_BAUD_RATE        115200UL
#define LIDAR_DEFAULT_PWM      650
#define LIDAR_ARM_MASK_START_DEG 300
#define LIDAR_ARM_MASK_END_DEG   360
/* Fixed pillar at front-left (0deg=front, 90deg=left): masked out so it never
 * triggers obstacle avoidance. Covers 5..25 deg, same [start, end) convention. */
#define LIDAR_PILLAR_MASK_START_DEG 5
#define LIDAR_PILLAR_MASK_END_DEG   26

typedef struct
{
    uint16_t distanceMm[LIDAR_SECTORS];
    uint32_t nodes;
    uint32_t scans;
    uint32_t packets;
    uint32_t errors;
    uint32_t rxBytes;
    uint32_t lastRxMs;
    uint32_t lastPacketMs;
    uint16_t rpm;
    uint16_t motorPwm;
    uint16_t points;
    uint16_t lastFsa;
    uint16_t lastLsa;
    uint16_t lastChecksum;
    uint16_t lastCalculated;
    uint8_t lastCt;
    uint8_t lastLsn;
    uint8_t lastPacketOk;
    uint8_t motorOn;
    uint8_t online;
    uint8_t lastRx[8];
    uint8_t lastRxIndex;
} Lidar_DataTypeDef;

void Lidar_Init(void);
void Lidar_Process(uint32_t now);
Lidar_DataTypeDef *Lidar_GetData(void);
uint16_t Lidar_GetMinDistance(uint16_t center, uint16_t halfWidth);
void Lidar_SetMotorEnabled(uint8_t enabled);
void Lidar_SetMotorPwm(uint16_t perMille);
void Lidar_AdjustMotorPwm(int16_t delta);

#endif
