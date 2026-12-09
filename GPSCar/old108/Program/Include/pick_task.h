#ifndef __PICK_TASK_H
#define __PICK_TASK_H

#include "stm32f4xx.h"

typedef enum
{
    PICK_STATE_IDLE = 0,
    PICK_STATE_SEARCHING,
    PICK_STATE_ALIGNING,
    PICK_STATE_AUTHORIZED,
    PICK_STATE_PICKING,
    PICK_STATE_SINGLE_DONE,
    PICK_STATE_COMPLETE_WAIT,
    PICK_STATE_RETURNING,
    PICK_STATE_RX_ONLY,
    PICK_STATE_ERROR
} PickTask_State_TypeDef;

typedef struct
{
    uint8_t active;
    uint8_t state;
    uint8_t type;
    uint8_t nums;
    uint8_t flags;
    uint8_t done;
    uint8_t armFlags;
    uint32_t startedMs;
    uint32_t completeMs;
} PickTask_Status_TypeDef;

void PickTask_Init(void);
uint8_t PickTask_Start(uint8_t type, uint8_t nums, uint8_t flags); /* 0 reject, 1 start, 2 duplicate */
void PickTask_Process(uint32_t now);
void PickTask_EspOverride(void);
const PickTask_Status_TypeDef *PickTask_GetStatus(void);
const char *PickTask_GetStateName(void);

#endif
