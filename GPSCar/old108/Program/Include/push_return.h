#ifndef __PUSH_RETURN_H
#define __PUSH_RETURN_H

#include "stm32f4xx.h"

#define PUSH_RETURN_IDLE_STABLE_MS       2000
#define PUSH_RETURN_PUSHED_STABLE_MS     600
#define PUSH_RETURN_DRIFT_STABLE_MS      1000
#define PUSH_RETURN_ARRIVED_STABLE_MS    600
#define PUSH_RETURN_NOTICE_MS            8000
#define PUSH_RETURN_TIMEOUT_MS           20000
#define PUSH_RETURN_COMMAND_GRACE_MS     120
#define PUSH_RETURN_WRONG_WAY_MS         400

#define PUSH_RETURN_TRIGGER_CM           12.0f
#define PUSH_RETURN_DRIFT_CM             5.0f
#define PUSH_RETURN_WRONG_WAY_CM         3.0f
#define PUSH_RETURN_TICKS_PER_CM         60.0f
#define PUSH_RETURN_ARRIVED_TICKS        180
#define PUSH_RETURN_RESUME_TICKS         240
#define PUSH_RETURN_STEP_TICKS           12
#define PUSH_RETURN_ENCODER_MOVING       5
#define PUSH_RETURN_MAX_SPEED            18
#define PUSH_RETURN_MIN_SPEED            7
#define PUSH_RETURN_SPEED_PER_CM         0.7f
#define PUSH_RETURN_ROTATION_GAIN        0.35f
#define PUSH_RETURN_ROTATION_DEAD_TICKS  120.0f

typedef enum
{
    PUSH_RETURN_WAIT = 0,
    PUSH_RETURN_ARMED,
    PUSH_RETURN_PUSHED,
    PUSH_RETURN_RETURNING,
    PUSH_RETURN_DONE,
    PUSH_RETURN_CHECK,
    PUSH_RETURN_ABORT
} PushReturnState_TypeDef;

typedef enum
{
    PUSH_RETURN_REASON_NONE = 0,
    PUSH_RETURN_REASON_MANUAL,
    PUSH_RETURN_REASON_STOPPED,
    PUSH_RETURN_REASON_MODE,
    PUSH_RETURN_REASON_ESTOP,
    PUSH_RETURN_REASON_SPECIAL,
    PUSH_RETURN_REASON_TEST,
    PUSH_RETURN_REASON_TIMEOUT,
    PUSH_RETURN_REASON_DIRECTION
} PushReturnReason_TypeDef;

typedef struct
{
    float distanceCm;
    uint32_t errorTicks;
    uint16_t triggers;
    uint16_t completions;
    uint8_t state;
    uint8_t reason;
} PushReturn_Status_TypeDef;

void PushReturn_Task(uint32_t now);
const PushReturn_Status_TypeDef *PushReturn_GetStatus(void);
const char *PushReturn_GetStateName(uint8_t state);
const char *PushReturn_GetReasonName(uint8_t reason);

#endif
