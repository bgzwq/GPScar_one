#ifndef __TASK_LXP_H
#define __TASK_LXP_H

#include "stm32f4xx.h"

#define TASK_ROUTE_CAPACITY          256
#define TASK_SAMPLE_INTERVAL_MS      100
#define TASK_CONTROL_PERIOD_MS       20
#define TASK_RETURN_SPEED            20
#define TASK_MIN_SEGMENT_TICKS       3
#define TASK_RETURN_TIMEOUT_FACTOR   3
#define TASK_RETURN_TIMEOUT_EXTRA_MS 800
#define TASK_STALL_MS                700
#define TASK_PROGRESS_TICKS          1
#define TASK_SLIP_WINDOW_MS          100
#define TASK_SLIP_CONFIRM_MS         300
#define TASK_SLIP_MIN_TOTAL_TICKS    60
#define TASK_SLIP_MIN_RESIDUAL_TICKS 30
#define TASK_SLIP_RESIDUAL_PERCENT   70
#define TASK_MAP_RETURN_SPEED        32
#define TASK_MAP_TURN_SPEED          36
#define TASK_MAP_SLOW_SPEED          24
#define TASK_MAP_MIN_DRIVE_SPEED     18
#define TASK_MAP_SLOW_DISTANCE_CM    12.0f
#define TASK_MAP_WAYPOINT_CM         3.0f
#define TASK_MAP_CENTER_CM           3.0f
#define TASK_MAP_TURN_DEG            55.0f
#define TASK_MAP_OBSTACLE_DEG        75.0f
#define TASK_MAP_STEER_GAIN          0.35f
#define TASK_MAP_OBSTACLE_MM         350
#define TASK_MAP_OBSTACLE_WAIT_MS    500
#define TASK_MAP_LIDAR_WAIT_MS       5000

typedef enum
{
    TASK_STATE_IDLE = 0,
    TASK_STATE_RECORDING,
    TASK_STATE_RETURNING,
    TASK_STATE_DONE,
    TASK_STATE_FULL,
    TASK_STATE_STOPPED,
    TASK_STATE_ABORTED,
    TASK_STATE_ERROR
} SpecialTaskState_TypeDef;

typedef enum
{
    TASK_FAULT_NONE = 0,
    TASK_FAULT_TIMEOUT,
    TASK_FAULT_SLIP,
    TASK_FAULT_BLOCK,
    TASK_FAULT_NO_MAP,
    TASK_FAULT_NO_ROUTE,
    TASK_FAULT_NO_PATH,
    TASK_FAULT_CROSS,
    TASK_FAULT_LIDAR,
    TASK_FAULT_POSE
} SpecialTaskFault_TypeDef;

typedef struct
{
    uint8_t active;
    uint8_t taskId;
    SpecialTaskState_TypeDef state;
    uint8_t fault;
    uint16_t segments;
    uint16_t remaining;
    uint32_t returnedSegments;
    uint32_t timeouts;
    uint16_t targetMap;
    uint16_t nextMap;
    uint16_t pathIndex;
    uint16_t pathCount;
    uint16_t mapHops;
} SpecialTask_Status_TypeDef;

extern uint8_t g_task_lxp;

uint8_t SpecialTask_GetCount(void);
const char *SpecialTask_GetName(uint8_t taskId);
const char *SpecialTask_GetStateName(void);
const char *SpecialTask_GetPrompt(void);
const SpecialTask_Status_TypeDef *SpecialTask_GetStatus(void);
uint8_t SpecialTask_Select(uint8_t taskId);
uint8_t SpecialTask_Start(uint8_t taskId);
uint8_t SpecialTask_OnBluetoothKey(uint8_t keyCode);
void SpecialTask_Task(uint32_t now);
void SpecialTask_Stop(void);

#endif
