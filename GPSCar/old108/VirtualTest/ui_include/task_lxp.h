#include "ui_stubs.h"
#define TASK_ROUTE_CAPACITY 256
#define TASK_RETURN_SPEED 24
typedef enum { TASK_STATE_IDLE = 0, TASK_STATE_RECORDING, TASK_STATE_RETURNING, TASK_STATE_DONE, TASK_STATE_FULL } SpecialTaskState_TypeDef;
typedef struct { uint8_t active, taskId; SpecialTaskState_TypeDef state; uint16_t segments, remaining; uint32_t returnedSegments, timeouts; } SpecialTask_Status_TypeDef;
extern uint8_t g_task_lxp;
uint8_t SpecialTask_GetCount(void);
const char *SpecialTask_GetName(uint8_t);
const char *SpecialTask_GetStateName(void);
const SpecialTask_Status_TypeDef *SpecialTask_GetStatus(void);
uint8_t SpecialTask_Select(uint8_t);
uint8_t SpecialTask_Start(uint8_t);
uint8_t SpecialTask_OnBluetoothKey(uint8_t);
void SpecialTask_Task(uint32_t);
void SpecialTask_Stop(void);
