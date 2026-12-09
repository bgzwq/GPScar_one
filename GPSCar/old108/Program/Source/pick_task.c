#include "pick_task.h"
#include <string.h>

/* Pick orchestration used to run on the AF task frames and A6/26 arm replies.
 * Protocol v1 (7-byte A5 frames) defines only motion/ACK/STOPPED/RETURN, so
 * the chassis no longer drives a pick sequence: PickTask_Start always rejects
 * and the rest is an idle stub kept for the menu/host command interface.
 * Rebuild this module when the arm protocol grows a picking phase. */

static PickTask_Status_TypeDef s_pick;

void PickTask_Init(void)
{
    memset(&s_pick, 0, sizeof(s_pick));
    s_pick.state = PICK_STATE_IDLE;
}

uint8_t PickTask_Start(uint8_t type, uint8_t nums, uint8_t flags)
{
    (void)type;
    (void)nums;
    (void)flags;
    return 0;
}

void PickTask_Process(uint32_t now)
{
    (void)now;
}

void PickTask_EspOverride(void)
{
}

const PickTask_Status_TypeDef *PickTask_GetStatus(void)
{
    return &s_pick;
}

const char *PickTask_GetStateName(void)
{
    return "IDLE";
}
