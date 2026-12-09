#include <stdio.h>
#include <string.h>
#include "task_lxp.h"
#include "car.h"
#include "encoder.h"
#include "menu.h"

static int failed;
static int16_t targets[MOTOR_NUM];
static int32_t totals[MOTOR_NUM];
static int16_t posted[MOTOR_NUM];
static uint32_t nowMs;
static uint8_t estop;
static uint8_t ledToggles;
WorkMode_TypeDef g_mode = MODE_IDLE;
#define CHECK(c) do { if (c) printf("PASS %s\n", #c); else { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); failed++; } } while (0)

int16_t Car_GetTarget(uint8_t id) { return id < MOTOR_NUM ? targets[id] : 0; }
int32_t Encoder_GetTotal(uint8_t id) { return id < MOTOR_NUM ? totals[id] : 0; }
uint32_t Get_Ms(void) { return nowMs; }
uint8_t Estop_IsActive(void) { return estop; }
void Car_Stop(void) { memset(targets, 0, sizeof(targets)); }
void Car_PostWheels(uint8_t src, const int16_t *w)
{
    CHECK(src == CAR_SRC_SPECIAL);
    memcpy(posted, w, sizeof(posted));
}
void App_SetMode(WorkMode_TypeDef mode)
{
    Car_Stop();
    g_mode = mode;
}

#include "../Program/Source/task_lxp.c"
#include "../Program/Source/lanyacon.c"

void Car_PostLR(uint8_t src, int16_t left, int16_t right)
{
    CHECK(src == CAR_SRC_MANUAL);
    targets[0] = targets[1] = left;
    targets[2] = targets[3] = right;
}
void CarLED_Toggle(uint8_t id) { ledToggles++; }

static void FeedFrame(uint8_t x, uint8_t y, uint8_t key)
{
    CHECK(LanyaCon_Feed(LANYA_FRAME_HEAD) == 1);
    CHECK(LanyaCon_Feed(x) == 1);
    CHECK(LanyaCon_Feed(y) == 1);
    CHECK(LanyaCon_Feed(key) == 1);
    CHECK(LanyaCon_Feed(LANYA_FRAME_TAIL) == 1);
}

static void Record(const int16_t *command, const int32_t *delta, uint8_t samples)
{
    uint8_t i;
    uint8_t j;
    memcpy(targets, command, sizeof(targets));
    for (i = 0; i < samples; i++)
    {
        for (j = 0; j < MOTOR_NUM; j++) totals[j] += delta[j];
        nowMs += 20;
        SpecialTask_Task(nowMs);
    }
}

static void Return(const int32_t *delta, uint8_t samples)
{
    uint8_t i;
    uint8_t j;
    for (i = 0; i < samples; i++)
    {
        for (j = 0; j < MOTOR_NUM; j++) totals[j] += delta[j];
        nowMs += 20;
        SpecialTask_Task(nowMs);
    }
}

int main(void)
{
    const int16_t forward[4] = {30, 30, 30, 30};
    const int16_t turn[4] = {20, 20, -20, -20};
    const int32_t forwardTicks[4] = {10, 10, 10, 10};
    const int32_t turnTicks[4] = {4, 4, -4, -4};
    const int32_t undoTurnTicks[4] = {-4, -4, 4, 4};
    const int32_t undoForwardTicks[4] = {-10, -10, -10, -10};
    const SpecialTask_Status_TypeDef *status = SpecialTask_GetStatus();

    CHECK(SpecialTask_OnBluetoothKey(4) == 0);
    CHECK(SpecialTask_GetCount() == 1 && !strcmp(SpecialTask_GetName(1), "BT route return"));
    CHECK(SpecialTask_Start(1) == 1 && status->active && g_mode == MODE_MANUAL);
    Record(forward, forwardTicks, 5);
    CHECK(status->segments == 1 && s_route[0].ticks[0] == 50);
    Record(turn, turnTicks, 5);
    CHECK(status->segments == 2 && s_route[1].ticks[0] == 20 && s_route[1].ticks[2] == -20);
    CHECK(SpecialTask_OnBluetoothKey(4) == 1 && g_mode == MODE_RETURN && status->state == TASK_STATE_RETURNING);
    CHECK(SpecialTask_OnBluetoothKey(4) == 1 && s_returnPending == 1);
    SpecialTask_Task(nowMs += 20);
    CHECK(status->remaining == 2 && posted[0] == -20 && posted[2] == 20);
    Return(undoTurnTicks, 5);
    CHECK(status->remaining == 1 && status->returnedSegments == 1 && posted[0] == -TASK_RETURN_SPEED);
    Return(undoForwardTicks, 5);
    CHECK(status->state == TASK_STATE_DONE && g_mode == MODE_MANUAL && status->returnedSegments == 2 && status->remaining == 0);

    memcpy(targets, forward, sizeof(targets));
    SpecialTask_Task(nowMs += 20);
    CHECK(status->state == TASK_STATE_RECORDING && status->segments == 0);
    CHECK(SpecialTask_OnBluetoothKey(4) == 1);
    SpecialTask_Task(nowMs += 20);
    CHECK(status->state == TASK_STATE_RECORDING && status->segments == 0 && g_mode == MODE_MANUAL);
    g_mode = MODE_IDLE;
    SpecialTask_Task(nowMs += 20);
    CHECK(!status->active && status->state == TASK_STATE_IDLE);
    CHECK(SpecialTask_Start(0) == 0 && SpecialTask_Start(2) == 0);

    SpecialTask_Start(1);
    Record(forward, forwardTicks, 5);
    SpecialTask_OnBluetoothKey(4);
    SpecialTask_Task(nowMs += 20);
    nowMs += 1500;
    SpecialTask_Task(nowMs);
    CHECK(status->state == TASK_STATE_DONE && status->timeouts == 1 && g_mode == MODE_MANUAL);

    SpecialTask_Start(1);
    FeedFrame(128, 0, 0);
    CHECK(targets[0] == 60 && targets[1] == 60 && targets[2] == 60 && targets[3] == 60);
    Record(forward, forwardTicks, 5);
    FeedFrame(128, 128, 4);
    CHECK(LanyaCon_GetData()->x == 128 && LanyaCon_GetData()->y == 128 &&
          LanyaCon_GetData()->button == 4 && LanyaCon_GetData()->online);
    CHECK(g_mode == MODE_RETURN && status->state == TASK_STATE_RETURNING);
    CHECK(ledToggles == 0);

    App_SetMode(MODE_IDLE);
    SpecialTask_Task(nowMs += 20);
    g_mode = MODE_MANUAL;
    FeedFrame(128, 0, 0);
    CHECK(targets[0] == 60 && targets[3] == 60);
    FeedFrame(128, 128, 1);
    CHECK(targets[0] == 0 && targets[1] == 0 && targets[2] == 0 && targets[3] == 0);
    CHECK(LanyaCon_GetData()->button == 1 && ledToggles == 0);
    printf("SPECIAL RESULT: %s\n", failed ? "FAIL" : "PASS");
    return failed ? 1 : 0;
}
