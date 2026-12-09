#include "push_return.h"
#include "car.h"
#include "encoder.h"
#include "estop.h"
#include "menu.h"
#include "task_lxp.h"
#include <stdio.h>

static const int8_t s_encoderSign[MOTOR_NUM] = { -1, 1, 1, -1 };
static PushReturn_Status_TypeDef s_status;
static int32_t s_anchor[MOTOR_NUM];
static int32_t s_previous[MOTOR_NUM];
static uint32_t s_lastMoveMs;
static uint32_t s_stateMs;
static uint32_t s_returnMs;
static uint32_t s_arrivedMs;
static uint32_t s_progressMs;
static float s_bestDistanceCm;
static uint8_t s_anchorValid;
static uint8_t s_finishing;

static uint32_t PushReturn_AbsTicks(int32_t value)
{
    return value < 0 ? (uint32_t)(-value) : (uint32_t)value;
}

static float PushReturn_ReadError(int32_t *error, uint32_t *maxTicks)
{
    float total = 0.0f;
    uint32_t maximum = 0;
    uint8_t i;

    for (i = 0; i < MOTOR_NUM; i++)
    {
        uint32_t absolute;
        error[i] = s_anchor[i] - Encoder_GetTotal(i);
        absolute = PushReturn_AbsTicks(error[i]);
        total += absolute;
        if (absolute > maximum) maximum = absolute;
    }
    *maxTicks = maximum;
    s_status.errorTicks = maximum;
    return total / ((float)MOTOR_NUM * PUSH_RETURN_TICKS_PER_CM);
}

static void PushReturn_CaptureAnchor(uint32_t now)
{
    uint8_t i;
    for (i = 0; i < MOTOR_NUM; i++)
    {
        s_anchor[i] = Encoder_GetTotal(i);
        s_previous[i] = s_anchor[i];
    }
    s_anchorValid = 1;
    s_lastMoveMs = now;
    s_finishing = 0;
    s_status.state = PUSH_RETURN_ARMED;
    s_status.reason = PUSH_RETURN_REASON_NONE;
    s_status.distanceCm = 0.0f;
    s_status.errorTicks = 0;
}

static void PushReturn_Reset(uint32_t now)
{
    s_anchorValid = 0;
    s_finishing = 0;
    s_status.state = PUSH_RETURN_WAIT;
    s_status.reason = PUSH_RETURN_REASON_NONE;
    s_status.distanceCm = 0.0f;
    s_status.errorTicks = 0;
    s_lastMoveMs = now;
}

static void PushReturn_Terminal(uint8_t state, uint8_t reason, uint32_t now, uint8_t brake)
{
    s_status.state = state;
    s_status.reason = reason;
    s_stateMs = now;
    s_finishing = 0;
    if (brake) Car_PostBrake(CAR_SRC_AUTO_RETURN);
    printf("[PUSH] %s: %s, distance=%u cm, error=%lu ticks\r\n",
           PushReturn_GetStateName(state), PushReturn_GetReasonName(reason),
           (unsigned)(s_status.distanceCm + 0.5f), (unsigned long)s_status.errorTicks);
}

static void PushReturn_UpdateMotion(uint32_t now)
{
    uint8_t i;
    for (i = 0; i < MOTOR_NUM; i++)
    {
        int32_t current = Encoder_GetTotal(i);
        int32_t delta = current - s_previous[i];
        int16_t speed = Car_GetSpeed(i);
        if (PushReturn_AbsTicks(delta) >= PUSH_RETURN_STEP_TICKS ||
            speed >= PUSH_RETURN_ENCODER_MOVING || speed <= -PUSH_RETURN_ENCODER_MOVING)
            s_lastMoveMs = now;
        s_previous[i] = current;
    }
}

static void PushReturn_StartReturn(uint32_t now)
{
    s_status.state = PUSH_RETURN_RETURNING;
    s_status.reason = PUSH_RETURN_REASON_NONE;
    s_returnMs = now;
    s_arrivedMs = now;
    s_progressMs = now;
    s_bestDistanceCm = s_status.distanceCm;
    s_finishing = 0;
    printf("[PUSH] encoder-only return start\r\n");
}

static void PushReturn_Drive(uint32_t now)
{
    int32_t error[MOTOR_NUM];
    float normalized[MOTOR_NUM];
    float command[MOTOR_NUM];
    int16_t wheel[MOTOR_NUM];
    uint32_t maxTicks;
    float distance = PushReturn_ReadError(error, &maxTicks);
    float forwardError;
    float leftError;
    float rotationError;
    float forward;
    float left;
    float rotation;
    float maxCommand = 0.0f;
    float scale = 1.0f;
    uint8_t activeSrc = Car_GetActiveSrc();
    uint8_t i;

    s_status.distanceCm = distance;
    if ((uint32_t)(now - s_returnMs) >= PUSH_RETURN_TIMEOUT_MS)
    {
        PushReturn_Terminal(PUSH_RETURN_CHECK, PUSH_RETURN_REASON_TIMEOUT, now, 1);
        return;
    }
    if ((uint32_t)(now - s_returnMs) >= PUSH_RETURN_COMMAND_GRACE_MS)
    {
        if (activeSrc != CAR_SRC_AUTO_RETURN)
        {
            PushReturn_Terminal(PUSH_RETURN_ABORT, PUSH_RETURN_REASON_MANUAL, now, 0);
            return;
        }
        if (!s_finishing && !Car_IsRunning())
        {
            PushReturn_Terminal(PUSH_RETURN_ABORT, PUSH_RETURN_REASON_STOPPED, now, 0);
            return;
        }
    }
    if (maxTicks <= PUSH_RETURN_ARRIVED_TICKS ||
        (s_finishing && maxTicks <= PUSH_RETURN_RESUME_TICKS))
    {
        if (!s_finishing)
        {
            s_finishing = 1;
            s_arrivedMs = now;
        }
        Car_PostBrake(CAR_SRC_AUTO_RETURN);
        if ((uint32_t)(now - s_arrivedMs) >= PUSH_RETURN_ARRIVED_STABLE_MS)
        {
            s_status.completions++;
            PushReturn_Terminal(PUSH_RETURN_DONE, PUSH_RETURN_REASON_NONE, now, 1);
        }
        return;
    }
    if (s_finishing)
    {
        s_bestDistanceCm = distance;
        s_progressMs = now;
    }
    s_finishing = 0;
    if (distance < s_bestDistanceCm)
    {
        s_bestDistanceCm = distance;
        s_progressMs = now;
    }
    else if (distance > s_bestDistanceCm + PUSH_RETURN_WRONG_WAY_CM &&
             (uint32_t)(now - s_progressMs) >= PUSH_RETURN_WRONG_WAY_MS &&
             (uint32_t)(now - s_returnMs) >= PUSH_RETURN_COMMAND_GRACE_MS)
    {
        PushReturn_Terminal(PUSH_RETURN_CHECK, PUSH_RETURN_REASON_DIRECTION, now, 1);
        return;
    }

    for (i = 0; i < MOTOR_NUM; i++) normalized[i] = error[i] * s_encoderSign[i];
    forwardError = (normalized[0] + normalized[1] + normalized[2] + normalized[3]) * 0.25f;
    leftError = (-normalized[0] + normalized[1] + normalized[2] - normalized[3]) * 0.25f;
    rotationError = (-normalized[0] - normalized[1] + normalized[2] + normalized[3]) * 0.25f;
    if (rotationError < PUSH_RETURN_ROTATION_DEAD_TICKS &&
        rotationError > -PUSH_RETURN_ROTATION_DEAD_TICKS) rotationError = 0.0f;
    forward = forwardError / PUSH_RETURN_TICKS_PER_CM * PUSH_RETURN_SPEED_PER_CM;
    left = leftError / PUSH_RETURN_TICKS_PER_CM * PUSH_RETURN_SPEED_PER_CM;
    rotation = rotationError / PUSH_RETURN_TICKS_PER_CM * PUSH_RETURN_ROTATION_GAIN;
    command[0] = forward - left - rotation;
    command[1] = forward + left - rotation;
    command[2] = forward + left + rotation;
    command[3] = forward - left + rotation;
    for (i = 0; i < MOTOR_NUM; i++)
    {
        float absolute = command[i] < 0.0f ? -command[i] : command[i];
        if (absolute > maxCommand) maxCommand = absolute;
    }
    if (maxCommand > PUSH_RETURN_MAX_SPEED) scale = PUSH_RETURN_MAX_SPEED / maxCommand;
    else if (maxCommand > 0.0f && maxCommand < PUSH_RETURN_MIN_SPEED)
        scale = PUSH_RETURN_MIN_SPEED / maxCommand;
    for (i = 0; i < MOTOR_NUM; i++)
    {
        float value = command[i] * scale;
        wheel[i] = (int16_t)(value >= 0.0f ? value + 0.5f : value - 0.5f);
    }
    Car_PostWheels(CAR_SRC_AUTO_RETURN, wheel);
}

void PushReturn_Task(uint32_t now)
{
    const SpecialTask_Status_TypeDef *special = SpecialTask_GetStatus();
    uint8_t modeOk = g_mode == MODE_IDLE || g_mode == MODE_MANUAL;
    uint8_t activeState = s_status.state == PUSH_RETURN_ARMED ||
                          s_status.state == PUSH_RETURN_PUSHED ||
                          s_status.state == PUSH_RETURN_RETURNING;
    int32_t error[MOTOR_NUM];
    uint32_t maxTicks;

    if (s_status.state == PUSH_RETURN_DONE || s_status.state == PUSH_RETURN_CHECK ||
        s_status.state == PUSH_RETURN_ABORT)
    {
        if ((uint32_t)(now - s_stateMs) >= PUSH_RETURN_NOTICE_MS) PushReturn_Reset(now);
        return;
    }
    if (!modeOk || Estop_IsActive() || special->active || Menu_IsSelfTestActive())
    {
        uint8_t reason = !modeOk ? PUSH_RETURN_REASON_MODE :
                         (Estop_IsActive() ? PUSH_RETURN_REASON_ESTOP :
                          (special->active ? PUSH_RETURN_REASON_SPECIAL : PUSH_RETURN_REASON_TEST));
        if (activeState) PushReturn_Terminal(PUSH_RETURN_ABORT, reason, now, 0);
        else PushReturn_Reset(now);
        return;
    }
    if (s_status.state != PUSH_RETURN_WAIT && Car_IsRunning() &&
        s_status.state != PUSH_RETURN_RETURNING && Car_GetActiveSrc() != CAR_SRC_AUTO_RETURN)
    {
        PushReturn_Reset(now);
        return;
    }
    if (s_status.state == PUSH_RETURN_WAIT)
    {
        if (Car_IsRunning())
        {
            PushReturn_Reset(now);
            return;
        }
        PushReturn_UpdateMotion(now);
        if ((uint32_t)(now - s_lastMoveMs) >= PUSH_RETURN_IDLE_STABLE_MS)
            PushReturn_CaptureAnchor(now);
        else
        {
            s_anchorValid = 0;
            s_status.state = PUSH_RETURN_WAIT;
        }
        return;
    }

    PushReturn_UpdateMotion(now);
    s_status.distanceCm = PushReturn_ReadError(error, &maxTicks);
    if (s_status.state == PUSH_RETURN_RETURNING)
    {
        PushReturn_Drive(now);
        return;
    }
    if (Car_IsRunning())
    {
        PushReturn_Reset(now);
        return;
    }
    if (s_status.distanceCm >= PUSH_RETURN_TRIGGER_CM && s_status.state == PUSH_RETURN_ARMED)
    {
        s_status.state = PUSH_RETURN_PUSHED;
        s_status.triggers++;
        printf("[PUSH] encoder displacement detected: %u cm\r\n",
               (unsigned)(s_status.distanceCm + 0.5f));
    }
    if (s_status.state == PUSH_RETURN_PUSHED)
    {
        if (s_status.distanceCm < PUSH_RETURN_DRIFT_CM)
        {
            PushReturn_Reset(now);
            return;
        }
        if ((uint32_t)(now - s_lastMoveMs) >= PUSH_RETURN_PUSHED_STABLE_MS)
            PushReturn_StartReturn(now);
    }
    else if (s_status.distanceCm >= PUSH_RETURN_DRIFT_CM &&
             (uint32_t)(now - s_lastMoveMs) >= PUSH_RETURN_DRIFT_STABLE_MS)
    {
        PushReturn_CaptureAnchor(now);
    }
}

const PushReturn_Status_TypeDef *PushReturn_GetStatus(void)
{
    return &s_status;
}

const char *PushReturn_GetStateName(uint8_t state)
{
    static const char *const names[] = { "WAIT", "READY", "PUSHED", "RETURN", "DONE", "CHECK", "ABORT" };
    return state < sizeof(names) / sizeof(names[0]) ? names[state] : "?";
}

const char *PushReturn_GetReasonName(uint8_t reason)
{
    static const char *const names[] =
    {
        "-", "MANUAL", "STOPPED", "MODE", "ESTOP", "SPECIAL", "TEST", "TIMEOUT", "WRONGWAY"
    };
    return reason < sizeof(names) / sizeof(names[0]) ? names[reason] : "?";
}
