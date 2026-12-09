#include "task_lxp.h"
#include "buzzer.h"
#include "car.h"
#include "encoder.h"
#include "estop.h"
#include "lidar.h"
#include "map_store.h"
#include "menu.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

#define TASK_NAV_HOLD_NONE      0
#define TASK_NAV_HOLD_OBSTACLE  1
#define TASK_NAV_HOLD_CROSS     2
#define TASK_NAV_HOLD_REPLAN    3
#define TASK_NAV_HOLD_LIDAR     4

typedef struct
{
    int16_t speed[MOTOR_NUM];
    int32_t ticks[MOTOR_NUM];
    uint32_t durationMs;
} RouteSegment_TypeDef;

uint8_t g_task_lxp = 1;

static RouteSegment_TypeDef s_route[TASK_ROUTE_CAPACITY];
static SpecialTask_Status_TypeDef s_status;
static int32_t s_lastTotal[MOTOR_NUM];
static int32_t s_segmentTicks[MOTOR_NUM];
static int16_t s_segmentSpeed[MOTOR_NUM];
static uint32_t s_segmentStartMs;
static uint32_t s_lastRecordMs;
static uint32_t s_recordStallMs;
static uint8_t s_segmentActive;
static uint8_t s_returnPending;
static uint16_t s_returnIndex;
static int32_t s_returnStart[MOTOR_NUM];
static int32_t s_returnWatch[MOTOR_NUM];
static int16_t s_returnCommand[MOTOR_NUM];
static uint32_t s_returnStartMs;
static uint32_t s_returnStallMs;
static int32_t s_slipTicks[MOTOR_NUM];
static uint32_t s_slipWindowMs;
static uint32_t s_slipSinceMs;
static uint8_t s_slipCandidate;
static MiniMapPath_TypeDef s_navMapPath;
static MiniMapGridPath_TypeDef s_navGridPath;
static uint16_t s_navMapId = MINIMAP_INVALID_ID;
static float s_navGoalXCm;
static float s_navGoalYCm;
static uint32_t s_navObstacleMs;
static uint32_t s_navLidarMs;
static uint8_t s_navPlanPending;
static uint8_t s_navHold;

static int32_t Task_Abs32(int32_t value)
{
    return value < 0 ? -value : value;
}

static int16_t Task_Abs16(int16_t value)
{
    return value < 0 ? -value : value;
}

static const char *Task_FaultName(uint8_t fault)
{
    switch (fault)
    {
        case TASK_FAULT_TIMEOUT: return "TIMEOUT";
        case TASK_FAULT_SLIP: return "SLIP";
        case TASK_FAULT_BLOCK: return "BLOCK";
        case TASK_FAULT_NO_MAP: return "NO MAP";
        case TASK_FAULT_NO_ROUTE: return "NO ROUTE";
        case TASK_FAULT_NO_PATH: return "NO PATH";
        case TASK_FAULT_CROSS: return "CROSS ERR";
        case TASK_FAULT_LIDAR: return "LIDAR OFF";
        case TASK_FAULT_POSE: return "POSE ERR";
        default: return "NONE";
    }
}

static void Task_SetState(SpecialTaskState_TypeDef state)
{
    if (s_status.state == state) return;
    s_status.state = state;
    switch (state)
    {
        case TASK_STATE_RECORDING:
            Buzzer_BeepAsync(2400, 60);
            printf("[SPECIAL] started: recording route\r\n");
            break;
        case TASK_STATE_RETURNING:
            Buzzer_BeepAsync(2000, 80);
            if (s_status.taskId == 2) printf("[SPECIAL] running: return to first map center\r\n");
            else printf("[SPECIAL] running: return route, segments=%u\r\n", s_status.segments);
            break;
        case TASK_STATE_DONE:
            Buzzer_BeepAsync(3000, 120);
            if (s_status.taskId == 2) printf("[SPECIAL] finished: first map center reached\r\n");
            else printf("[SPECIAL] finished: return complete\r\n");
            break;
        case TASK_STATE_FULL:
            Buzzer_BeepAsync(1400, 120);
            printf("[SPECIAL] route full: BT key 4 returns recorded route\r\n");
            break;
        case TASK_STATE_STOPPED:
            Buzzer_BeepAsync(1200, 80);
            printf("[SPECIAL] stopped\r\n");
            break;
        case TASK_STATE_ABORTED:
            Buzzer_BeepAsync(1600, 100);
            printf("[SPECIAL] return aborted by BT key 3; route kept\r\n");
            break;
        case TASK_STATE_ERROR:
            Buzzer_BeepAsync(900, 180);
            if (s_status.taskId == 2)
                printf("[SPECIAL] stopped: %s, K4 retries map return\r\n", Task_FaultName(s_status.fault));
            else printf("[SPECIAL] stopped: %s, K4 re-records route\r\n", Task_FaultName(s_status.fault));
            break;
        default:
            break;
    }
}

static void Task_FaultStop(uint8_t fault)
{
    s_status.fault = fault;
    if (s_status.taskId == 1) s_status.remaining = s_returnIndex;
    if (fault == TASK_FAULT_TIMEOUT) s_status.timeouts++;
    Car_Stop();
    Task_SetState(TASK_STATE_ERROR);
    App_SetMode(MODE_MANUAL);
}

static int Task_MapCell(float value)
{
    int cell = (int)(value / MINIMAP_CELL_CM);
    if (value < 0.0f && value != (float)(cell * MINIMAP_CELL_CM)) cell--;
    return cell + MINIMAP_W / 2;
}

static uint8_t Task_MapExit(uint16_t from, uint16_t to, float *xCm, float *yCm)
{
    MiniMapTile_TypeDef *fromMap = MiniMapStore_GetMap(from);
    MiniMapTile_TypeDef *toMap = MiniMapStore_GetMap(to);
    uint16_t i;
    uint16_t best = 0;
    int16_t signDx;
    int16_t signDy;
    int stepX = 0;
    int stepY = 0;
    uint8_t found = 0;
    if (!fromMap || !toMap) return 0;
    signDx = (int16_t)(toMap->info.sign[0] - fromMap->info.sign[0]);
    signDy = (int16_t)(toMap->info.sign[1] - fromMap->info.sign[1]);
    if ((signDx < 0 ? -signDx : signDx) > (signDy < 0 ? -signDy : signDy))
        stepX = signDx >= 0 ? 1 : -1;
    else stepY = signDy >= 0 ? 1 : -1;
    for (i = 0; i < MiniMapStore_GetRouteCount(); i++)
    {
        const MiniMapRoute_TypeDef *route = MiniMapStore_GetRoute(i);
        int16_t x;
        int16_t y;
        if (!route) continue;
        if (route->from == from && route->to == to)
        {
            x = route->fromXCm;
            y = route->fromYCm;
        }
        else if (route->bidirectional && route->to == from && route->from == to)
        {
            x = (int16_t)(route->toXCm + stepX * MINIMAP_CELL_CM);
            y = (int16_t)(route->toYCm + stepY * MINIMAP_CELL_CM);
        }
        else continue;
        if (found && route->distanceCm >= best) continue;
        best = route->distanceCm;
        *xCm = x;
        *yCm = y;
        found = 1;
    }
    return found;
}

static uint8_t Task_MapPlan(void)
{
    MiniMapTile_TypeDef *active = MiniMapStore_GetActive();
    MiniMapTile_TypeDef *target = MiniMapStore_GetMap(s_status.targetMap);
    const MiniMapStatus_TypeDef *mapStatus = MiniMapStore_GetStatus();
    int startX;
    int startY;
    int goalX;
    int goalY;

    s_status.pathIndex = 0;
    s_status.pathCount = 0;
    s_status.mapHops = 0;
    s_status.nextMap = active ? active->info.id : MINIMAP_INVALID_ID;
    if (!active || !target) return TASK_FAULT_NO_MAP;
    if (!MiniMapStore_PlanMaps(active->info.id, target->info.id, &s_navMapPath) ||
        !s_navMapPath.count || s_navMapPath.count > MINIMAP_MAX_MAP_PATH)
        return TASK_FAULT_NO_ROUTE;
    s_status.mapHops = (uint16_t)(s_navMapPath.count - 1);
    s_navGoalXCm = 0.0f;
    s_navGoalYCm = 0.0f;
    if (s_navMapPath.count > 1)
    {
        s_status.nextMap = s_navMapPath.ids[1];
        if (!Task_MapExit(active->info.id, s_status.nextMap, &s_navGoalXCm, &s_navGoalYCm))
            return TASK_FAULT_NO_ROUTE;
    }
    else s_status.nextMap = target->info.id;

    startX = Task_MapCell(mapStatus->xCm);
    startY = Task_MapCell(mapStatus->yCm);
    goalX = Task_MapCell(s_navGoalXCm);
    goalY = Task_MapCell(s_navGoalYCm);
    if (startX < 0 || startY < 0 || startX >= MINIMAP_W || startY >= MINIMAP_H)
        return TASK_FAULT_NO_PATH;
    if (goalX < 0) goalX = 0;
    if (goalY < 0) goalY = 0;
    if (goalX >= MINIMAP_W) goalX = MINIMAP_W - 1;
    if (goalY >= MINIMAP_H) goalY = MINIMAP_H - 1;
    if (!MiniMapStore_PlanGrid((uint8_t)startX, (uint8_t)startY,
                               (uint8_t)goalX, (uint8_t)goalY, &s_navGridPath))
        return TASK_FAULT_NO_PATH;
    s_status.pathCount = s_navGridPath.count;
    s_status.pathIndex = s_navGridPath.count > 1 ? 1 : s_navGridPath.count;
    s_navPlanPending = 0;
    s_navHold = TASK_NAV_HOLD_NONE;
    printf("[SPECIAL] map plan: map=%u next=%u hops=%u cells=%u\r\n",
           active->info.id, s_status.nextMap, s_status.mapHops, s_status.pathCount);
    return TASK_FAULT_NONE;
}

static void Task_MapTarget(float *xCm, float *yCm)
{
    if (s_status.pathIndex < s_status.pathCount)
    {
        *xCm = ((int)s_navGridPath.x[s_status.pathIndex] - MINIMAP_W / 2) * MINIMAP_CELL_CM +
               MINIMAP_CELL_CM / 2.0f;
        *yCm = ((int)s_navGridPath.y[s_status.pathIndex] - MINIMAP_H / 2) * MINIMAP_CELL_CM +
               MINIMAP_CELL_CM / 2.0f;
    }
    else
    {
        *xCm = s_navGoalXCm;
        *yCm = s_navGoalYCm;
    }
}

static float Task_MapHeadingError(float desired, float actual)
{
    float error = desired - actual;
    while (error > 180.0f) error -= 360.0f;
    while (error < -180.0f) error += 360.0f;
    return error;
}

static void Task_MapDrive(float headingError, float distanceCm)
{
    int16_t speed = distanceCm < TASK_MAP_SLOW_DISTANCE_CM ? TASK_MAP_SLOW_SPEED : TASK_MAP_RETURN_SPEED;
    float correction;
    int16_t left;
    int16_t right;
    if (fabsf(headingError) > TASK_MAP_TURN_DEG)
    {
        int16_t turn = headingError >= 0.0f ? TASK_MAP_TURN_SPEED : -TASK_MAP_TURN_SPEED;
        Car_PostLR(CAR_SRC_SPECIAL, turn, -turn);
        return;
    }
    correction = headingError * TASK_MAP_STEER_GAIN;
    if (correction > speed - TASK_MAP_MIN_DRIVE_SPEED) correction = speed - TASK_MAP_MIN_DRIVE_SPEED;
    if (correction < TASK_MAP_MIN_DRIVE_SPEED - speed) correction = TASK_MAP_MIN_DRIVE_SPEED - speed;
    left = (int16_t)(speed + correction);
    right = (int16_t)(speed - correction);
    Car_PostLR(CAR_SRC_SPECIAL, left, right);
}

static void Task_MapStart(uint32_t now)
{
    MiniMapTile_TypeDef *first = MiniMapStore_GetByIndex(0);
    s_status.fault = TASK_FAULT_NONE;
    s_status.segments = 0;
    s_status.remaining = 0;
    s_status.returnedSegments = 0;
    s_status.timeouts = 0;
    s_status.targetMap = first ? first->info.id : MINIMAP_INVALID_ID;
    s_status.nextMap = MINIMAP_INVALID_ID;
    s_status.pathIndex = 0;
    s_status.pathCount = 0;
    s_status.mapHops = 0;
    s_navMapId = MINIMAP_INVALID_ID;
    s_navGoalXCm = 0.0f;
    s_navGoalYCm = 0.0f;
    s_navObstacleMs = now;
    s_navLidarMs = now;
    s_navPlanPending = 1;
    s_navHold = TASK_NAV_HOLD_NONE;
    Lidar_SetMotorEnabled(1);
    s_status.state = TASK_STATE_IDLE;
    App_SetMode(MODE_RETURN);
    Task_SetState(TASK_STATE_RETURNING);
}

static void Task_MapFinish(void)
{
    Car_Stop();
    s_status.remaining = 0;
    s_status.nextMap = s_status.targetMap;
    s_status.mapHops = 0;
    s_status.pathIndex = s_status.pathCount;
    Task_SetState(TASK_STATE_DONE);
    App_SetMode(MODE_MANUAL);
}

static void Task_MapTick(uint32_t now)
{
    MiniMapTile_TypeDef *active = MiniMapStore_GetActive();
    MiniMapTile_TypeDef *first = MiniMapStore_GetByIndex(0);
    MiniMapTile_TypeDef *target = MiniMapStore_GetMap(s_status.targetMap);
    const MiniMapStatus_TypeDef *mapStatus = MiniMapStore_GetStatus();
    float targetX;
    float targetY;
    float dx;
    float dy;
    float distance;
    float desired;
    float headingError;
    uint16_t front;
    uint8_t fault;

    if (!active || !first || !target || first->info.id != target->info.id)
    {
        Task_FaultStop(TASK_FAULT_NO_MAP);
        return;
    }
    if (mapStatus->pauseReason == MINIMAP_RECORD_CROSS_ERROR)
    {
        Task_FaultStop(TASK_FAULT_CROSS);
        return;
    }
    if (active->info.id != s_navMapId)
    {
        s_navMapId = active->info.id;
        s_navPlanPending = 1;
        s_navHold = TASK_NAV_HOLD_NONE;
        Car_Stop();
    }
    if (mapStatus->ioBusy || mapStatus->crossPending ||
        mapStatus->pauseReason == MINIMAP_RECORD_CROSS_BUSY ||
        mapStatus->pauseReason == MINIMAP_RECORD_OUTSIDE)
    {
        Car_Stop();
        s_navHold = TASK_NAV_HOLD_CROSS;
        s_navPlanPending = 1;
        return;
    }
    if (s_navHold == TASK_NAV_HOLD_CROSS)
    {
        s_navHold = TASK_NAV_HOLD_NONE;
        s_navPlanPending = 1;
        Car_Stop();
    }
    if (mapStatus->pauseReason == MINIMAP_RECORD_SLIP)
    {
        Car_Stop();
        s_navHold = TASK_NAV_HOLD_REPLAN;
        s_navPlanPending = 1;
        return;
    }
    if (s_navHold == TASK_NAV_HOLD_REPLAN) s_navHold = TASK_NAV_HOLD_NONE;
    if (!(mapStatus->xCm >= -32768.0f && mapStatus->xCm <= 32767.0f &&
          mapStatus->yCm >= -32768.0f && mapStatus->yCm <= 32767.0f &&
          mapStatus->heading > -1000000.0f && mapStatus->heading < 1000000.0f))
    {
        Task_FaultStop(TASK_FAULT_POSE);
        return;
    }
    if (s_navPlanPending)
    {
        Car_Stop();
        fault = Task_MapPlan();
        if (fault != TASK_FAULT_NONE) Task_FaultStop(fault);
        return;
    }
    Task_MapTarget(&targetX, &targetY);
    if (s_status.pathIndex < s_status.pathCount &&
        MiniMapStore_GetCell(s_navGridPath.x[s_status.pathIndex],
                             s_navGridPath.y[s_status.pathIndex]).flag == MINIMAP_AREA_WALL)
    {
        Car_Stop();
        s_navHold = TASK_NAV_HOLD_REPLAN;
        s_navPlanPending = 1;
        return;
    }
    dx = targetX - mapStatus->xCm;
    dy = targetY - mapStatus->yCm;
    distance = sqrtf(dx * dx + dy * dy);
    if (active->info.id == target->info.id && s_status.pathIndex >= s_status.pathCount &&
        distance <= TASK_MAP_CENTER_CM)
    {
        Task_MapFinish();
        return;
    }
    desired = atan2f(dx, dy) * 57.2957795f;
    headingError = Task_MapHeadingError(desired, mapStatus->heading);
    if (!Lidar_GetData()->online)
    {
        Car_Stop();
        if (s_navHold != TASK_NAV_HOLD_LIDAR)
        {
            s_navHold = TASK_NAV_HOLD_LIDAR;
            s_navLidarMs = now;
            s_navPlanPending = 1;
            printf("[SPECIAL] lidar offline: wait up to 5 seconds\r\n");
        }
        if ((uint32_t)(now - s_navLidarMs) >= TASK_MAP_LIDAR_WAIT_MS)
            Task_FaultStop(TASK_FAULT_LIDAR);
        return;
    }
    if (s_navHold == TASK_NAV_HOLD_LIDAR)
    {
        Car_Stop();
        s_navHold = TASK_NAV_HOLD_NONE;
        s_navPlanPending = 1;
        printf("[SPECIAL] lidar online: replanning\r\n");
        return;
    }
    front = Lidar_GetMinDistance(0, 45);
    if (front && front < TASK_MAP_OBSTACLE_MM && fabsf(headingError) <= TASK_MAP_OBSTACLE_DEG)
    {
        Car_Stop();
        if (s_navHold != TASK_NAV_HOLD_OBSTACLE)
        {
            s_navHold = TASK_NAV_HOLD_OBSTACLE;
            s_navObstacleMs = now;
            printf("[SPECIAL] obstacle: %u mm, stopped for replan\r\n", front);
        }
        if ((uint32_t)(now - s_navObstacleMs) >= TASK_MAP_OBSTACLE_WAIT_MS)
        {
            fault = Task_MapPlan();
            if (fault != TASK_FAULT_NONE) Task_FaultStop(fault);
        }
        return;
    }
    if (s_navHold == TASK_NAV_HOLD_OBSTACLE)
    {
        Car_Stop();
        s_navHold = TASK_NAV_HOLD_NONE;
        s_navPlanPending = 1;
        return;
    }
    if (s_status.pathIndex < s_status.pathCount && distance <= TASK_MAP_WAYPOINT_CM)
    {
        s_status.pathIndex++;
        Car_Stop();
        return;
    }
    Task_MapDrive(headingError, distance);
}

static void Task_ResetMotionDetection(uint32_t now)
{
    memset(s_slipTicks, 0, sizeof(s_slipTicks));
    s_slipWindowMs = now;
    s_slipSinceMs = now;
    s_slipCandidate = 0;
}

static uint8_t Task_SlipSample(const int32_t *delta, uint32_t now, uint8_t moving)
{
    int32_t w1, w2, w3, w4;
    uint32_t totalAbs;
    uint32_t residual;
    uint8_t abnormal;
    uint8_t i;

    if (!moving)
    {
        Task_ResetMotionDetection(now);
        return 0;
    }
    for (i = 0; i < MOTOR_NUM; i++) s_slipTicks[i] += delta[i];
    if ((uint32_t)(now - s_slipWindowMs) < TASK_SLIP_WINDOW_MS) return 0;

    w1 = -s_slipTicks[0];
    w2 =  s_slipTicks[1];
    w3 =  s_slipTicks[2];
    w4 = -s_slipTicks[3];
    totalAbs = Task_Abs32(w1) + Task_Abs32(w2) + Task_Abs32(w3) + Task_Abs32(w4);
    residual = Task_Abs32(w1 + w3 - w2 - w4);
    abnormal = totalAbs >= TASK_SLIP_MIN_TOTAL_TICKS &&
               residual >= TASK_SLIP_MIN_RESIDUAL_TICKS &&
               residual * 100u > totalAbs * TASK_SLIP_RESIDUAL_PERCENT;
    s_slipWindowMs = now;
    memset(s_slipTicks, 0, sizeof(s_slipTicks));

    if (!abnormal)
    {
        s_slipCandidate = 0;
        s_slipSinceMs = now;
        return 0;
    }
    if (!s_slipCandidate)
    {
        s_slipCandidate = 1;
        s_slipSinceMs = now;
        return 0;
    }
    return (uint32_t)(now - s_slipSinceMs) >= TASK_SLIP_CONFIRM_MS;
}

static void Task_ReadTotals(int32_t *delta)
{
    uint8_t i;
    for (i = 0; i < MOTOR_NUM; i++)
    {
        int32_t current = Encoder_GetTotal(i);
        delta[i] = current - s_lastTotal[i];
        s_lastTotal[i] = current;
    }
}

static void Task_BeginSegment(const int16_t *speed, uint32_t now)
{
    memcpy(s_segmentSpeed, speed, sizeof(s_segmentSpeed));
    memset(s_segmentTicks, 0, sizeof(s_segmentTicks));
    s_segmentStartMs = now;
    s_segmentActive = 1;
}

static void Task_FinishSegment(uint32_t now)
{
    RouteSegment_TypeDef *segment;
    uint8_t i;
    uint8_t valid = 0;

    if (!s_segmentActive) return;
    s_segmentActive = 0;
    for (i = 0; i < MOTOR_NUM; i++)
        if (Task_Abs32(s_segmentTicks[i]) >= TASK_MIN_SEGMENT_TICKS) valid = 1;
    if (!valid) return;
    if (s_status.segments >= TASK_ROUTE_CAPACITY)
    {
        Car_Stop();
        Task_SetState(TASK_STATE_FULL);
        return;
    }
    segment = &s_route[s_status.segments++];
    memcpy(segment->speed, s_segmentSpeed, sizeof(segment->speed));
    memcpy(segment->ticks, s_segmentTicks, sizeof(segment->ticks));
    segment->durationMs = now - s_segmentStartMs;
}

static void Task_RecordSample(uint32_t now, uint8_t finish)
{
    int16_t current[MOTOR_NUM];
    int32_t delta[MOTOR_NUM];
    uint32_t progress = 0;
    uint8_t i;
    uint8_t moving = 0;

    for (i = 0; i < MOTOR_NUM; i++)
    {
        current[i] = Car_GetTarget(i);
        if (current[i]) moving = 1;
    }
    Task_ReadTotals(delta);
    if (Task_SlipSample(delta, now, moving))
    {
        Task_FaultStop(TASK_FAULT_SLIP);
        return;
    }
    for (i = 0; i < MOTOR_NUM; i++) progress += Task_Abs32(delta[i]);
    if (!moving || progress >= TASK_PROGRESS_TICKS) s_recordStallMs = now;
    else if ((uint32_t)(now - s_recordStallMs) >= TASK_STALL_MS)
    {
        Task_FaultStop(TASK_FAULT_BLOCK);
        return;
    }

    if (!s_segmentActive && moving && s_status.state == TASK_STATE_RECORDING)
        Task_BeginSegment(current, now);
    if (!s_segmentActive) return;
    for (i = 0; i < MOTOR_NUM; i++) s_segmentTicks[i] += delta[i];
    if (moving) memcpy(s_segmentSpeed, current, sizeof(s_segmentSpeed));
    if (finish || !moving || (uint32_t)(now - s_segmentStartMs) >= TASK_SAMPLE_INTERVAL_MS)
        Task_FinishSegment(now);
}

static void Task_ResetRecording(uint32_t now)
{
    uint8_t i;
    s_status.fault = TASK_FAULT_NONE;
    s_status.segments = 0;
    s_status.remaining = 0;
    s_status.returnedSegments = 0;
    s_status.timeouts = 0;
    s_segmentActive = 0;
    s_returnPending = 0;
    s_returnIndex = 0;
    s_lastRecordMs = now;
    s_recordStallMs = now;
    Task_ResetMotionDetection(now);
    for (i = 0; i < MOTOR_NUM; i++) s_lastTotal[i] = Encoder_GetTotal(i);
    s_status.state = TASK_STATE_IDLE;
    Task_SetState(TASK_STATE_RECORDING);
}

static void Task_BeginReturnSegment(uint32_t now)
{
    RouteSegment_TypeDef *segment = &s_route[s_returnIndex - 1];
    uint8_t i;

    for (i = 0; i < MOTOR_NUM; i++)
    {
        int16_t magnitude;
        s_returnStart[i] = Encoder_GetTotal(i);
        s_returnWatch[i] = s_returnStart[i];
        s_returnCommand[i] = 0;
        if (!segment->speed[i] || Task_Abs32(segment->ticks[i]) < TASK_MIN_SEGMENT_TICKS) continue;
        magnitude = Task_Abs16(segment->speed[i]);
        if (magnitude > TASK_RETURN_SPEED) magnitude = TASK_RETURN_SPEED;
        if (magnitude < 6) magnitude = 6;
        s_returnCommand[i] = segment->speed[i] > 0 ? -magnitude : magnitude;
    }
    s_returnStartMs = now;
    s_returnStallMs = now;
    Task_ResetMotionDetection(now);
    Car_PostWheels(CAR_SRC_SPECIAL, s_returnCommand);
}

static void Task_FinishReturn(void)
{
    Car_Stop();
    s_status.remaining = 0;
    Task_SetState(TASK_STATE_DONE);
    App_SetMode(MODE_MANUAL);
}

static uint8_t Task_ReturnStalled(uint32_t now, int32_t *delta)
{
    uint32_t progress = 0;
    uint8_t moving = 0;
    uint8_t i;

    for (i = 0; i < MOTOR_NUM; i++)
    {
        int32_t current = Encoder_GetTotal(i);
        delta[i] = current - s_returnWatch[i];
        progress += Task_Abs32(delta[i]);
        s_returnWatch[i] = current;
        if (s_returnCommand[i]) moving = 1;
    }
    if (!moving || progress >= TASK_PROGRESS_TICKS)
    {
        s_returnStallMs = now;
        return 0;
    }
    return (uint32_t)(now - s_returnStallMs) >= TASK_STALL_MS;
}

static void Task_ReturnSample(uint32_t now)
{
    RouteSegment_TypeDef *segment;
    int32_t delta[MOTOR_NUM];
    uint32_t timeout;
    uint8_t i;
    uint8_t changed = 0;
    uint8_t finished = 1;
    uint8_t moving = 0;
    uint8_t stalled;

    if (s_returnPending)
    {
        s_returnPending = 0;
        Task_RecordSample(now, 1);
        if (s_status.state == TASK_STATE_ERROR) return;
        if (!s_status.segments)
        {
            printf("[SPECIAL] no recorded route, keep recording\r\n");
            Task_SetState(TASK_STATE_RECORDING);
            App_SetMode(MODE_MANUAL);
            return;
        }
        s_returnIndex = s_status.segments;
        s_status.remaining = s_returnIndex;
        s_status.returnedSegments = 0;
        Task_BeginReturnSegment(now);
        return;
    }
    if (!s_returnIndex) return;
    stalled = Task_ReturnStalled(now, delta);
    for (i = 0; i < MOTOR_NUM; i++) if (s_returnCommand[i]) moving = 1;
    if (Task_SlipSample(delta, now, moving))
    {
        Task_FaultStop(TASK_FAULT_SLIP);
        return;
    }
    if (stalled)
    {
        Task_FaultStop(TASK_FAULT_BLOCK);
        return;
    }

    segment = &s_route[s_returnIndex - 1];
    timeout = segment->durationMs * TASK_RETURN_TIMEOUT_FACTOR + TASK_RETURN_TIMEOUT_EXTRA_MS;
    if ((uint32_t)(now - s_returnStartMs) >= timeout)
    {
        Task_FaultStop(TASK_FAULT_TIMEOUT);
        return;
    }

    for (i = 0; i < MOTOR_NUM; i++)
    {
        int16_t command = s_returnCommand[i];
        if (command && Task_Abs32(Encoder_GetTotal(i) - s_returnStart[i]) >=
            Task_Abs32(segment->ticks[i])) command = 0;
        if (command != s_returnCommand[i])
        {
            s_returnCommand[i] = command;
            changed = 1;
        }
        if (command) finished = 0;
    }
    if (!finished)
    {
        if (changed) Car_PostWheels(CAR_SRC_SPECIAL, s_returnCommand);
        return;
    }

    Car_Stop();
    s_returnIndex--;
    s_status.remaining = s_returnIndex;
    s_status.returnedSegments++;
    if (s_returnIndex) Task_BeginReturnSegment(now);
    else Task_FinishReturn();
}

uint8_t SpecialTask_GetCount(void)
{
    return 2;
}

const char *SpecialTask_GetName(uint8_t taskId)
{
    if (taskId == 1) return "BT route return";
    if (taskId == 2) return "First map center";
    return "Reserved";
}

const char *SpecialTask_GetStateName(void)
{
    static const char *const names[] = {
        "IDLE", "RECORD", "RETURN", "DONE", "FULL", "STOP", "ABORT", "ERROR"
    };
    if (s_status.state == TASK_STATE_ERROR) return Task_FaultName(s_status.fault);
    if (s_status.taskId == 2 && s_status.state == TASK_STATE_RETURNING)
    {
        if (s_navHold == TASK_NAV_HOLD_OBSTACLE) return "OBSTACLE";
        if (s_navHold == TASK_NAV_HOLD_CROSS) return "CROSS";
        if (s_navHold == TASK_NAV_HOLD_REPLAN) return "REPLAN";
        if (s_navHold == TASK_NAV_HOLD_LIDAR) return "LIDAR WAIT";
    }
    if (s_status.state >= sizeof(names) / sizeof(names[0])) return "?";
    return names[s_status.state];
}

const char *SpecialTask_GetPrompt(void)
{
    if (s_status.taskId == 2)
    {
        switch (s_status.state)
        {
            case TASK_STATE_RETURNING:
                if (s_navHold == TASK_NAV_HOLD_OBSTACLE) return "OBSTACLE - STOP / REPLAN";
                if (s_navHold == TASK_NAV_HOLD_CROSS) return "CROSSING - WAIT SD MAP";
                if (s_navHold == TASK_NAV_HOLD_REPLAN) return "POSE / WALL - REPLANNING";
                if (s_navHold == TASK_NAV_HOLD_LIDAR) return "LIDAR WAIT - STOP 5S";
                return "RUNNING - FIRST MAP CENTER";
            case TASK_STATE_DONE: return "DONE - FIRST MAP CENTER";
            case TASK_STATE_STOPPED: return "STOPPED - K4 START";
            case TASK_STATE_ERROR:
                if (s_status.fault == TASK_FAULT_NO_MAP) return "NO MAP - OPEN MAP FIRST";
                if (s_status.fault == TASK_FAULT_NO_ROUTE) return "NO MAP ROUTE - K4 RETRY";
                if (s_status.fault == TASK_FAULT_NO_PATH) return "NO SAFE PATH - K4 RETRY";
                if (s_status.fault == TASK_FAULT_CROSS) return "MAP CROSS FAILED - K4 RETRY";
                if (s_status.fault == TASK_FAULT_LIDAR) return "LIDAR OFFLINE - K4 RETRY";
                return "POSE ERROR - K4 RETRY";
            default: return "K4 START - FIRST MAP CENTER";
        }
    }
    switch (s_status.state)
    {
        case TASK_STATE_RECORDING: return "STARTED - RECORDING";
        case TASK_STATE_RETURNING: return "RUNNING - RETURNING";
        case TASK_STATE_DONE: return "FINISHED - K4 RESTART";
        case TASK_STATE_FULL: return "ROUTE FULL - BT4 RETURN";
        case TASK_STATE_STOPPED: return "STOPPED - K4 START";
        case TASK_STATE_ABORTED: return "ABORTED - BT2 NEW, BT4 RETRY";
        case TASK_STATE_ERROR:
            if (s_status.fault == TASK_FAULT_SLIP) return "SLIP - K4 RE-RECORD";
            if (s_status.fault == TASK_FAULT_BLOCK) return "BLOCKED - K4 RE-RECORD";
            return "TIMEOUT - K4 RE-RECORD";
        default: return "IDLE - K4 START";
    }
}

const SpecialTask_Status_TypeDef *SpecialTask_GetStatus(void)
{
    return &s_status;
}

uint8_t SpecialTask_Select(uint8_t taskId)
{
    if (!taskId || taskId > SpecialTask_GetCount()) return 0;
    if (s_status.active && s_status.state != TASK_STATE_DONE &&
        s_status.state != TASK_STATE_STOPPED && s_status.state != TASK_STATE_ABORTED)
        return 0;
    g_task_lxp = taskId;
    s_status.taskId = taskId;
    return 1;
}

uint8_t SpecialTask_Start(uint8_t taskId)
{
    if (!taskId || taskId > SpecialTask_GetCount()) return 0;
    if (s_status.state == TASK_STATE_RETURNING)
    {
        printf("[SPECIAL] busy: return is running\r\n");
        Buzzer_BeepAsync(1000, 60);
        return 0;
    }
    if (Estop_IsActive())
    {
        printf("[SPECIAL] start blocked: ESTOP\r\n");
        Buzzer_BeepAsync(900, 100);
        return 0;
    }
    g_task_lxp = taskId;
    s_status.active = 1;
    s_status.taskId = taskId;
    if (taskId == 2) Task_MapStart(Get_Ms());
    else
    {
        App_SetMode(MODE_MANUAL);
        Task_ResetRecording(Get_Ms());
    }
    return 1;
}

uint8_t SpecialTask_OnBluetoothKey(uint8_t keyCode)
{
    if (keyCode == 8)
    {
        if (SpecialTask_Start(2)) printf("[SPECIAL] map return started by BT key 8\r\n");
        return 1;
    }
    if (keyCode < 2 || keyCode > 4 || !s_status.active || s_status.taskId != 1) return 0;
    if (keyCode == 2)
    {
        if (Estop_IsActive())
        {
            Buzzer_BeepAsync(900, 60);
            return 1;
        }
        App_SetMode(MODE_MANUAL);
        Task_ResetRecording(Get_Ms());
        printf("[SPECIAL] new start point set by BT key 2\r\n");
        return 1;
    }
    if (keyCode == 3)
    {
        if (s_status.state == TASK_STATE_RETURNING)
        {
            Car_Stop();
            s_returnPending = 0;
            s_returnIndex = 0;
            s_status.remaining = 0;
            Task_SetState(TASK_STATE_ABORTED);
            App_SetMode(MODE_MANUAL);
        }
        return 1;
    }
    if (s_status.state == TASK_STATE_RETURNING || s_status.state == TASK_STATE_ERROR)
    {
        if (s_status.state == TASK_STATE_ERROR) Buzzer_BeepAsync(900, 60);
        return 1;
    }
    if (Estop_IsActive()) return 0;
    s_returnPending = 1;
    Task_SetState(TASK_STATE_RETURNING);
    App_SetMode(MODE_RETURN);
    return 1;
}

void SpecialTask_Stop(void)
{
    Car_Stop();
    s_status.active = 0;
    s_status.taskId = g_task_lxp;
    if (s_status.taskId == 1) s_status.remaining = s_returnIndex;
    s_segmentActive = 0;
    s_returnPending = 0;
    s_returnIndex = 0;
    s_navPlanPending = 0;
    s_navHold = TASK_NAV_HOLD_NONE;
    Task_SetState(TASK_STATE_STOPPED);
}

void SpecialTask_Task(uint32_t now)
{
    uint8_t i;

    if (!s_status.active) return;
    if (Estop_IsActive() || (g_mode != MODE_MANUAL && g_mode != MODE_RETURN))
    {
        SpecialTask_Stop();
        return;
    }
    if (s_status.taskId == 2)
    {
        if (s_status.state == TASK_STATE_RETURNING) Task_MapTick(now);
        return;
    }
    if (s_status.state == TASK_STATE_RETURNING)
    {
        Task_ReturnSample(now);
        return;
    }
    if (s_status.state == TASK_STATE_FULL)
    {
        Car_Stop();
        return;
    }
    if (s_status.state == TASK_STATE_DONE)
    {
        uint8_t moving = 0;
        for (i = 0; i < MOTOR_NUM; i++) if (Car_GetTarget(i)) moving = 1;
        if (moving) Task_ResetRecording(now);
        return;
    }
    if (s_status.state != TASK_STATE_RECORDING) return;
    if ((uint32_t)(now - s_lastRecordMs) >= TASK_CONTROL_PERIOD_MS)
    {
        s_lastRecordMs = now;
        Task_RecordSample(now, 0);
    }
}
