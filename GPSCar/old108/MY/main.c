#include "stm32f4xx.h"
#include <stdio.h>
#include <math.h>
#include "encoder.h"
#include "usart.h"
#include "car_key.h"
#include "timer.h"
#include "led.h"
#include "car.h"
#include "mpu6050.h"
#include "ultrasonic.h"
#include "buzzer.h"
#include "menu.h"
#include "location.h"
#include "arm_link.h"
#include "lanyacon.h"
#include "pick_task.h"
#include "navlog.h"

#include "map_store.h"
#include "uart_host.h"
#include "lidar.h"
#include "task_lxp.h"
#include "push_return.h"
#include "estop.h"
#include "bsp.h"
#include "lcd_spi_154.h"
#include "FreeRTOS.h"
#include "task.h"

#define DEFAULT_SPEED 30
#define AVOID_FORWARD_SPEED 24
#define AVOID_BACK_SPEED    28	/* 紧急避障倒退速度 */
#define AVOID_FRONT_NEAR_MM 600	/* 前方障碍触发距离(mm) */
#define AVOID_EVADE_MS      3000	/* 原地旋转撤离时间(转角约4倍, 几乎不前后移动) */
#define AVOID_START_DELAY_MS 4000	/* enter AVOID: hold stop for 4s first */	/* 触发后反向撤离时长(转弯幅度加大: 内侧轮停转) */

/* ===================== [DIAG] 任务心跳 + 卡死检测 =====================
 * 目的: 界面卡住 / 按键没反应时, 串口要能直接指出 "卡在哪个任务"。
 *   - 每个任务每次循环把 s_alive[id] +1; 第一次运行打印 "[T] <name>"
 *   - TIM7 1kHz 更新中断里每秒检查一次: 某任务连续 3 秒没动 ->
 *     打印 "[WD] stall: <name>"; 恢复后不再打印
 *   - 如果连 [WD] 都没有, 说明是中断被关 / HardFault / 调度器没起来,
 *     和 "只是界面任务被高优先级任务饿死" 可以区分开
 *   - 栈溢出 / 堆失败 / configASSERT 三个钩子以前是静默死循环,
 *     现在都会先打印原因再停住
 * 关掉只看结果: 把 APP_DIAG 改成 0
 * ================================================================== */
#define APP_DIAG   1

typedef enum
{
    TID_SAFETY = 0, TID_CONTROL, TID_NAV, TID_LIDAR, TID_MISSION,
    TID_COMM, TID_UI, TID_LOG, TID_LED, TID_SENSOR, TID_NUM
} TaskId_TypeDef;

static const char *const s_taskName[TID_NUM] =
{
    "Safety", "Control", "Nav", "Lidar", "Mission",
    "Comm", "UI", "Log", "LED", "Sensor"
};

static volatile uint32_t s_alive[TID_NUM];
static volatile uint8_t  s_started[TID_NUM];

static void Task_Mark(uint8_t id)
{
#if APP_DIAG
    s_alive[id]++;
    if (!s_started[id])
    {
        s_started[id] = 1;
        Dbg_RawPuts("[T] ");
        Dbg_RawPuts(s_taskName[id]);
        Dbg_RawPuts("\r\n");
    }
#else
    (void)id;
#endif
}

#if APP_DIAG
static void Diag_TimerInit(void);
#endif

WorkMode_TypeDef g_mode = MODE_IDLE;
int16_t g_speed = DEFAULT_SPEED;
uint8_t g_mpuOK;
uint8_t g_basket;
float g_distFixed;
float g_distRadar;
float g_servoAngle = 90;
MPU6050_DataTypeDef g_mpu;

static uint32_t s_missionMs;
static uint8_t s_scanCount;

static void AppTaskCreate(void);
static void SafetyTask(void *arg);
static void ControlTask(void *arg);
static void NavTask(void *arg);
static void LidarTask(void *arg);
static void MissionTask(void *arg);
static void CommTask(void *arg);
static void UiTask(void *arg);
static void SensorTask(void *arg);
static void LogTask(void *arg);
static void LedTask(void *arg);

/* 这个模式到底有没有运动实现(只在切模式时打印提示用) */
static uint8_t App_ModeImplemented(WorkMode_TypeDef mode)
{
    switch (mode)
    {
        case MODE_IDLE:
        case MODE_MANUAL:
        case MODE_RETURN:
        case MODE_AVOID:
        case MODE_VISION:
        case MODE_ESTOP:
            return 1;
        default:
            return 0;
    }
}
void App_SetMode(WorkMode_TypeDef mode)
{
    WorkMode_TypeDef old = g_mode;
    if (mode >= MODE_NUM) mode = MODE_IDLE;     /* 越界保护: g_mode 会被当成 s_modeName[] 的下标 */
    if (Estop_IsActive() && mode != MODE_ESTOP && mode != MODE_IDLE) return;
    Car_Stop();
    g_mode = mode;
    s_missionMs = Get_Ms();
    s_scanCount = 0;
    printf("Mode -> %s%s\r\n", Menu_GetModeName(), App_ModeImplemented(mode) ? "" : " (no motion impl)");
}

void App_SwitchMode(void)
{
    /* 只循环"真正实现了运动"的模式。PATROL/RADAR/SCAN/APPROACH/ALIGN/WAIT_ARM
     * 目前没有运动实现(采摘链没有入口, 雷达模式用的舵机是空函数), 放进循环
     * 只会让按键切到"车不动"的状态, 看起来像死机。 */
    static const WorkMode_TypeDef modes[] = {
        MODE_IDLE, MODE_MANUAL, MODE_VISION, MODE_AVOID
    };
    uint8_t i;
    if (Estop_IsActive())
    {
        if (Estop_Reset(ESTOP_SRC_SOFT)) g_mode = MODE_IDLE;
        return;
    }
    for (i = 0; i < sizeof(modes) / sizeof(modes[0]); i++)
        if (modes[i] == g_mode) break;
    App_SetMode(modes[(i + 1) % (sizeof(modes) / sizeof(modes[0]))]);
}

int main(void)
{
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_4);
    BSP_Init();
    g_mpuOK = BSP_IsMpuReady();
    Menu_SplashScreen();
    Menu_Refresh();
    printf("\r\nSmart Picking Car - topology + local grid\r\n");
    printf("ESP32: USART2; RPLIDAR A1: USART3; ARM: USART1\r\n");
    AppTaskCreate();
#if APP_DIAG
    Dbg_RawPuts("[BOOT] tasks created, heap free=");
    Dbg_RawU32((uint32_t)xPortGetFreeHeapSize());
    Dbg_RawPuts("\r\n[BOOT] starting scheduler\r\n");
    Diag_TimerInit();
#endif
    vTaskStartScheduler();
    printf("[RTOS] scheduler start failed\r\n");
    while (1);
}

static BaseType_t App_Create(TaskFunction_t fn, const char *name, uint16_t stack, UBaseType_t priority)
{
    BaseType_t result = xTaskCreate(fn, name, stack, 0, priority, 0);
    if (result != pdPASS) printf("[RTOS] create %s failed\r\n", name);
    return result;
}

static void AppTaskCreate(void)
{
    if (App_Create(SafetyTask, "Safety", 256, 6) != pdPASS) while (1);
    if (App_Create(ControlTask, "Control", 384, 5) != pdPASS) while (1);
    if (App_Create(NavTask, "Nav", 768, 5) != pdPASS) while (1);
    if (App_Create(LidarTask, "Lidar", 512, 4) != pdPASS) while (1);
    if (App_Create(MissionTask, "Mission", 512, 4) != pdPASS) while (1);
    if (App_Create(CommTask, "Comm", 512, 3) != pdPASS) while (1);
    /* UI 提到 5 号优先级(与 Control/Nav 同级): 即使某个传感器任务一时不让出 CPU,
     * 时间片也能保证界面/菜单继续刷新; 按键扫描在 SafetyTask 里, 不受影响 */
    if (App_Create(UiTask, "UI", 768, 5) != pdPASS) while (1);
    if (App_Create(LogTask, "Log", 1024, 1) != pdPASS) while (1);   /* 4KB: SD mount + BMP save run here */
    if (App_Create(LedTask, "LED", 128, 3) != pdPASS) while (1);
    if (App_Create(SensorTask, "Sensor", 384, 3) != pdPASS) while (1);
}

static void SafetyTask(void *arg)
{
    TickType_t wake = xTaskGetTickCount();
    static uint32_t estopSince;
    (void)arg;
    for (;;)
    {
        uint32_t now = Get_Ms();
        Task_Mark(TID_SAFETY);
        /* 按键扫描放在最高优先级的 5ms 任务里: 即使 UI/LCD 被拖慢,
         * 按键事件也会先进队列, 不会"按了没反应" */
        CarKey_Poll();
        Estop_Task(now);
        if (g_distFixed > 0.0f && g_distFixed < 10.0f) Estop_Request(ESTOP_SRC_ULTRA);
        if (Estop_IsActive())
        {
            if (g_mode != MODE_ESTOP)
            {
                g_mode = MODE_ESTOP;
                estopSince = now;
            }
            else if ((uint32_t)(now - estopSince) >= 3000 &&
                     (g_distFixed <= 0.0f || g_distFixed >= 10.0f))
            {
                if (Estop_Reset(ESTOP_SRC_SOFT)) g_mode = MODE_IDLE;
            }
        }
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(5));
    }
}

static void ControlTask(void *arg)
{
    TickType_t wake = xTaskGetTickCount();
    (void)arg;
    for (;;)
    {
        Task_Mark(TID_CONTROL);
        Car_ControlTask();      /* 唯一写电机的地方: 20ms 取一条底盘命令并输出 */
        SpecialTask_Task(Get_Ms());
        PushReturn_Task(Get_Ms());
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(20));
    }
}

static void NavTask(void *arg)
{
    Location_DataTypeDef *loc;
    MiniMapTile_TypeDef *map;
    const MiniMapStatus_TypeDef *status;
    int32_t lastTicks[4] = {0, 0, 0, 0};
    uint16_t revision = 0xFFFF;
    uint32_t lastLidarScan = 0;
    float xCm = 0.0f;
    float yCm = 0.0f;
    uint8_t i;
    uint8_t slip = 0;
    (void)arg;
    for (;;)
    {
        Task_Mark(TID_NAV);
        Location_Update(Get_Ms());
        loc = Location_GetData();
        status = MiniMapStore_GetStatus();

        if (!status->ioBusy)
        {
            map = MiniMapStore_GetActive();
            if (!map)
            {
                map = MiniMapStore_CreateMap("", "", 0, 0);
                if (map)
                {
                    int32_t lat = Location_IsGpsLive() ? loc->latE7 : 0;
                    int32_t lon = Location_IsGpsLive() ? loc->lonE7 : 0;
                    MiniMapStore_SetObservation(map->info.id, 0, 0, lat, lon,
                                                (int16_t)(loc->heading + 0.5f), 0, 0, 0);
                }
                status = MiniMapStore_GetStatus();
            }

            if (map)
            {
                if (status->revision != revision)
                {
                    slip = 0;
                    xCm = status->xCm;
                    yCm = status->yCm;
                    for (i = 0; i < 4; i++) lastTicks[i] = Encoder_GetTotal(i);
                    revision = status->revision;
                }
                else
                {
                    int32_t delta[4];
                    float w1, w2, w3, w4;
                    float forwardCm, leftCm, radians;
                    float totalAbs, residual;
                    for (i = 0; i < 4; i++)
                    {
                        int32_t now = Encoder_GetTotal(i);
                        delta[i] = now - lastTicks[i];
                        lastTicks[i] = now;
                    }
                    w1 = -(float)delta[0];
                    w2 =  (float)delta[1];
                    w3 =  (float)delta[2];
                    w4 = -(float)delta[3];
                    totalAbs = fabsf(w1) + fabsf(w2) + fabsf(w3) + fabsf(w4);
                    residual = fabsf(w1 + w3 - w2 - w4);
                    slip = totalAbs >= MINIMAP_SLIP_MIN_TOTAL_TICKS &&
                           residual >= MINIMAP_SLIP_MIN_RESIDUAL_TICKS &&
                           residual > totalAbs * MINIMAP_SLIP_RESIDUAL_RATIO;
                    if (!slip)
                    {
                        forwardCm = (w1 + w2 + w3 + w4) * 0.25f / MINIMAP_ENCODER_TICKS_PER_CM;
                        leftCm = (-w1 + w2 + w3 - w4) * 0.25f / MINIMAP_ENCODER_TICKS_PER_CM;
                        radians = loc->heading * 0.01745329252f;
                        xCm += forwardCm * sinf(radians) + leftCm * cosf(radians);
                        yCm += forwardCm * cosf(radians) - leftCm * sinf(radians);
                    }
                }

                MiniMapStore_SetPose(xCm, yCm, loc->heading);
                if (slip)
                {
                    MiniMapStore_PauseRecording(MINIMAP_RECORD_SLIP);
                }
                else if (xCm >= -32768.0f && xCm <= 32767.0f &&
                         yCm >= -32768.0f && yCm <= 32767.0f)
                {
                    MiniMapStore_RecordPositionCm((int16_t)xCm, (int16_t)yCm,
                                                  (int16_t)(loc->heading + 0.5f));
                }
                {
                    Lidar_DataTypeDef *lidar = Lidar_GetData();
                    if (lidar->scans != lastLidarScan)
                    {
                        lastLidarScan = lidar->scans;
                        if (lidar->online && status->recordOk && !slip)
                            MiniMapStore_RecordLidar(lidar->distanceMm);
                    }
                }
            }
        }
        /* 【不能用 vTaskDelayUntil】MPU6050/HMC5883L 不在线时, 一次 I2C 读
         * 可能花几十 ms。delayUntil 发现"已经错过唤醒时间"会立刻返回,
         * 于是本任务在 5 号优先级上连续执行(一路追赶), 把 UI/LED 饿死。 */
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

static void LidarTask(void *arg)
{
    TickType_t wake = xTaskGetTickCount();
    (void)arg;
    for (;;)
    {
        Task_Mark(TID_LIDAR);
        Lidar_Process(Get_Ms());
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(10));
    }
}

static void MissionTask(void *arg)
{
    TickType_t wake = xTaskGetTickCount();
    static uint32_t s_evadeUntil;      /* 反向撤离截止时刻(0=不在撤离) */
    static uint8_t  s_evadeLeftClear;  /* 撤离方向: 1=左侧更空, 车尾往左后方倒 */
    static uint32_t s_lastK230Frames;  /* K230运动帧计数, 用于检测新指令 */
    (void)arg;
    for (;;)
    {
        Task_Mark(TID_MISSION);
        uint32_t now = Get_Ms();
        if (g_mode == MODE_AVOID && !Estop_IsActive() &&
            (uint32_t)(now - s_missionMs) < AVOID_START_DELAY_MS)
        {
            /* AVOID entered: keep stopped for the first 4 seconds */
            s_evadeUntil = 0;
            s_evadeLeftClear = 0;
            s_lastK230Frames = LanyaCon_GetData()->frames;
            Car_Stop();
        }
        else if (g_mode == MODE_AVOID && !Estop_IsActive())
        {
            /* 协议v1后机械臂链路不再喂 LanyaCon: 这里只统计ESP蓝牙摇杆帧, 摇杆一动立即接管 */
            LanyaCon_DataTypeDef *remote = LanyaCon_GetData();
            uint8_t k230Cmd = (remote->frames != s_lastK230Frames);
            uint16_t front = Lidar_GetMinDistance(0, 45);   /* 柱子区(5~25度)已在雷达侧屏蔽 */
            uint8_t blocked = (front && front < AVOID_FRONT_NEAR_MM) ||
                              (g_distFixed > 0.0f && g_distFixed < 25.0f);

            s_lastK230Frames = remote->frames;

            if (k230Cmd)
            {
                /* 手动运动指令绝对优先, 不能随意打断: 撤离被指令打断立即取消,
                 * 本拍不投递任何避障命令(指令已由LanyaCon生效) */
                s_evadeUntil = 0;
            }
            else
            {
                if (blocked && !s_evadeUntil)
                {
                    /* 触发紧急避障: 开始反向撤离(内侧轮停转, 转弯更急) */
                    uint16_t left = Lidar_GetMinDistance(90, 45);
                    uint16_t right = Lidar_GetMinDistance(270, 45);
                    s_evadeLeftClear = (left >= right);
                    s_evadeUntil = now + AVOID_EVADE_MS;
                }
                if (s_evadeUntil && (int32_t)(now - s_evadeUntil) < 0)
                {
                    /* 改为原地旋转: 一侧轮前进一侧轮后退, 转向空的一侧, 几乎不产生前后位移 */
                    if (s_evadeLeftClear)
                        Car_PostLR(CAR_SRC_AVOID, -AVOID_BACK_SPEED, AVOID_BACK_SPEED);
                    else
                        Car_PostLR(CAR_SRC_AVOID, AVOID_BACK_SPEED, -AVOID_BACK_SPEED);
                }
                else
                {
                    s_evadeUntil = 0;
                    if (!blocked) Car_PostDir(CAR_SRC_AVOID, CAR_DIR_FORWARD, AVOID_FORWARD_SPEED);
                }
            }
        }
        else
        {
            s_evadeUntil = 0;
        }
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(100));
    }
}

static void CommTask(void *arg)
{
    TickType_t wake = xTaskGetTickCount();
    uint32_t lastTelemetry = 0;
    (void)arg;
    for (;;)
    {
        Task_Mark(TID_COMM);
        uint32_t now = Get_Ms();
        UARTHost_Process(now);
        ArmLink_Process(now);
        PickTask_Process(now);
        if ((uint32_t)(now - lastTelemetry) >= 100)
        { lastTelemetry = now; UARTHost_SendTelemetry(now); }
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(10));
    }
}

static void UiTask(void *arg)
{
    uint32_t lastKey = 0, lastLcd = 0;
    (void)arg;
    for (;;)
    {
        Task_Mark(TID_UI);
        uint32_t now = Get_Ms();
        if ((uint32_t)(now - lastKey) >= 50) { lastKey = now; Menu_KeyProcess(); }
        if ((uint32_t)(now - lastLcd) >= 300) { lastLcd = now; Menu_Refresh(); }
        Buzzer_Task();
        /* 本任务一次刷屏可能 50~100ms(远大于 10ms 周期), 用 vTaskDelay 保证
         * 每轮一定让出 CPU; 用 delayUntil 会"追赶式"连续执行, 反而饿死别的任务 */
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

/* 传感器任务: 超声波是"阻塞式"测距(无回波要等满30ms), 从 UiTask 挪出来以后
 * 屏幕刷新与按键响应不再被它拖住。优先级 3: 低于 Safety/Control/Nav/Mission/Lidar,
 * 高于 UI/Log, 保证 g_distFixed(20cm 急停判据) 的更新不会被刷屏挤掉。 */
static void SensorTask(void *arg)
{
    uint32_t lastFixed = 0, lastRadar = 0;
    (void)arg;
    for (;;)
    {
        Task_Mark(TID_SENSOR);
        uint32_t now = Get_Ms();
        if ((uint32_t)(now - lastFixed) >= 100)
        { lastFixed = now; g_distFixed = Ultrasonic_GetDistance(ULTRA_FIXED); }
        if ((uint32_t)(now - lastRadar) >= 300)
        { lastRadar = now; g_distRadar = Ultrasonic_GetDistance(ULTRA_RADAR); }
        vTaskDelay(pdMS_TO_TICKS(5));       /* 不用 vTaskDelayUntil: 内部阻塞会让它一路追赶 */
    }
}

static void LogTask(void *arg)
{
    TickType_t wake = xTaskGetTickCount();
    uint32_t lastMountMs = 0;
    uint8_t  mountTried  = 0;
    (void)arg;
    for (;;)
    {
        Task_Mark(TID_LOG);

        /* 【SD 挂载挪到这里(最低优先级)】原来在 BSP_Init 里同步挂载:
         * 卡慢/卡坏时 SD_Init 会长时间阻塞, 主界面永远出不来。
         * 现在先让 UI/按键跑起来, 再在后台挂; 失败就 5 秒后重试。 */
        if (!mountTried)
        {
            mountTried  = 1;
            lastMountMs = Get_Ms();
            Dbg_RawPuts("[NAV] mounting SD...");
            Dbg_RawPuts(NavLog_Init() ? " ok" : " FAILED (retry every 5s)");
            Dbg_RawPuts("\r\n");
        }
        else if (!NavLog_IsSdOk() && (uint32_t)(Get_Ms() - lastMountMs) >= 5000u)
        {
            lastMountMs = Get_Ms();
            Dbg_RawPuts("[NAV] retry SD mount...");
            Dbg_RawPuts(NavLog_Init() ? " ok" : " FAILED");
            Dbg_RawPuts("\r\n");
        }

        NavLog_Update(Get_Ms());
        NavLog_Service();       /* 执行其它任务挂过来的 SD 作业(存地图/刷盘/查容量) */
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(100));
    }
}

static void LedTask(void *arg)
{
    TickType_t wake = xTaskGetTickCount();
    (void)arg;
    for (;;)
    {
        Task_Mark(TID_LED);
        LED1_Toggle;
        App_IwdgFeed();     /* 可选看门狗: APP_USE_IWDG=0 时是空操作 */
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(500));
    }
}

#if APP_DIAG
static volatile uint16_t s_diagTick;

/* TIM7: 1kHz 更新中断, 只做"任务卡死"检测, 优先级最低(15), 不干扰控制 */
static void Diag_TimerInit(void)
{
    TIM_TimeBaseInitTypeDef tb;
    NVIC_InitTypeDef        nv;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM7, ENABLE);

    tb.TIM_Prescaler         = 84 - 1;          /* 84MHz -> 1MHz */
    tb.TIM_CounterMode       = TIM_CounterMode_Up;
    tb.TIM_Period            = 1000 - 1;        /* 1kHz */
    tb.TIM_ClockDivision     = TIM_CKD_DIV1;
    tb.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(TIM7, &tb);

    TIM_ClearITPendingBit(TIM7, TIM_IT_Update);
    TIM_ITConfig(TIM7, TIM_IT_Update, ENABLE);

    nv.NVIC_IRQChannel                   = TIM7_IRQn;
    nv.NVIC_IRQChannelPreemptionPriority = 15;
    nv.NVIC_IRQChannelSubPriority        = 0;
    nv.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&nv);

    TIM_Cmd(TIM7, ENABLE);
}

void TIM7_IRQHandler(void)
{
    static uint32_t last[TID_NUM];
    static uint8_t  miss[TID_NUM];
    uint8_t i;

    if (TIM_GetITStatus(TIM7, TIM_IT_Update) == RESET) return;
    TIM_ClearITPendingBit(TIM7, TIM_IT_Update);

    if (++s_diagTick < 1000) return;            /* 每秒检查一次 */
    s_diagTick = 0;

    for (i = 0; i < (uint8_t)TID_NUM; i++)
    {
        if (s_alive[i] == last[i])
        {
            if (miss[i] < 255) miss[i]++;
            if (miss[i] == 3)                   /* 连续 3 秒没动 -> 报一次 */
            {
                Dbg_RawPuts("[WD] stall: ");
                Dbg_RawPuts(s_taskName[i]);
                Dbg_RawPuts(" (3s no progress)\r\n");
            }
        }
        else
        {
            miss[i] = 0;
            last[i] = s_alive[i];
        }
    }
}
#endif

volatile const char *g_stackOverflowTask;
void vApplicationStackOverflowHook(TaskHandle_t task, char *name)
{
    (void)task;
    g_stackOverflowTask = name;
    Dbg_RawPuts("\r\n[OVF] stack overflow, task=");
    Dbg_RawPuts(name ? name : "?");
    Dbg_RawPuts("\r\n");
    taskDISABLE_INTERRUPTS();
    for (;;);
}

void vApplicationMallocFailedHook(void)
{
    Dbg_RawPuts("\r\n[HEAP] pvPortMalloc failed, free=");
    Dbg_RawU32((uint32_t)xPortGetFreeHeapSize());
    Dbg_RawPuts("\r\n");
    taskDISABLE_INTERRUPTS();
    for (;;);
}

void vAssertCalled(const char *file, unsigned long line)
{
    Dbg_RawPuts("\r\n[ASSERT] ");
    Dbg_RawPuts(file ? file : "?");
    Dbg_RawPuts(": ");
    Dbg_RawU32((uint32_t)line);
    Dbg_RawPuts("\r\n");
    __disable_irq();
    for (;;);
}
