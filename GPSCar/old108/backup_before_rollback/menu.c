#include "menu.h"
#include <stdio.h>
#include <math.h>
#include <string.h>
#include "FreeRTOS.h"
#include "task.h"
#include "delay.h"
#include "timer.h"
#include "lcd_spi_154.h"
#include "led.h"
#include "motor.h"
#include "encoder.h"
#include "car.h"
#include "sensor_adc.h"
#include "buzzer.h"
#include "car_led.h"
#include "car_key.h"
#include "location.h"
#include "gps.h"
#include "navlog.h"
#include "mapview.h"
#include "arm_link.h"
#include "pick_task.h"
#include "uart_host.h"
#include "bluetooth.h"
#include "lidar.h"
#include "hmc5883l.h"
#include "servo.h"
#include "estop.h"
#include "map_store.h"
#include "lanyacon.h"
#include "task_lxp.h"
#include "push_return.h"
#include "ff.h"

static const char *s_modeName[MODE_NUM] =
{
    "IDLE  ", "MANUAL", "PATROL", "SCAN  ", "APPRCH", "ALIGN ", "WAIT  ", "UNLOAD",
    "CHECK ", "RETURN", "ESTOP ", "AVOID ", "RADAR ", "VISION", "HAND  "
};

typedef enum
{
    PAGE_HOME = 0,
    PAGE_MOTOR,
    PAGE_LIDAR,
    PAGE_SENSOR,
    PAGE_MPU,
    PAGE_HMC,
    PAGE_GPS,
    PAGE_BD,
    PAGE_COMM,
    PAGE_MAP,
    PAGE_TF,
    PAGE_IO,
    PAGE_DEBUG,
    PAGE_SPECIAL,
    PAGE_NUM
} MenuPage_TypeDef;

#define HOME_TILE_COUNT  7
#define HOME_VISIBLE     6

static uint8_t s_page = PAGE_HOME;
static uint8_t s_homeSelection;
static uint8_t s_homeOffset;
static uint8_t s_commView;
static uint8_t s_bdSentence;
static uint8_t s_mapView;
static uint8_t s_lidarView;

static const uint8_t s_homePages[HOME_TILE_COUNT] =
{
    PAGE_MOTOR, PAGE_LIDAR, PAGE_MPU, PAGE_MAP, PAGE_COMM, PAGE_TF, PAGE_SPECIAL
};

static const struct { GPIO_TypeDef *port; uint16_t pin; } s_motorDirPin[4][2] =
{
    { {M1_IN1_PORT, M1_IN1_PIN}, {M1_IN2_PORT, M1_IN2_PIN} },
    { {M2_IN1_PORT, M2_IN1_PIN}, {M2_IN2_PORT, M2_IN2_PIN} },
    { {M3_IN1_PORT, M3_IN1_PIN}, {M3_IN2_PORT, M3_IN2_PIN} },
    { {M4_IN1_PORT, M4_IN1_PIN}, {M4_IN2_PORT, M4_IN2_PIN} },
};

static void Menu_SelfTestStart(void);
static void Menu_SelfTestTick(void);
static void Menu_PageHome(void);
static void Menu_PageComm(void);
static void Menu_PageDebug(void);
static void Menu_PageMotor(void);
static void Menu_PageLidar(void);
static void Menu_PageLidarPacket(void);
static void Menu_PageSensor(void);
static void Menu_PageMpu(void);
static void Menu_PageHmc(void);
static void Menu_PageGps(void);
static void Menu_PageBd(void);
static void Menu_PageIO(void);
static void Menu_PageMap(void);
static void Menu_PageMapTask(void);
static void Menu_PageTf(void);
static void Menu_PageSpecial(void);
static void Menu_DrawSuperBrake(void);

static void Gui_Text(uint16_t x, uint16_t y, char *text, uint32_t color)
{
    LCD_SetColor(color);
    LCD_DisplayString(x, y, text);
}

static void Gui_Text12(uint16_t x, uint16_t y, char *text, uint32_t color)
{
    LCD_SetAsciiFont(&ASCII_Font12);
    Gui_Text(x, y, text, color);
    LCD_SetAsciiFont(&ASCII_Font16);
}

static void Gui_Box(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint32_t border, uint32_t fill)
{
    if (fill)
    {
        LCD_SetColor(fill);
        LCD_FillRect(x, y, w, h);
    }
    LCD_SetColor(border);
    LCD_DrawRect(x, y, w, h);
}

static void Gui_Bar(uint16_t x, uint16_t y, uint16_t w, uint16_t h,
                    int32_t value, int32_t maximum, uint32_t color)
{
    uint16_t fill;
    if (maximum <= 0) maximum = 1;
    if (value < 0) value = 0;
    if (value > maximum) value = maximum;
    fill = (uint16_t)((uint32_t)(w - 2) * (uint32_t)value / (uint32_t)maximum);
    LCD_SetColor(DARK_GREY);
    LCD_DrawRect(x, y, w, h);
    if (fill)
    {
        LCD_SetColor(color);
        LCD_FillRect(x + 1, y + 1, fill, h - 2);
    }
}

static void Gui_Clipped(uint16_t x, uint16_t y, const char *text, uint8_t length, uint32_t color)
{
    char buf[33];
    if (length > 32) length = 32;
    strncpy(buf, text, length);
    buf[length] = 0;
    Gui_Text12(x, y, buf, color);
}

const char *Menu_GetModeName(void)
{
    if (g_mode >= MODE_NUM) return "???  ";
    return s_modeName[g_mode];
}

void Menu_SplashScreen(void)
{
    LCD_ShowNumMode(Fill_Space);
    LCD_SetBackColor(LCD_BLACK);
    LCD_Clear();
    LCD_SetAsciiFont(&ASCII_Font20);
    Gui_Text(20, 90, "Smart Car", LCD_CYAN);
    LCD_SetAsciiFont(&ASCII_Font16);
    Gui_Text(20, 120, "STM32F407ZGT6", LCD_WHITE);
    Buzzer_Beep(2000, 80);
    Delay_ms(800);
}

static void Menu_SetPage(uint8_t page)
{
    if (page >= PAGE_NUM) page = PAGE_HOME;
    if (s_page != page) LCD_Clear();
    if (page == PAGE_COMM && s_page != PAGE_COMM) s_commView = 0;
    if (page == PAGE_MAP && s_page != PAGE_MAP) s_mapView = 0;
    if (page == PAGE_LIDAR && s_page != PAGE_LIDAR) s_lidarView = 0;
    s_page = page;
}

static void Menu_StepView(int direction)
{
    static const uint8_t sensorPages[] = { PAGE_LIDAR, PAGE_SENSOR };
    static const uint8_t motionPages[] = { PAGE_MPU, PAGE_HMC, PAGE_GPS, PAGE_BD };
    static const uint8_t systemPages[] = { PAGE_TF, PAGE_IO, PAGE_DEBUG };
    const uint8_t *pages = 0;
    uint8_t count = 0;
    uint8_t i;

    if (s_page == PAGE_LIDAR || s_page == PAGE_SENSOR)
    {
        pages = sensorPages;
        count = sizeof(sensorPages);
    }
    else if (s_page == PAGE_MPU || s_page == PAGE_HMC || s_page == PAGE_GPS || s_page == PAGE_BD)
    {
        pages = motionPages;
        count = sizeof(motionPages);
    }
    else if (s_page == PAGE_TF || s_page == PAGE_IO || s_page == PAGE_DEBUG)
    {
        pages = systemPages;
        count = sizeof(systemPages);
    }
    if (!pages || count < 2) return;
    for (i = 0; i < count; i++) if (pages[i] == s_page) break;
    Menu_SetPage(pages[(i + count + direction) % count]);
}

static void Menu_HomeMove(int direction)
{
    s_homeSelection = (s_homeSelection + HOME_TILE_COUNT + direction) % HOME_TILE_COUNT;
    if (s_homeSelection < s_homeOffset) s_homeOffset = s_homeSelection;
    else if (s_homeSelection >= s_homeOffset + HOME_VISIBLE)
        s_homeOffset = s_homeSelection - HOME_VISIBLE + 1;
}

static void Menu_SelectSpecial(int direction)
{
    int next = (int)g_task_lxp + direction;
    int count = SpecialTask_GetCount();
    if (next < 1) next = count;
    if (next > count) next = 1;
    SpecialTask_Select((uint8_t)next);
}

void Menu_KeyProcess(void)
{
    uint8_t key;
    uint8_t ev;

    Menu_SelfTestTick();
    /* CarKey_Poll() moved to SafetyTask (5 ms). Key sampling no longer depends
     * on this task getting CPU, so a slow LCD page / a starved UI task can not
     * swallow key presses any more. */
    while ((ev = CarKey_GetEvent(&key)) != CAR_KEY_EVENT_NONE)
    {
        if (ev == CAR_KEY_EVENT_LONG)
        {
            if (key == CAR_KEY4)
            {
                /* 超级制动: 任意页面长按K4(3s)手动进入/退出 */
                uint8_t brkOn = (uint8_t)!Car_SuperBrakeActive();
                Car_SuperBrake(brkOn);
                Buzzer_BeepAsync(brkOn ? 2600 : 1200, brkOn ? 300 : 150);
                LCD_Clear();
                printf("[BRK] super brake %s\r\n", brkOn ? "ON" : "OFF");
            }
            else if (key == CAR_KEY5)
            {
                Menu_SetPage(PAGE_HOME);
            }
            else if (s_page == PAGE_MAP)
            {
                if (key == CAR_KEY1 && s_mapView == 1) MapView_ZoomOut();
                else if (key == CAR_KEY2 && s_mapView == 1) MapView_ZoomIn();
                else if (key == CAR_KEY3 && s_mapView != 2)
                {
                    NavLog_Clear();
                    MapView_NotifyCleared();
                    LCD_Clear();
                    printf("[MAP] track cleared\r\n");
                }
                Buzzer_BeepAsync(1800, 40);
            }
            else if (s_page == PAGE_LIDAR && (key == CAR_KEY1 || key == CAR_KEY2))
            {
                Lidar_AdjustMotorPwm(key == CAR_KEY1 ? -50 : 50);
                Buzzer_BeepAsync(2200, 30);
            }
            continue;
        }
        if (ev != CAR_KEY_EVENT_PRESS) continue;

        if (key == CAR_KEY5)
        {
            if (s_page == PAGE_SENSOR) Menu_SetPage(PAGE_LIDAR);
            else if (s_page == PAGE_HMC || s_page == PAGE_GPS || s_page == PAGE_BD) Menu_SetPage(PAGE_MPU);
            else if (s_page == PAGE_IO || s_page == PAGE_DEBUG) Menu_SetPage(PAGE_TF);
            else Menu_SetPage(PAGE_HOME);
            continue;
        }
        if (key == CAR_KEY3)
        {
            App_SwitchMode();
            continue;
        }
        if (s_page == PAGE_HOME)
        {
            if (key == CAR_KEY1) Menu_HomeMove(-1);
            else if (key == CAR_KEY2) Menu_HomeMove(1);
            else if (key == CAR_KEY4) Menu_SetPage(s_homePages[s_homeSelection]);
            continue;
        }

        switch (key)
        {
            case CAR_KEY1:
                if (s_page == PAGE_LIDAR)
                {
                    if (s_lidarView) { s_lidarView = 0; LCD_Clear(); }
                    else Menu_SetPage(PAGE_SENSOR);
                }
                else if (s_page == PAGE_MAP) { s_mapView = (s_mapView + 2) % 3; LCD_Clear(); }
                else if (s_page == PAGE_SPECIAL) Menu_SelectSpecial(-1);
                else if (s_page == PAGE_COMM) s_commView = (s_commView + 2) % 3;
                else Menu_StepView(-1);
                break;
            case CAR_KEY2:
                if (s_page == PAGE_LIDAR)
                {
                    if (!s_lidarView) { s_lidarView = 1; LCD_Clear(); }
                    else Menu_SetPage(PAGE_SENSOR);
                }
                else if (s_page == PAGE_MAP) { s_mapView = (s_mapView + 1) % 3; LCD_Clear(); }
                else if (s_page == PAGE_SPECIAL) Menu_SelectSpecial(1);
                else if (s_page == PAGE_COMM) s_commView = (s_commView + 1) % 3;
                else Menu_StepView(1);
                break;
            case CAR_KEY4:
                if (s_page == PAGE_MOTOR) Menu_SelfTestStart();
                else if (s_page == PAGE_MAP && s_mapView == 2)
                {
                    NavLog_RequestNewTask();
                    Buzzer_BeepAsync(2400, 50);
                }
                else if (s_page == PAGE_MAP) Menu_MapSave();
                else if (s_page == PAGE_SPECIAL) SpecialTask_Start(g_task_lxp);
                else if (s_page == PAGE_BD) s_bdSentence ^= 1;
                else if (s_page == PAGE_TF)
                {
                    NavLog_Sync();
                    Buzzer_BeepAsync(2400, 50);
                }
                else if (s_page == PAGE_LIDAR)
                {
                    Lidar_SetMotorEnabled(!Lidar_GetData()->motorOn);
                    Buzzer_BeepAsync(2200, 40);
                }
                break;
            default:
                break;
        }
    }
}

static void Menu_DrawSuperBrake(void)
{
    static uint8_t s_shown;
    uint8_t on = Car_SuperBrakeActive();
    if (on != s_shown)
    {
        /* 状态刚变化: 全屏重画一次, 防止横幅残留 */
        s_shown = on;
        LCD_Clear();
        return;
    }
    if (!on) return;
    LCD_SetColor(LCD_RED);
    LCD_FillRect(0, 96, 240, 44);
    Gui_Text(52, 100, "SUPER BRAKE", LCD_WHITE);
    Gui_Text12(40, 120, "hold K4 3s to release", LCD_WHITE);
}

static void Menu_DrawHeader(void)
{
    const PushReturn_Status_TypeDef *push = PushReturn_GetStatus();
    char value[24];
    LCD_SetAsciiFont(&ASCII_Font16);
    LCD_ClearRect(0, 0, 240, 18);
    if (s_page == PAGE_LIDAR)
    {
        Gui_Text(4, 0, s_lidarView ? "LIDAR>PACKET" : "LIDAR>RADAR", LCD_CYAN);
    }
    else if (s_page == PAGE_MAP)
    {
        snprintf(value, sizeof(value), "MAP>TASK_%u", (unsigned)NavLog_GetTaskId());
        Gui_Text(4, 0, value, LCD_CYAN);
    }
    else
    {
        Gui_Text(4, 0, s_page == PAGE_HOME ? "SMART CAR" : (char *)
            ((const char *[]){ "HOME", "MOTOR", "X3PRO", "SENSOR", "MPU6050", "HMC5883L",
                               "GPS", "BD RAW", "ESP32", "MAP", "TF CARD", "IO", "DEBUG", "SPECIAL" })[s_page], LCD_CYAN);
    }
    Gui_Text(104, 0, (char *)Menu_GetModeName(), LCD_YELLOW);
    if (push->state == PUSH_RETURN_PUSHED) Gui_Text12(160, 4, "PUSH", LIGHT_YELLOW);
    else if (push->state == PUSH_RETURN_RETURNING) Gui_Text12(160, 4, "RET", LIGHT_CYAN);
    else if (push->state == PUSH_RETURN_CHECK || push->state == PUSH_RETURN_ABORT)
        Gui_Text12(160, 4, "CHK", LIGHT_RED);
    snprintf(value, sizeof(value), "%.1fV", SensorADC_GetVoltage(ADC_CH_POWER1));
    Gui_Text(192, 0, value, LIGHT_GREEN);
}

static void Menu_DrawFooter(void)
{
    LCD_ClearRect(0, 222, 240, 18);
    if (s_page == PAGE_HOME)
        Gui_Text12(4, 226, "K1/2 Sel K4 Open K3 Mod hK4BRK", LIGHT_GREY);
    else if (s_page == PAGE_MAP)
        Gui_Text12(4, 226, s_mapView == 2 ? "K1/2 View  K4 New TASK  K5 Cancel" :
                   (s_mapView ? "K1/2 View holdK1/2 Zoom K4 Save K5" :
                    "K1/2 View K4 Save holdK3 Clr K5"), LIGHT_GREY);
    else if (s_page == PAGE_LIDAR)
        Gui_Text12(4, 226, "K1/2 View holdK1/2 PWM K4 Motor K5", LIGHT_GREY);
    else if (s_page == PAGE_MOTOR)
        Gui_Text12(4, 226, "K4 Self test  K3 Mode  K5 Back", LIGHT_GREY);
    else if (s_page == PAGE_SPECIAL)
        Gui_Text12(4, 226, "K1/2 Task  K4 Start/Restart  K5 Back", LIGHT_GREY);
    else if (s_page == PAGE_COMM)
        Gui_Text12(4, 226, "K1/2 Status/ESP/ARM  K5 Back", LIGHT_GREY);
    else if (s_page == PAGE_BD)
        Gui_Text12(4, 226, "K1/2 View  K4 GGA/RMC  K5 Back", LIGHT_GREY);
    else
        Gui_Text12(4, 226, "K1/2 View  K4 Action  K3 Mode  K5 Back", LIGHT_GREY);
}

void Menu_Refresh(void)
{
    Menu_DrawHeader();
    if (s_page != PAGE_MAP) LCD_ClearRect(0, 18, 240, 204);
    switch (s_page)
    {
        case PAGE_HOME:   Menu_PageHome(); break;
        case PAGE_COMM:   Menu_PageComm(); break;
        case PAGE_MOTOR:  Menu_PageMotor(); break;
        case PAGE_LIDAR:  Menu_PageLidar(); break;
        case PAGE_SENSOR: Menu_PageSensor(); break;
        case PAGE_MPU:    Menu_PageMpu(); break;
        case PAGE_HMC:    Menu_PageHmc(); break;
        case PAGE_GPS:    Menu_PageGps(); break;
        case PAGE_BD:     Menu_PageBd(); break;
        case PAGE_IO:     Menu_PageIO(); break;
        case PAGE_MAP:    Menu_PageMap(); break;
        case PAGE_TF:     Menu_PageTf(); break;
        case PAGE_DEBUG:  Menu_PageDebug(); break;
        case PAGE_SPECIAL: Menu_PageSpecial(); break;
        default:          Menu_SetPage(PAGE_HOME); break;
    }
    if (s_page != PAGE_MAP) MapView_Refresh(0);
    Menu_DrawSuperBrake();
    Menu_DrawFooter();
}

void Menu_MapSave(void)
{
    Gui_Text12(4, 212, "Saving map to SD...", LIGHT_YELLOW);
    MiniMapStore_RetryCross();
    NavLog_RequestSaveMap();
    Buzzer_BeepAsync(2400, 40);
}

static void Menu_DrawIcon(uint8_t icon, uint16_t cx, uint16_t cy, uint32_t color)
{
    uint8_t i;
    LCD_SetColor(color);
    switch (icon)
    {
        case 0:
            LCD_DrawRect(cx - 16, cy - 10, 32, 22);
            LCD_DrawRect(cx - 10, cy - 16, 20, 8);
            LCD_FillRect(cx - 20, cy - 8, 4, 8);
            LCD_FillRect(cx + 16, cy - 8, 4, 8);
            LCD_FillRect(cx - 20, cy + 6, 4, 8);
            LCD_FillRect(cx + 16, cy + 6, 4, 8);
            break;
        case 1:
            LCD_DrawCircle(cx, cy, 16);
            LCD_DrawCircle(cx, cy, 7);
            LCD_DrawLine(cx, cy, cx + 13, cy - 10);
            break;
        case 2:
            LCD_DrawCircle(cx, cy, 17);
            LCD_DrawLine(cx - 20, cy, cx + 20, cy);
            LCD_DrawLine(cx, cy - 20, cx, cy + 20);
            LCD_DrawLine(cx, cy, cx + 8, cy - 13);
            break;
        case 3:
            LCD_DrawRect(cx - 17, cy - 16, 34, 32);
            LCD_DrawLine_V(cx - 6, cy - 16, 32);
            LCD_DrawLine_V(cx + 6, cy - 16, 32);
            LCD_DrawLine(cx - 14, cy + 9, cx + 13, cy - 10);
            break;
        case 4:
            for (i = 0; i < 4; i++) LCD_FillRect(cx - 18 + i * 10, cy + 12 - i * 8, 6, 5 + i * 8);
            break;
        case 5:
            LCD_DrawRect(cx - 14, cy - 18, 28, 36);
            LCD_DrawLine_H(cx - 7, cy - 11, 14);
            LCD_DrawRect(cx - 8, cy + 1, 16, 10);
            break;
        default:
            LCD_DrawLine(cx - 17, cy - 11, cx + 12, cy - 11);
            LCD_DrawLine(cx + 12, cy - 11, cx + 4, cy - 18);
            LCD_DrawLine(cx + 12, cy - 11, cx + 4, cy - 4);
            LCD_DrawLine(cx + 17, cy + 12, cx - 12, cy + 12);
            LCD_DrawLine(cx - 12, cy + 12, cx - 4, cy + 5);
            LCD_DrawLine(cx - 12, cy + 12, cx - 4, cy + 19);
            break;
    }
}

static void Menu_PageHome(void)
{
    static const char *names[HOME_TILE_COUNT] = { "DRIVE", "LIDAR", "MOTION", "MAP", "ESP32", "SYSTEM", "SPECIAL" };
    static const uint32_t colors[HOME_TILE_COUNT] = { LIGHT_GREEN, LIGHT_CYAN, LIGHT_MAGENTA, LCD_YELLOW, LIGHT_BLUE, LIGHT_GREY, LIGHT_RED };
    uint8_t i;
    uint8_t item;
    uint16_t x;
    uint16_t y;
    char pushState[16];
    const PushReturn_Status_TypeDef *push = PushReturn_GetStatus();
    const SpecialTask_Status_TypeDef *special = SpecialTask_GetStatus();

    LCD_SetAsciiFont(&ASCII_Font16);
    Gui_Text(4, 22, "Smart Picking Car", LCD_WHITE);
    if (Estop_IsActive())
        Gui_Text(156, 22, "ESTOP", LIGHT_RED);
    else if (special->active)
    {
        snprintf(pushState, sizeof(pushState), "T:%s", SpecialTask_GetStateName());
        Gui_Text12(156, 24, pushState, special->state == TASK_STATE_ERROR ? LIGHT_RED :
                   (special->state == TASK_STATE_RETURNING || special->state == TASK_STATE_FULL ?
                    LIGHT_YELLOW : LIGHT_GREEN));
    }
    else
    {
        snprintf(pushState, sizeof(pushState), "P:%s", PushReturn_GetStateName(push->state));
        Gui_Text12(156, 24, pushState,
                   push->state == PUSH_RETURN_CHECK || push->state == PUSH_RETURN_ABORT ? LIGHT_RED :
                   (push->state == PUSH_RETURN_DONE ? LIGHT_GREEN :
                    (push->state == PUSH_RETURN_WAIT ? LIGHT_GREY : LIGHT_CYAN)));
    }
    Gui_Text12(212, 27, s_homeOffset ? "2/2" : "1/2", LIGHT_GREY);
    for (i = 0; i < HOME_VISIBLE; i++)
    {
        item = s_homeOffset + i;
        x = 4 + (i % 3) * 78;
        y = 46 + (i / 3) * 84;
        Gui_Box(x, y, 72, 76, item == s_homeSelection ? LCD_WHITE : DARK_GREY,
                item == s_homeSelection ? DARK_BLUE : LCD_BLACK);
        Menu_DrawIcon(item, x + 36, y + 26, colors[item]);
        Gui_Text12(x + (72 - strlen(names[item]) * 6) / 2, y + 54, (char *)names[item],
                   item == s_homeSelection ? LCD_WHITE : colors[item]);
    }
}

static void Menu_PageMotor(void)
{
    static const char *position[4] = { "LF", "LR", "RF", "RR" };
    const PushReturn_Status_TypeDef *push = PushReturn_GetStatus();
    uint8_t i;
    char line[48];

    LCD_SetAsciiFont(&ASCII_Font16);
    for (i = 0; i < MOTOR_NUM; i++)
    {
        uint16_t y = 26 + i * 44;
        int32_t feedback = Car_GetSpeed(i);
        if (feedback < 0) feedback = -feedback;
        snprintf(line, sizeof(line), "M%d %s T%d F%d", i + 1, position[i], Car_GetTarget(i), Car_GetSpeed(i));
        Gui_Text(4, y, line, LCD_WHITE);
        Gui_Bar(4, y + 19, 142, 12, feedback, 100, LIGHT_CYAN);
        snprintf(line, sizeof(line), "P:%d", Motor_GetPwm(i));
        Gui_Text12(158, y + 18, line, LIGHT_YELLOW);
    }
    snprintf(line, sizeof(line), "Push:%s D:%ucm E:%lu", PushReturn_GetStateName(push->state),
             (unsigned)(push->distanceCm + 0.5f), (unsigned long)push->errorTicks);
    Gui_Text12(4, 192, line, push->state == PUSH_RETURN_CHECK || push->state == PUSH_RETURN_ABORT ?
               LIGHT_RED : (push->state == PUSH_RETURN_DONE ? LIGHT_GREEN : LIGHT_CYAN));
    snprintf(line, sizeof(line), "%s:%s T%u C%u", PushReturn_GetStateName(push->state),
             PushReturn_GetReasonName(push->reason), push->triggers, push->completions);
    Gui_Text12(4, 204, line, LIGHT_GREY);
}

static void Menu_PageLidarPacket(void)
{
    Lidar_DataTypeDef *lidar = Lidar_GetData();
    char line[96];
    char raw[25];
    uint8_t count = lidar->rxBytes >= 8 ? 8 : (uint8_t)lidar->rxBytes;
    uint8_t start = lidar->rxBytes >= 8 ? lidar->lastRxIndex : 0;
    uint8_t i;

    for (i = 0; i < count; i++)
        snprintf(&raw[i * 3], 4, "%02X ", lidar->lastRx[(start + i) & 0x07u]);
    raw[count * 3] = 0;

    Gui_Text12(4, 24, "USART3 115200 8N1 DMA1024", LIGHT_CYAN);
    if (lidar->rxBytes)
        snprintf(line, sizeof(line), "RX:%lu B  Age:%lu ms", (unsigned long)lidar->rxBytes,
                 (unsigned long)(Get_Ms() - lidar->lastRxMs));
    else
        snprintf(line, sizeof(line), "RX:0 B  no serial data");
    Gui_Text12(4, 42, line, lidar->rxBytes ? LIGHT_GREEN : LIGHT_RED);
    snprintf(line, sizeof(line), "Packet:%lu  Error:%lu",
             (unsigned long)lidar->packets, (unsigned long)lidar->errors);
    Gui_Text12(4, 60, line, lidar->errors ? LIGHT_YELLOW : LCD_WHITE);
    snprintf(line, sizeof(line), "Node:%lu  Scan:%lu",
             (unsigned long)lidar->nodes, (unsigned long)lidar->scans);
    Gui_Text12(4, 78, line, LCD_WHITE);
    snprintf(line, sizeof(line), "Points:%u  RPM:%u", lidar->points, lidar->rpm);
    Gui_Text12(4, 96, line, LCD_WHITE);
    if (lidar->lastLsn)
        snprintf(line, sizeof(line), "CT:%02X  LSN:%u", lidar->lastCt, lidar->lastLsn);
    else
        snprintf(line, sizeof(line), "CT:--  LSN:--");
    Gui_Text12(4, 114, line, LCD_WHITE);
    snprintf(line, sizeof(line), "FSA:%04X  LSA:%04X", lidar->lastFsa, lidar->lastLsa);
    Gui_Text12(4, 132, line, LCD_WHITE);
    if (lidar->lastLsn)
        snprintf(line, sizeof(line), "CS:%04X/%04X %s", lidar->lastChecksum,
                 lidar->lastCalculated, lidar->lastPacketOk ? "OK" : "BAD");
    else
        snprintf(line, sizeof(line), "CS: waiting complete packet");
    Gui_Text12(4, 150, line, lidar->lastLsn && !lidar->lastPacketOk ? LIGHT_RED : LCD_WHITE);
    snprintf(line, sizeof(line), "Raw:%s", raw);
    Gui_Text12(4, 168, line, LIGHT_CYAN);
    Gui_Text12(4, 186, "5V supply, TX->PD9, common GND", LIGHT_GREY);
    if (!lidar->rxBytes)
        Gui_Text12(4, 202, "No RX: check power, GND and TX->PD9", LIGHT_RED);
    else if (!lidar->packets)
        Gui_Text12(4, 202, "RX only: check 115200 and 55AA frames", LIGHT_YELLOW);
    else if (!lidar->lastPacketOk)
        Gui_Text12(4, 202, "Last packet checksum BAD", LIGHT_RED);
    else if (!lidar->online)
        Gui_Text12(4, 202, "Packet timeout; check motor and stream", LIGHT_YELLOW);
    else
        Gui_Text12(4, 202, "55AA packets OK; walls->current map", LIGHT_GREEN);
}

static void Menu_PageLidar(void)
{
    Lidar_DataTypeDef *lidar = Lidar_GetData();
    uint16_t angle;
    char line[64];
    const uint16_t cx = 78;
    const uint16_t cy = 106;

    if (s_lidarView) { Menu_PageLidarPacket(); return; }

    LCD_SetColor(DARK_GREY);
    LCD_DrawCircle(cx, cy, 64);
    LCD_DrawCircle(cx, cy, 42);
    LCD_DrawCircle(cx, cy, 21);
    LCD_DrawLine_H(cx - 64, cy, 128);
    LCD_DrawLine_V(cx, cy - 64, 128);
    for (angle = 0; angle < 360; angle += 3)
    {
        uint16_t distance = lidar->distanceMm[angle];
        uint16_t radius;
        uint16_t x;
        uint16_t y;
        float radians;
        if (!distance) continue;
        if (distance > 4000) distance = 4000;
        radius = (uint16_t)(8 + (uint32_t)distance * 56 / 4000);
        radians = angle * 0.01745329252f;
        x = (uint16_t)(cx + (int16_t)(sinf(radians) * radius));
        y = (uint16_t)(cy - (int16_t)(cosf(radians) * radius));
        LCD_DrawPoint(x, y, distance < 600 ? LIGHT_RED : LIGHT_GREEN);
    }
    Gui_Text12(66, 34, "F", LIGHT_GREY);
    snprintf(line, sizeof(line), "MASK %u-%u", LIDAR_ARM_MASK_START_DEG, LIDAR_ARM_MASK_END_DEG);
    Gui_Text12(48, 202, line, LIGHT_YELLOW);

    LCD_SetAsciiFont(&ASCII_Font16);
    Gui_Text(150, 28, "X3Pro", LIGHT_CYAN);
    Gui_Text(200, 28, lidar->online ? "ON" : "OFF", lidar->online ? LIGHT_GREEN : LIGHT_RED);
    Gui_Text12(150, 46, "115200 8N1", LIGHT_GREY);
    snprintf(line, sizeof(line), "RPM:%u", lidar->rpm);
    Gui_Text12(150, 62, line, LCD_WHITE);
    snprintf(line, sizeof(line), "Pts:%u", lidar->points);
    Gui_Text12(150, 78, line, LCD_WHITE);
    snprintf(line, sizeof(line), "Pkt:%lu", (unsigned long)lidar->packets);
    Gui_Text12(150, 94, line, LCD_WHITE);
    snprintf(line, sizeof(line), "Err:%lu", (unsigned long)lidar->errors);
    Gui_Text12(150, 110, line, lidar->errors ? LIGHT_YELLOW : LCD_WHITE);
    snprintf(line, sizeof(line), "PWM:%u%%", lidar->motorPwm / 10);
    Gui_Text12(150, 132, line, LIGHT_YELLOW);
    Gui_Bar(150, 150, 80, 12, lidar->motorOn ? lidar->motorPwm : 0, 1000, LIGHT_YELLOW);
    Gui_Text12(150, 174, lidar->motorOn ? "MOTOR RUN" : "MOTOR STOP", LIGHT_CYAN);
    snprintf(line, sizeof(line), "F:%u L:%u R:%u B:%u cm", Lidar_GetMinDistance(0, 20) / 10,
             Lidar_GetMinDistance(90, 20) / 10, Lidar_GetMinDistance(270, 20) / 10,
             Lidar_GetMinDistance(180, 20) / 10);
    Gui_Text12(4, 188, line, LIGHT_YELLOW);
}

static void Menu_PageSensor(void)
{
    char line[48];
    LCD_SetAsciiFont(&ASCII_Font16);
    Gui_Text(4, 26, "Front ultrasonic", LIGHT_CYAN);
    snprintf(line, sizeof(line), "%.0f cm", g_distFixed);
    Gui_Text(164, 26, line, LCD_WHITE);
    Gui_Bar(4, 44, 226, 12, (int32_t)g_distFixed, 300, LIGHT_CYAN);
    Gui_Text(4, 66, "Radar ultrasonic", LIGHT_CYAN);
    snprintf(line, sizeof(line), "%.0f cm", g_distRadar);
    Gui_Text(164, 66, line, LCD_WHITE);
    Gui_Bar(4, 84, 226, 12, (int32_t)g_distRadar, 300, LIGHT_CYAN);

    snprintf(line, sizeof(line), "PWR1 %.2fV   PWR2 %.2fV", SensorADC_GetVoltage(ADC_CH_POWER1),
             SensorADC_GetVoltage(ADC_CH_POWER2));
    Gui_Text12(4, 110, line, LIGHT_GREEN);
    Gui_Bar(4, 128, 226, 12, (int32_t)(SensorADC_GetVoltage(ADC_CH_POWER1) * 100), 1500, LIGHT_GREEN);
    snprintf(line, sizeof(line), "Light %u  %.2fV", SensorADC_GetRaw(ADC_CH_LIGHT),
             SensorADC_GetVoltage(ADC_CH_LIGHT));
    Gui_Text12(4, 150, line, LIGHT_YELLOW);
    Gui_Bar(4, 166, 226, 10, SensorADC_GetRaw(ADC_CH_LIGHT), 4095, LIGHT_YELLOW);
    snprintf(line, sizeof(line), "Humi  %u  %.2fV", SensorADC_GetRaw(ADC_CH_HUMIDITY),
             SensorADC_GetVoltage(ADC_CH_HUMIDITY));
    Gui_Text12(4, 184, line, LIGHT_MAGENTA);
    Gui_Bar(4, 200, 226, 10, SensorADC_GetRaw(ADC_CH_HUMIDITY), 4095, LIGHT_MAGENTA);
}

static void Menu_PageMpu(void)
{
    float acc[3];
    float gyro[3];
    float gyroZ;
    char line[48];
    uint8_t i;

    LCD_SetAsciiFont(&ASCII_Font16);
    if (!g_mpuOK)
    {
        Gui_Text(4, 28, "MPU6050: NOT FOUND", LIGHT_RED);
        return;
    }
    acc[0] = g_mpu.accXms;
    acc[1] = g_mpu.accYms;
    acc[2] = g_mpu.accZms;
    acc[LOC_ACC_AXIS] -= Location_GetAccBias();
    gyro[0] = g_mpu.gyroXds;
    gyro[1] = g_mpu.gyroYds;
    gyro[2] = g_mpu.gyroZds;
    gyroZ = gyro[2] - Location_GetGyroBias();
    for (i = 0; i < 3; i++)
    {
        uint16_t y = 26 + i * 36;
        float value = acc[i] < 0 ? -acc[i] : acc[i];
        snprintf(line, sizeof(line), "A%c %+6.2f m/s2", 'X' + i, acc[i]);
        Gui_Text12(4, y, line, LIGHT_MAGENTA);
        Gui_Bar(4, y + 15, 226, 10, (int32_t)(value * 100), 2000, LIGHT_MAGENTA);
    }
    for (i = 0; i < 3; i++)
    {
        uint16_t y = 136 + i * 24;
        float value = i == 2 ? gyroZ : gyro[i];
        if (value < 0) value = -value;
        snprintf(line, sizeof(line), "G%c %+6.1f dps", 'X' + i, i == 2 ? gyroZ : gyro[i]);
        Gui_Text12(4, y, line, LIGHT_CYAN);
        Gui_Bar(122, y + 2, 108, 9, (int32_t)(value * 10), 2500, LIGHT_CYAN);
    }
    snprintf(line, sizeof(line), "Zero:%s Bias:%.2f Noise:%.2f",
             Location_IsCalibrated() ? "OK" : "FAIL", Location_GetGyroBias(), Location_GetGyroNoise());
    Gui_Text12(4, 208, line, Location_IsCalibrated() ? LIGHT_GREEN : LIGHT_RED);
}

static void Menu_PageHmc(void)
{
    HMC5883L_DataTypeDef *hmc = HMC5883L_GetData();
    char line[44];
    float radians = hmc->heading * 0.01745329252f;
    uint16_t cx = 76;
    uint16_t cy = 108;
    uint16_t x = (uint16_t)(cx + (int16_t)(sinf(radians) * 48));
    uint16_t y = (uint16_t)(cy - (int16_t)(cosf(radians) * 48));

    LCD_SetColor(hmc->online ? LIGHT_CYAN : DARK_GREY);
    LCD_DrawCircle(cx, cy, 62);
    LCD_DrawCircle(cx, cy, 4);
    LCD_DrawLine(cx, cy, x, y);
    LCD_SetColor(LIGHT_RED);
    LCD_FillCircle(x, y, 3);
    Gui_Text12(70, 36, "N", LIGHT_RED);
    Gui_Text12(70, 174, "S", LIGHT_GREY);
    Gui_Text12(8, 102, "W", LIGHT_GREY);
    Gui_Text12(136, 102, "E", LIGHT_GREY);

    Gui_Text(158, 30, hmc->online ? "ONLINE" : "OFFLINE", hmc->online ? LIGHT_GREEN : LIGHT_RED);
    snprintf(line, sizeof(line), "%.1f deg", hmc->heading);
    Gui_Text(150, 54, line, LCD_YELLOW);
    snprintf(line, sizeof(line), "X:%.1f", hmc->xuT);
    Gui_Text12(150, 84, line, LCD_WHITE);
    snprintf(line, sizeof(line), "Y:%.1f", hmc->yuT);
    Gui_Text12(150, 104, line, LCD_WHITE);
    snprintf(line, sizeof(line), "Z:%.1f uT", hmc->zuT);
    Gui_Text12(150, 124, line, LCD_WHITE);
    snprintf(line, sizeof(line), "Samples:%lu", (unsigned long)hmc->samples);
    Gui_Text12(150, 150, line, LIGHT_CYAN);
    snprintf(line, sizeof(line), "Errors:%lu", (unsigned long)hmc->errors);
    Gui_Text12(150, 170, line, LIGHT_CYAN);
    Gui_Text12(4, 198, "Keep level; calibrate away from metal", LIGHT_GREY);
}

static void Menu_PageGps(void)
{
    Location_DataTypeDef *loc = Location_GetData();
    GPS_DataTypeDef *gps = GPS_GetData();
    char line[56];
    uint8_t i;

    LCD_SetAsciiFont(&ASCII_Font16);
    Gui_Text(4, 26, (char *)Location_GetSourceName(), LIGHT_YELLOW);
    snprintf(line, sizeof(line), "Sats:%u  Fix:%u HDOP:%.1f", loc->satellites, gps->fixQuality, gps->hdop);
    Gui_Text12(62, 28, line, LCD_WHITE);
    for (i = 0; i < 12; i++)
    {
        LCD_SetColor(i < loc->satellites ? LIGHT_GREEN : DARK_GREY);
        LCD_FillRect(4 + i * 19, 52 + (11 - i) / 3, 14, 12 + i / 3);
    }
    snprintf(line, sizeof(line), "Lat: %.6f", loc->latitude);
    Gui_Text(4, 82, line, LCD_WHITE);
    snprintf(line, sizeof(line), "Lon: %.6f", loc->longitude);
    Gui_Text(4, 104, line, LCD_WHITE);
    snprintf(line, sizeof(line), "Speed : %.1f km/h", loc->speedKmh);
    Gui_Text12(4, 132, line, LIGHT_CYAN);
    snprintf(line, sizeof(line), "Course: %.1f deg", loc->course);
    Gui_Text12(4, 152, line, LIGHT_CYAN);
    snprintf(line, sizeof(line), "Heading:%.1f deg", loc->heading);
    Gui_Text12(4, 172, line, LIGHT_CYAN);
    snprintf(line, sizeof(line), "UTC %02u:%02u:%02u  RMC:%lu Drop:%lu", gps->hour, gps->minute,
             gps->second, (unsigned long)GPS_GetRmcCount(), (unsigned long)GPS_GetQueueDropped());
    Gui_Text12(4, 196, line, LIGHT_GREY);
}

static const char *Menu_BdFixName(uint8_t fix)
{
    static const char *const names[] = { "NO FIX", "SINGLE", "DGPS", "PPS", "RTK FIX", "RTK FLOAT", "DEAD" };
    return fix <= 6 ? names[fix] : "UNKNOWN";
}

static void Menu_BdNmeaLine(const char *text, uint8_t offset, uint16_t y)
{
    char part[39];
    uint8_t length;
    uint8_t count;
    if (!text || !*text)
    {
        if (!offset) Gui_Text12(4, y, "(none)", LIGHT_GREY);
        return;
    }
    length = (uint8_t)strlen(text);
    if (offset >= length) return;
    count = length - offset;
    if (count > 38) count = 38;
    memcpy(part, text + offset, count);
    part[count] = 0;
    Gui_Text12(4, y, part, LCD_WHITE);
}

static void Menu_PageBd(void)
{
    GPS_DataTypeDef *gps = GPS_GetData();
    const char *sentence = s_bdSentence ? GPS_GetLastRMC() : GPS_GetLastGGA();
    char line[64];

    Gui_Text12(4, 26, "MODULE USART6 115200 8N1", LIGHT_CYAN);
    snprintf(line, sizeof(line), "ID:%s", GPS_GetTalker());
    Gui_Text12(188, 26, line, LIGHT_YELLOW);
    snprintf(line, sizeof(line), "Fix:%s(%u) SV:%u HDOP:%.1f", Menu_BdFixName(gps->fixQuality),
             gps->fixQuality, gps->satellites, gps->hdop);
    Gui_Text12(4, 46, line, gps->valid ? LIGHT_GREEN : LIGHT_RED);
    snprintf(line, sizeof(line), "Lat: %.7f", gps->latE7 / 10000000.0);
    Gui_Text12(4, 64, line, LCD_WHITE);
    snprintf(line, sizeof(line), "Lon: %.7f", gps->lonE7 / 10000000.0);
    Gui_Text12(4, 82, line, LCD_WHITE);
    snprintf(line, sizeof(line), "Alt:%.1fm Speed:%.2fkm/h", gps->altitude, gps->speedKmh);
    Gui_Text12(4, 100, line, LIGHT_CYAN);
    snprintf(line, sizeof(line), "Course:%.1f deg", gps->course);
    Gui_Text12(4, 118, line, LIGHT_CYAN);
    snprintf(line, sizeof(line), "UTC %02u:%02u:%02u %04u-%02u-%02u", gps->hour, gps->minute,
             gps->second, gps->year, gps->month, gps->day);
    Gui_Text12(4, 134, line, LCD_WHITE);
    snprintf(line, sizeof(line), s_bdSentence ? "RMC #%lu  K4:show GGA" : "GGA #%lu  K4:show RMC",
             (unsigned long)(s_bdSentence ? GPS_GetRmcCount() : GPS_GetGgaCount()));
    Gui_Text12(4, 150, line, LIGHT_YELLOW);
    Menu_BdNmeaLine(sentence, 0, 164);
    Menu_BdNmeaLine(sentence, 38, 178);
    Menu_BdNmeaLine(sentence, 76, 192);
    snprintf(line, sizeof(line), "%s:%lu Bad:%lu Drop:%lu", s_bdSentence ? "GGA" : "RMC",
             (unsigned long)(s_bdSentence ? GPS_GetGgaCount() : GPS_GetRmcCount()),
             (unsigned long)GPS_GetChecksumErrors(), (unsigned long)GPS_GetQueueDropped());
    Gui_Text12(4, 210, line, LIGHT_GREY);
}

static void Menu_CommTabs(void)
{
    static const char *const names[3] = { "STATUS", "ESP DATA", "ARM DATA" };
    uint8_t i;
    for (i = 0; i < 3; i++)
    {
        Gui_Box(4 + i * 80, 24, 72, 20, s_commView == i ? LIGHT_CYAN : DARK_GREY,
                s_commView == i ? DARK_BLUE : 0);
        Gui_Text12(10 + i * 80, 29, (char *)names[i], s_commView == i ? LIGHT_YELLOW : LIGHT_GREY);
    }
}

static void Menu_CommTrace(uint8_t esp, uint8_t tx, uint16_t y)
{
    static const char hex[] = "0123456789ABCDEF";
    uint8_t bytes[24];
    uint8_t count = esp ? BT_CopyTrace(tx, bytes, sizeof(bytes)) : ArmLink_CopyTrace(tx, bytes, sizeof(bytes));
    uint8_t row;

    for (row = 0; row < 3; row++)
    {
        char line[33];
        uint8_t n = count > row * 8 ? count - row * 8 : 0;
        uint8_t i;
        uint8_t pos = 0;
        if (n > 8) n = 8;
        if (!n)
        {
            if (!row) Gui_Text12(4, y, "(none)", LIGHT_GREY);
            return;
        }
        for (i = 0; i < 8; i++)
        {
            if (i < n)
            {
                uint8_t b = bytes[row * 8 + i];
                line[pos++] = hex[b >> 4];
                line[pos++] = hex[b & 0x0F];
            }
            else
            {
                line[pos++] = ' ';
                line[pos++] = ' ';
            }
            line[pos++] = ' ';
        }
        for (i = 0; i < 8; i++)
        {
            uint8_t b = i < n ? bytes[row * 8 + i] : ' ';
            line[pos++] = (b >= 32 && b <= 126) ? (char)b : '.';
        }
        line[pos] = 0;
        Gui_Text12(4, y + row * 14, line, tx ? LIGHT_CYAN : LCD_WHITE);
    }
}

static void Menu_PageComm(void)
{
    UARTHost_Status_TypeDef *host = UARTHost_GetStatus();
    ArmLink_Status_TypeDef *arm = ArmLink_GetStatus();
    const PickTask_Status_TypeDef *pick = PickTask_GetStatus();
    BT_Status_TypeDef *bt = BT_GetStatus();
    char line[64];

    Menu_CommTabs();
    if (s_commView == 1)
    {
        LanyaCon_DataTypeDef *remote = LanyaCon_GetData();
        snprintf(line, sizeof(line), "RX bytes:%lu  dropped:%lu",
                 (unsigned long)bt->rxBytes, (unsigned long)bt->rxDropped);
        Gui_Text12(4, 50, line, LCD_WHITE);
        snprintf(line, sizeof(line), "Joy X:%u Y:%u Key:%u", remote->x, remote->y, remote->button);
        Gui_Text12(4, 66, line, LIGHT_YELLOW);
        Gui_Text12(4, 82, "RX latest 24: HEX + ASCII", LIGHT_YELLOW);
        Menu_CommTrace(1, 0, 96);
        snprintf(line, sizeof(line), "TX bytes:%lu  latest 24", (unsigned long)bt->txBytes);
        Gui_Text12(4, 140, line, LCD_WHITE);
        Menu_CommTrace(1, 1, 154);
        snprintf(line, sizeof(line), "S:%s R:%lu E:%lu", LanyaCon_GetResultName(),
                 (unsigned long)remote->frames, (unsigned long)remote->errors);
        Gui_Text12(4, 196, line, LIGHT_YELLOW);
        snprintf(line, sizeof(line), "Lines:%lu Cmd:%lu Fr:%lu FE:%lu", (unsigned long)host->rxLines,
                 (unsigned long)host->rxCommands, (unsigned long)host->rxFrames,
                 (unsigned long)host->rxFrameErrors);
        Gui_Text12(4, 210, line, LIGHT_GREY);
        return;
    }
    if (s_commView == 2)
    {
        snprintf(line, sizeof(line), "ARM %s RX:%lu Drop:%lu", ArmLink_GetStateName(),
                 (unsigned long)arm->rxBytes, (unsigned long)arm->rxDropped);
        Gui_Text12(4, 50, line, arm->online ? LIGHT_GREEN : LIGHT_RED);
        Gui_Text12(4, 68, "RX latest 24: HEX + ASCII", LIGHT_YELLOW);
        Menu_CommTrace(0, 0, 84);
        snprintf(line, sizeof(line), "TX task bytes:%lu frames:%lu", (unsigned long)arm->txBytes,
                 (unsigned long)arm->txFrames);
        Gui_Text12(4, 134, line, LCD_WHITE);
        snprintf(line, sizeof(line), "A5 X:%u Y:%u KEY:%02X", arm->lastX,
                 arm->lastY, arm->lastKey);
        Gui_Text12(4, 150, line, LIGHT_YELLOW);
        Menu_CommTrace(0, 1, 166);
        snprintf(line, sizeof(line), "ACK:%lu STP:%lu RX:%lu Bad:%lu RET:%u MOT:%u",
                 (unsigned long)arm->ackFrames, (unsigned long)arm->stoppedFrames,
                 (unsigned long)arm->rxFrames,
                 (unsigned long)(arm->frameErrors + arm->timeouts),
                 arm->returnLatched, arm->motionActive);
        Gui_Text12(4, 196, line, LIGHT_CYAN);
        snprintf(line, sizeof(line), "PICK:%s %u/%u F:%u Act:%u", PickTask_GetStateName(),
                 pick->done, pick->nums, pick->armFlags, pick->active);
        Gui_Text12(4, 210, line, pick->state == PICK_STATE_ERROR ? LIGHT_RED : LIGHT_GREEN);
        return;
    }

    Gui_Text12(4, 50, "ESP32 USART2 115200 8N1", LIGHT_CYAN);
    Gui_Box(4, 70, 70, 26, host->wifi ? LIGHT_GREEN : DARK_GREY, 0);
    Gui_Text12(12, 77, host->wifi ? "WiFi ON" : "WiFi -", LIGHT_GREEN);
    Gui_Box(84, 70, 70, 26, host->bluetooth ? LIGHT_GREEN : DARK_GREY, 0);
    Gui_Text12(92, 77, host->bluetooth ? "BT ON" : "BT -", LIGHT_GREEN);
    Gui_Box(164, 70, 70, 26, host->voice ? LIGHT_GREEN : DARK_GREY, 0);
    Gui_Text12(172, 77, host->voice ? "VOICE" : "VOICE-", LIGHT_GREEN);
    snprintf(line, sizeof(line), "Byte RX:%lu TX:%lu Drop:%lu", (unsigned long)bt->rxBytes,
             (unsigned long)bt->txBytes, (unsigned long)bt->rxDropped);
    Gui_Text12(4, 102, line, LCD_WHITE);
    snprintf(line, sizeof(line), "Lines:%lu Cmd:%lu Err:%lu", (unsigned long)host->rxLines,
             (unsigned long)host->rxCommands, (unsigned long)host->rxErrors);
    Gui_Text12(4, 118, line, LCD_WHITE);
    Gui_Text12(4, 140, "Last text RX:", LIGHT_YELLOW);
    Gui_Clipped(4, 156, host->lastRx[0] ? host->lastRx : "(none)", 36, LCD_WHITE);
    Gui_Text12(4, 176, "Last text TX:", LIGHT_YELLOW);
    Gui_Clipped(4, 192, host->lastTx[0] ? host->lastTx : "(none)", 36, LCD_WHITE);
    snprintf(line, sizeof(line), "ARM:%s RX:%lu ACK:%lu PICK:%s %u/%u", ArmLink_GetStateName(),
             (unsigned long)arm->rxFrames, (unsigned long)arm->ackFrames,
             PickTask_GetStateName(), pick->done, pick->nums);
    Gui_Text12(4, 210, line, arm->online ? LIGHT_CYAN : LIGHT_RED);
}

static void Menu_PageTf(void)
{
    const NavLog_Info_TypeDef *info = NavLog_GetInfo();
    char line[56];

    NavLog_RequestSdInfo();
    Gui_Box(4, 28, 54, 66, info->sdOk ? LIGHT_GREEN : LIGHT_RED, 0);
    Gui_Text12(14, 42, "TF", LCD_WHITE);
    Gui_Text12(12, 62, "CARD", LCD_WHITE);
    Gui_Text(70, 30, (char *)NavLog_GetStateName(), info->sdOk ? LIGHT_GREEN : LIGHT_RED);
    snprintf(line, sizeof(line), "Free: %lu MB", (unsigned long)info->freeMb);
    Gui_Text(70, 56, line, LCD_WHITE);
    Gui_Bar(70, 80, 160, 12, info->freeMb, 32768, LIGHT_GREEN);
    snprintf(line, sizeof(line), "TRACK.CSV %lu B", (unsigned long)info->csvSize);
    Gui_Text12(4, 110, line, LIGHT_CYAN);
    snprintf(line, sizeof(line), "CUR BMP   %lu B", (unsigned long)info->bmpSize);
    Gui_Text12(4, 132, line, LIGHT_CYAN);
    snprintf(line, sizeof(line), "MINIMAP   %lu B", (unsigned long)info->mapSize);
    Gui_Text12(4, 154, line, LIGHT_CYAN);
    snprintf(line, sizeof(line), "Track:%u Rejected:%u", info->points, info->rejected);
    Gui_Text12(4, 182, line, LCD_WHITE);
    snprintf(line, sizeof(line), "Distance: %.1f m   K4: Sync card", info->distanceM);
    Gui_Text12(4, 202, line, LIGHT_YELLOW);
}

static void Menu_PageIO(void)
{
    uint8_t i;
    char line[32];
    for (i = 0; i < CAR_KEY_NUM; i++)
    {
        uint16_t x = 4 + (i % 3) * 78;
        uint16_t y = 28 + (i / 3) * 44;
        uint8_t down = CarKey_GetState(CAR_KEY1 + i);
        Gui_Box(x, y, 70, 34, down ? LIGHT_YELLOW : DARK_GREY, down ? DARK_YELLOW : 0);
        snprintf(line, sizeof(line), "K%u %s", i + 1, down ? "DOWN" : "UP");
        Gui_Text12(x + 6, y + 10, line, down ? LCD_YELLOW : LCD_WHITE);
    }
    for (i = 0; i < CAR_LED_NUM; i++)
    {
        uint16_t x = 4 + i * 58;
        uint8_t on = CarLED_Get(i);
        LCD_SetColor(on ? LIGHT_GREEN : DARK_GREY);
        LCD_FillCircle(x + 12, 138, 8);
        snprintf(line, sizeof(line), "L%u", i + 1);
        Gui_Text12(x + 4, 154, line, on ? LIGHT_GREEN : LIGHT_GREY);
    }
    Gui_Text12(4, 188, "KEY5=PA8 Back/Home", LIGHT_CYAN);
    Gui_Text12(4, 206, GPIO_ReadOutputDataBit(LED1_PORT, LED1_PIN) == 0 ? "PC13 heartbeat ON" : "PC13 heartbeat OFF", LIGHT_GREY);
}

static void Menu_PageDebug(void)
{
    Lidar_DataTypeDef *lidar = Lidar_GetData();
    size_t freeHeap = xPortGetFreeHeapSize();
    char line[60];

    snprintf(line, sizeof(line), "Heap free:%u min:%u B", freeHeap, xPortGetMinimumEverFreeHeapSize());
    Gui_Text12(4, 28, line, LIGHT_GREEN);
    Gui_Bar(4, 48, 226, 12, freeHeap, 40000, LIGHT_GREEN);
    snprintf(line, sizeof(line), "UI stack min: %u words", uxTaskGetStackHighWaterMark(NULL));
    Gui_Text12(4, 72, line, LIGHT_GREEN);
    snprintf(line, sizeof(line), "X3Pro:%s Nodes:%lu Scans:%lu Err:%lu", lidar->online ? "ON" : "OFF",
             (unsigned long)lidar->nodes, (unsigned long)lidar->scans, (unsigned long)lidar->errors);
    Gui_Text12(4, 100, line, LIGHT_CYAN);
    snprintf(line, sizeof(line), "Maps:%u  Control source:%u", MiniMapStore_GetCount(), Car_GetActiveSrc());
    Gui_Text12(4, 128, line, LCD_WHITE);
    snprintf(line, sizeof(line), "E-stop:%u source:%u count:%lu", Estop_IsActive(), Estop_GetSource(),
             (unsigned long)Estop_GetCount());
    Gui_Text12(4, 154, line, Estop_IsActive() ? LIGHT_RED : LCD_WHITE);
    Gui_Text12(4, 182, "Voice / BT / WiFi are handled by ESP32", LIGHT_YELLOW);
    Gui_Text12(4, 202, "Reset: ESP command", LIGHT_GREY);
}

static void Menu_PageSpecial(void)
{
    const SpecialTask_Status_TypeDef *status = SpecialTask_GetStatus();
    uint32_t stateColor = status->state == TASK_STATE_ERROR ? LIGHT_RED :
                          (status->state == TASK_STATE_RETURNING || status->state == TASK_STATE_FULL ?
                           LIGHT_YELLOW : (status->state == TASK_STATE_DONE ? LIGHT_GREEN : LIGHT_CYAN));
    char line[56];

    Gui_Box(4, 28, 232, 44, LIGHT_RED, DARK_BLUE);
    snprintf(line, sizeof(line), "TASK %u", g_task_lxp);
    Gui_Text(14, 34, line, LCD_WHITE);
    Gui_Text(150, 34, (char *)SpecialTask_GetStateName(), stateColor);
    Gui_Text12(14, 54, (char *)SpecialTask_GetPrompt(), stateColor);

    LCD_SetColor(LIGHT_CYAN);
    LCD_DrawCircle(24, 94, 5);
    LCD_DrawLine(30, 94, 198, 94);
    LCD_DrawLine(198, 94, 187, 87);
    LCD_DrawLine(198, 94, 187, 101);
    LCD_DrawCircle(210, 94, 5);

    if (g_task_lxp == 2)
    {
        MiniMapTile_TypeDef *active = MiniMapStore_GetActive();
        MiniMapTile_TypeDef *target = MiniMapStore_GetMap(status->targetMap);
        const MiniMapStatus_TypeDef *mapStatus = MiniMapStore_GetStatus();
        Gui_Text12(8, 106, "NOW", LIGHT_GREY);
        Gui_Text12(184, 106, "FIRST", LIGHT_GREY);
        if (active)
            snprintf(line, sizeof(line), "Now:#%u %s", active->info.id,
                     active->info.name[0] ? active->info.name : "(unnamed)");
        else snprintf(line, sizeof(line), "Now: no active map");
        Gui_Text12(4, 128, line, LCD_WHITE);
        if (target)
            snprintf(line, sizeof(line), "Goal:#%u %s", target->info.id,
                     target->info.name[0] ? target->info.name : "(unnamed)");
        else snprintf(line, sizeof(line), "Goal: first map unavailable");
        Gui_Text12(4, 148, line, LIGHT_GREEN);
        snprintf(line, sizeof(line), "Next:#%u Hops:%u Grid:%u/%u",
                 status->nextMap, status->mapHops, status->pathIndex, status->pathCount);
        Gui_Text12(4, 168, line, LIGHT_CYAN);
        snprintf(line, sizeof(line), "Pose X%.0f Y%.0f H%.0f",
                 mapStatus->xCm, mapStatus->yCm, mapStatus->heading);
        Gui_Text12(4, 188, line, LCD_WHITE);
        Gui_Text12(4, 206, "BT8:return  A* / lidar / SD wait", LIGHT_YELLOW);
        return;
    }

    Gui_Text12(8, 106, "START", LIGHT_GREY);
    Gui_Text12(190, 106, "END", LIGHT_GREY);
    snprintf(line, sizeof(line), "Segments:%u/%u", status->segments, TASK_ROUTE_CAPACITY);
    Gui_Text12(4, 128, line, LCD_WHITE);
    Gui_Bar(126, 128, 104, 10, status->segments, TASK_ROUTE_CAPACITY, LIGHT_CYAN);
    snprintf(line, sizeof(line), "Remain:%u  Returned:%lu", status->remaining, (unsigned long)status->returnedSegments);
    Gui_Text12(4, 148, line, LCD_WHITE);
    snprintf(line, sizeof(line), "Return speed:%u  Timeout:%lu", TASK_RETURN_SPEED, (unsigned long)status->timeouts);
    Gui_Text12(4, 168, line, LIGHT_YELLOW);
    Gui_Text12(4, 188, "BT2:new start  BT3:abort return", LIGHT_GREEN);
    Gui_Text12(4, 206, "BT joystick:drive  BT4:return route", LIGHT_YELLOW);
}

static uint32_t Menu_MapCellColor(MiniMapCell_TypeDef cell)
{
    uint8_t visited = (cell.flags & MINIMAP_CELL_VISITED) != 0;
    switch (cell.flag)
    {
        case MINIMAP_AREA_UNKNOWN:  return visited ? 0x404040 : 0x101010;
        case MINIMAP_AREA_VERIFIED: return visited ? LIGHT_GREEN : 0x004000;
        case MINIMAP_AREA_SAFE:     return visited ? LIGHT_CYAN : 0x004040;
        case MINIMAP_AREA_WALL:     return visited ? LIGHT_RED : 0x800000;
        case MINIMAP_AREA_TASK:     return visited ? LIGHT_YELLOW : 0x808000;
        default:                    return visited ? LIGHT_MAGENTA : 0x800080;
    }
}

static void Menu_PageMapGrid(void)
{
    MiniMapTile_TypeDef *map = MiniMapStore_GetActive();
    const MiniMapStatus_TypeDef *status = MiniMapStore_GetStatus();
    char line[72];
    uint8_t x;
    uint8_t y;
    int cellX = (int)(status->xCm >= 0 ? status->xCm / MINIMAP_CELL_CM :
                     (status->xCm - MINIMAP_CELL_CM + 1) / MINIMAP_CELL_CM) + MINIMAP_W / 2;
    int cellY = (int)(status->yCm >= 0 ? status->yCm / MINIMAP_CELL_CM :
                     (status->yCm - MINIMAP_CELL_CM + 1) / MINIMAP_CELL_CM) + MINIMAP_H / 2;

    MapView_Refresh(0);
    LCD_ClearRect(0, 18, 240, 44);
    if (map)
    {
        snprintf(line, sizeof(line), "TASK_%u %s #%u S%d,%d",
                 (unsigned)NavLog_GetTaskId(), map->info.name[0] ? map->info.name : "(unnamed)",
                 (unsigned)map->info.id, map->info.sign[0], map->info.sign[1]);
        Gui_Text12(4, 20, line, LIGHT_YELLOW);
        snprintf(line, sizeof(line), "File:%s 32x32 5cm", map->info.fileName);
        Gui_Text12(4, 34, line, LCD_WHITE);
        snprintf(line, sizeof(line), "X%.0f Y%.0f H%.0f V%u",
                 status->xCm, status->yCm, status->heading, (unsigned)status->visitedCells);
        Gui_Text12(4, 48, line, LIGHT_CYAN);
    }
    else
    {
        Gui_Text12(4, 20, "STARTING MINIMAP...", LIGHT_YELLOW);
        Gui_Text12(4, 34, "Encoder origin: center cell 16,16", LIGHT_GREY);
        Gui_Text12(4, 48, "No GPS fix is required", LIGHT_CYAN);
    }

    for (y = 0; y < MINIMAP_H; y++)
    {
        for (x = 0; x < MINIMAP_W; x++)
        {
            LCD_SetColor(Menu_MapCellColor(MiniMapStore_GetCell(x, y)));
            LCD_FillRect(56 + x * 4, 62 + (MINIMAP_H - 1 - y) * 4, 4, 4);
        }
    }
    LCD_SetColor(DARK_GREY);
    LCD_DrawRect(55, 61, 130, 130);
    Gui_Text12(190, 62, "N", LIGHT_CYAN);
    Gui_Text12(190, 78, "+Y", LIGHT_CYAN);
    Gui_Text12(190, 174, "+X", LIGHT_CYAN);
    if (map && status->recordOk && cellX >= 0 && cellX < MINIMAP_W && cellY >= 0 && cellY < MINIMAP_H)
    {
        int px = 58 + cellX * 4;
        int py = 64 + (MINIMAP_H - 1 - cellY) * 4;
        float radians = status->heading * 0.01745329252f;
        int endX = px + (int)(sinf(radians) * 7.0f);
        int endY = py - (int)(cosf(radians) * 7.0f);
        LCD_SetColor(LCD_WHITE);
        LCD_DrawRect(55 + cellX * 4, 61 + (MINIMAP_H - 1 - cellY) * 4, 6, 6);
        LCD_DrawLine((uint16_t)px, (uint16_t)py, (uint16_t)endX, (uint16_t)endY);
    }

    {
        static const uint8_t areas[] = {0, 1, 2, 3, 8};
        static const uint8_t positions[] = {4, 52, 100, 148, 196};
        uint8_t i;
        for (i = 0; i < sizeof(areas); i++)
        {
            MiniMapCell_TypeDef cell;
            char label[2] = {(char)('0' + areas[i]), 0};
            cell.flag = areas[i];
            cell.flags = MINIMAP_CELL_VISITED;
            LCD_SetColor(Menu_MapCellColor(cell));
            LCD_FillRect(positions[i], 196, 8, 8);
            Gui_Text12(positions[i] + 11, 194, label, LCD_WHITE);
        }
    }
}

static void Menu_PageMapTask(void)
{
    const NavLog_Info_TypeDef *info = NavLog_GetInfo();
    MiniMapTile_TypeDef *map = MiniMapStore_GetActive();
    char line[72];

    LCD_ClearRect(0, 18, 240, 192);
    snprintf(line, sizeof(line), "Current:TASK_%u  SD:%s",
             (unsigned)NavLog_GetTaskId(), info->sdOk ? "OK" : "NOT READY");
    Gui_Text12(4, 20, line, info->sdOk ? LIGHT_GREEN : LIGHT_RED);
    if (NavLog_GetTaskId() < 65535u)
        snprintf(line, sizeof(line), "Next new folder: TASK_%u", (unsigned)NavLog_GetTaskId() + 1u);
    else
        snprintf(line, sizeof(line), "Next new folder: ID FULL");
    Gui_Text12(4, 36, line, LIGHT_YELLOW);

    snprintf(line, sizeof(line), "Root: %s", NavLog_GetTaskDir());
    Gui_Clipped(4, 52, line, 38, LCD_WHITE);
    snprintf(line, sizeof(line), "Map:  %s", NavLog_GetMapDir());
    Gui_Clipped(4, 68, line, 38, LCD_WHITE);
    snprintf(line, sizeof(line), "Log:  %s/CARLOG", NavLog_GetTaskDir());
    Gui_Clipped(4, 84, line, 38, LCD_WHITE);

    snprintf(line, sizeof(line), "Maps:%u  Routes:%u  Points:%lu",
             MiniMapStore_GetCount(), MiniMapStore_GetRouteCount(), (unsigned long)info->points);
    Gui_Text12(4, 100, line, LIGHT_CYAN);
    snprintf(line, sizeof(line), "Active: %s", map ? map->info.fileName : "waiting for map");
    Gui_Clipped(4, 116, line, 38, LCD_WHITE);
    snprintf(line, sizeof(line), "Legacy migration: %s",
             info->migration == 1 ? "OK" : (info->migration == 2 ? "CHECK ROOT" : "NOT CHECKED"));
    Gui_Text12(4, 132, line, info->migration == 2 ? LIGHT_RED : LIGHT_GREY);
    Gui_Text12(4, 148, "New TASK saves current MAP and CSV first", LIGHT_GREY);

    if (info->taskBusy)
        Gui_Text12(4, 164, "Creating TASK, please wait...", LIGHT_YELLOW);
    else if (info->taskResult && (uint32_t)(Get_Ms() - info->taskMs) < 5000u)
    {
        if (info->taskResult == 1)
            snprintf(line, sizeof(line), "Now recording to TASK_%u", (unsigned)NavLog_GetTaskId());
        else
            snprintf(line, sizeof(line), "TASK change error E%u; check SD", (unsigned)info->taskError);
        Gui_Text12(4, 164, line, info->taskResult == 1 ? LIGHT_GREEN : LIGHT_RED);
    }
    else
        Gui_Text12(4, 164, "Ready. No new folder until K4.", LIGHT_GREY);
    Gui_Text12(4, 180, "Old TASK folders are never deleted", LIGHT_GREY);
    Gui_Text12(4, 196, "K4: create new   K5: keep current", LIGHT_YELLOW);
}

static void Menu_PageMap(void)
{
    const NavLog_Info_TypeDef *info = NavLog_GetInfo();
    const MiniMapStatus_TypeDef *status = MiniMapStore_GetStatus();
    MiniMapTile_TypeDef *map = MiniMapStore_GetActive();
    char line[72];

    if (s_mapView == 2) { Menu_PageMapTask(); return; }
    if (s_mapView == 1) MapView_Refresh(1);
    else Menu_PageMapGrid();

    LCD_ClearRect(0, 210, 240, 12);
    if (info->saveBusy)
    {
        snprintf(line, sizeof(line), "Saving %s + BMP...", map ? map->info.fileName : "NONE");
        Gui_Text12(4, 212, line, LIGHT_YELLOW);
    }
    else if (status->pauseReason == MINIMAP_RECORD_CROSS_BUSY)
    {
        snprintf(line, sizeof(line), "Cross %c: saving/loading adjacent map",
                 "NESW"[status->crossDirection & 3u]);
        Gui_Text12(4, 212, line, LIGHT_YELLOW);
    }
    else if (status->crossPending)
    {
        snprintf(line, sizeof(line), "Boundary %c: adjacent map queued",
                 "NESW"[status->crossDirection & 3u]);
        Gui_Text12(4, 212, line, LIGHT_YELLOW);
    }
    else if (status->pauseReason == MINIMAP_RECORD_SLIP)
        Gui_Text12(4, 212, "Wheel slip: sample dropped, not mapped", LIGHT_RED);
    else if (status->pauseReason == MINIMAP_RECORD_CROSS_ERROR)
    {
        snprintf(line, sizeof(line), "Cross E%u: K4 retry or return inside",
                 (unsigned)status->crossError);
        Gui_Text12(4, 212, line, LIGHT_RED);
    }
    else if (info->saveResult && (uint32_t)(Get_Ms() - info->saveMs) < 4000u)
    {
        if (info->saveResult == 1)
            snprintf(line, sizeof(line), "Saved %s + BMP", map ? map->info.fileName : "NONE");
        else
            snprintf(line, sizeof(line), "Save fail M%u C%u B%u",
                     (unsigned)info->saveMapError, (unsigned)info->saveCatalogError,
                     (unsigned)info->saveBmpError);
        Gui_Text12(4, 212, line, info->saveResult == 1 ? LIGHT_GREEN : LIGHT_RED);
    }
    else if (status->ioBusy)
        Gui_Text12(4, 212, "SD busy: map recorder paused", LIGHT_YELLOW);
    else if (status->crossError != 0)
    {
        snprintf(line, sizeof(line), "Last cross SD error E%u; K4 retry",
                 (unsigned)status->crossError);
        Gui_Text12(4, 212, line, LIGHT_RED);
    }
    else if (!status->recordOk)
        Gui_Text12(4, 212, status->visitedCells ? "OUT OF MAP (1.6x1.6m)" : "Waiting for first cell",
                   status->visitedCells ? LIGHT_RED : LIGHT_YELLOW);
    else
    {
        if (s_mapView == 0)
        {
            Lidar_DataTypeDef *lidar = Lidar_GetData();
            snprintf(line, sizeof(line), "Wall:%u Hit:%lu Out:%lu%s",
                     status->wallCells, (unsigned long)status->lidarHits,
                     (unsigned long)status->lidarDropped, lidar->online ? "" : " L:OFF");
            Gui_Clipped(4, 212, line, 38, lidar->online ? LIGHT_CYAN : LIGHT_YELLOW);
        }
        else
        {
            snprintf(line, sizeof(line), "Pts:%u %.1fm Maps:%u Routes:%u", info->points, info->distanceM,
                     MiniMapStore_GetCount(), MiniMapStore_GetRouteCount());
            Gui_Text12(4, 212, line, LIGHT_CYAN);
        }
    }
}

typedef enum
{
    ST_IDLE = 0,
    ST1_RUN,
    ST1_REST,
    ST2_SETTLE,
    ST2_RUN,
    ST2_REST,
    ST3_HAND
} SelfTestState_TypeDef;

static SelfTestState_TypeDef s_testState = ST_IDLE;
static uint32_t s_testTimer;
static uint8_t s_testMotor;
static uint8_t s_testSecond;

uint8_t Menu_IsSelfTestActive(void)
{
    return s_testState != ST_IDLE;
}

static void Menu_SelfTestStart(void)
{
    uint8_t i;
    if (s_testState != ST_IDLE)
    {
        printf("[MOTOR TEST] busy, already running\r\n");
        return;
    }
    Car_Stop();
    Car_TestLock(1);
    printf("\r\n[TEST 1/3] all motors 30%%PWM for 2s\r\n");
    for (i = 0; i < MOTOR_NUM; i++) Encoder_ReadDelta(i);
    Car_PostPwmAll(CAR_SRC_TEST, 300);
    s_testTimer = Get_Ms();
    s_testState = ST1_RUN;
}

static void Menu_SelfTestTick(void)
{
    uint32_t now = Get_Ms();
    uint8_t i;
    int16_t delta;

    switch (s_testState)
    {
        case ST_IDLE:
            break;
        case ST1_RUN:
            if ((uint32_t)(now - s_testTimer) >= 2000)
            {
                int16_t d[4];
                for (i = 0; i < MOTOR_NUM; i++) d[i] = Encoder_ReadDelta(i);
                Car_PostBrake(CAR_SRC_TEST);
                printf("[TEST 1/3] enc delta: M1=%d M2=%d M3=%d M4=%d\r\n", d[0], d[1], d[2], d[3]);
                s_testTimer = now;
                s_testState = ST1_REST;
            }
            break;
        case ST1_REST:
            if ((uint32_t)(now - s_testTimer) >= 1000)
            {
                printf("[TEST 2/3] each motor runs 1s @30%%PWM\r\n");
                s_testMotor = 0;
                Encoder_ReadDelta(s_testMotor);
                printf("M%d run... ", s_testMotor + 1);
                Buzzer_Beep(2000, 50);
                Car_PostPwm(CAR_SRC_TEST, s_testMotor, 300);
                s_testTimer = now;
                s_testState = ST2_SETTLE;
            }
            break;
        case ST2_SETTLE:
            if ((uint32_t)(now - s_testTimer) >= 50)
            {
                i = s_testMotor;
                printf("IN1=%d IN2=%d (expect 1 0)\r\n",
                       (int)GPIO_ReadInputDataBit(s_motorDirPin[i][0].port, s_motorDirPin[i][0].pin),
                       (int)GPIO_ReadInputDataBit(s_motorDirPin[i][1].port, s_motorDirPin[i][1].pin));
                s_testTimer = now;
                s_testState = ST2_RUN;
            }
            break;
        case ST2_RUN:
            if ((uint32_t)(now - s_testTimer) >= 950)
            {
                Car_PostBrake(CAR_SRC_TEST);
                delta = Encoder_ReadDelta(s_testMotor);
                printf("M%d stop, encoder delta = %d\r\n", s_testMotor + 1, delta);
                s_testTimer = now;
                s_testState = ST2_REST;
            }
            break;
        case ST2_REST:
            if ((uint32_t)(now - s_testTimer) >= 500)
            {
                s_testMotor++;
                if (s_testMotor < MOTOR_NUM)
                {
                    Encoder_ReadDelta(s_testMotor);
                    printf("M%d run... ", s_testMotor + 1);
                    Buzzer_Beep(2000, 50);
                    Car_PostPwm(CAR_SRC_TEST, s_testMotor, 300);
                    s_testTimer = now;
                    s_testState = ST2_SETTLE;
                }
                else
                {
                    printf("[TEST 3/3] hand-turn each wheel in 10s\r\n");
                    for (i = 0; i < MOTOR_NUM; i++) Encoder_ClearTotal(i);
                    s_testSecond = 0;
                    s_testTimer = now;
                    s_testState = ST3_HAND;
                }
            }
            break;
        case ST3_HAND:
            if ((uint32_t)(now - s_testTimer) >= 1000)
            {
                Encoder_DiagDump();
                printf(" total: ENC1=%ld ENC2=%ld ENC3=%ld ENC4=%ld\r\n",
                       (long)Encoder_GetTotal(0), (long)Encoder_GetTotal(1),
                       (long)Encoder_GetTotal(2), (long)Encoder_GetTotal(3));
                s_testTimer = now;
                if (++s_testSecond >= 10)
                {
                    printf("[MOTOR TEST] done\r\n");
                    Car_TestLock(0);
                    s_testState = ST_IDLE;
                }
            }
            break;
        default:
            Car_TestLock(0);
            s_testState = ST_IDLE;
            break;
    }
}
