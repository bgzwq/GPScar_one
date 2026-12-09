#include "uart_host.h"
#include "bluetooth.h"
#include "lanyacon.h"
#include "menu.h"
#include "car.h"
#include "estop.h"
#include "location.h"
#include "gps.h"
#include "lidar.h"
#include "task_lxp.h"
#include "pick_task.h"
#include "map_store.h"
#include "sensor_adc.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

#define UART_HOST_FRAME_HEAD 0xA5
#define UART_HOST_FRAME_TAIL 0x5A

static UARTHost_Status_TypeDef s_status;
static char s_line[UART_HOST_LINE_SIZE];
static uint16_t s_lineLength;
static uint8_t s_discardLine;
static uint8_t s_frameState;
static uint8_t s_frameLength;
static uint8_t s_frameIndex;
static uint32_t s_frameMs;
static char s_framePayload[UART_HOST_LINE_SIZE + 1];

static int UARTHost_Value(const char *line, const char *key, char *out, uint16_t size)
{
    const char *p = strstr(line, key);
    uint16_t n = 0;
    if (!p || !size) return 0;
    p += strlen(key);
    while (*p == ' ' || *p == '	') p++;
    if (*p == '"') p++;
    while (*p && *p != ',' && *p != '}' && *p != '"' && n + 1 < size) out[n++] = *p++;
    out[n] = 0;
    return n > 0;
}

static void UARTHost_Manual(const char *command)
{
    /* 只投递命令, 真正写电机在 ControlTask(见 car.h 的说明) */
    if (!strcmp(command, "F") || !strcmp(command, "forward")) Car_PostDir(CAR_SRC_MANUAL, CAR_DIR_FORWARD, g_speed);
    else if (!strcmp(command, "B") || !strcmp(command, "back")) Car_PostDir(CAR_SRC_MANUAL, CAR_DIR_BACKWARD, g_speed);
    else if (!strcmp(command, "L") || !strcmp(command, "left")) Car_PostTurn(CAR_SRC_MANUAL, CAR_DIR_LEFT, g_speed);
    else if (!strcmp(command, "R") || !strcmp(command, "right")) Car_PostTurn(CAR_SRC_MANUAL, CAR_DIR_RIGHT, g_speed);
    else Car_Stop();
}

uint8_t Command_Exec(const char *line, const char *source)
{
    char value[40];
    char command[24];
    uint8_t hasCommand;
    uint8_t ok = 1;
    if (!line || !*line) return 0;
    hasCommand = UARTHost_Value(line, "\"cmd\":", command, sizeof(command)) != 0;
    s_status.rxCommands++;
    strncpy(s_status.lastCommand, line, sizeof(s_status.lastCommand) - 1);
    s_status.lastCommand[sizeof(s_status.lastCommand) - 1] = 0;
    if (source)
    {
        if (!strcmp(source, "WIFI")) s_status.wifi = 1;
        else if (!strcmp(source, "BT")) s_status.bluetooth = 1;
        else if (!strcmp(source, "VOICE")) s_status.voice = 1;
    }
    if (strlen(line) == 1 && strchr("FBLSR+-M", line[0]))
    {
        if (line[0] == '+') { if (g_speed <= 55) g_speed += 5; }
        else if (line[0] == '-') { if (g_speed >= 15) g_speed -= 5; }
        else if (line[0] == 'M') App_SwitchMode();
        else if (line[0] == 'S') Car_Stop();
        else if (g_mode == MODE_MANUAL && !Estop_IsActive()) UARTHost_Manual(line);
        return 1;
    }
    if (hasCommand && !strcmp(command, "voice") && UARTHost_Value(line, "\"text\":", value, sizeof(value)))
        return Command_Exec(value, "VOICE");
    if (!strcmp(line, "estop") || !strcmp(line, "stop") || (hasCommand && !strcmp(command, "estop")))
    {
        Estop_Request(ESTOP_SRC_SOFT);
        UARTHost_SendEvent("ESTOP", "ESP");
        return 1;
    }
    if (!strcmp(line, "reset") || (hasCommand && !strcmp(command, "reset")))
    {
        ok = Estop_Reset(ESTOP_SRC_SOFT);
        if (ok) App_SetMode(MODE_IDLE);
        return ok;
    }
    if (hasCommand)
    {
        strcpy(value, command);
        if (!strcmp(value, "key") && UARTHost_Value(line, "\"v\":", value, sizeof(value)))
        {
            ok = SpecialTask_OnBluetoothKey((uint8_t)strtoul(value, 0, 0));
        }
        else if (!strcmp(value, "goto_node"))
        {
            uint16_t id = 0;
            MiniMapPath_TypeDef path;
            MiniMapTile_TypeDef *start = MiniMapStore_GetActive();
            if (UARTHost_Value(line, "\"id\":", value, sizeof(value))) id = (uint16_t)strtoul(value, 0, 0);
            ok = start && MiniMapStore_PlanMaps(start->info.id, id, &path);
            if (ok) App_SetMode(MODE_PATROL);
        }
        else if (!strcmp(value, "mode") && UARTHost_Value(line, "\"v\":", value, sizeof(value)))
        {
            if (!strcmp(value, "PATROL")) App_SetMode(MODE_PATROL);
            else if (!strcmp(value, "MANUAL")) App_SetMode(MODE_MANUAL);
            else if (!strcmp(value, "IDLE")) App_SetMode(MODE_IDLE);
            else ok = 0;
        }
        else if (!strcmp(value, "speed") && UARTHost_Value(line, "\"v\":", value, sizeof(value)))
        {
            int speed = (int)(atof(value) * 100.0f);
            if (speed < 10) speed = 10;
            if (speed > 60) speed = 60;
            g_speed = (int16_t)speed;
        }
        else if (!strcmp(value, "teach") && UARTHost_Value(line, "\"act\":", value, sizeof(value)))
        {
            if (!strcmp(value, "add"))
            {
                char type[16] = "WAYPOINT";
                int16_t x = 0, y = 0;
                UARTHost_Value(line, "\"type\":", type, sizeof(type));
                if (UARTHost_Value(line, "\"x\":", value, sizeof(value))) x = (int16_t)(atof(value) * 100.0f);
                if (UARTHost_Value(line, "\"y\":", value, sizeof(value))) y = (int16_t)(atof(value) * 100.0f);
                MiniMapTile_TypeDef *map = MiniMapStore_CreateMap(type, "",
                    (int16_t)(x / (MINIMAP_W * MINIMAP_CELL_CM)),
                    (int16_t)(y / (MINIMAP_H * MINIMAP_CELL_CM)));
                if (map) snprintf(map->info.fileName, sizeof(map->info.fileName),
                                  "M%04u.MAP", (unsigned)map->info.id);
                ok = map != 0;
            }
            else if (!strcmp(value, "del") && UARTHost_Value(line, "\"id\":", value, sizeof(value)))
                ok = MiniMapStore_DeleteMap((uint16_t)strtoul(value, 0, 0));
        }
        else if (!strcmp(value, "pick"))
        {
            uint8_t type = 1, nums = 1, flags = 0;
            char detail[48];
            if (UARTHost_Value(line, "\"type\":", value, sizeof(value))) type = (uint8_t)strtoul(value, 0, 0);
            if (UARTHost_Value(line, "\"nums\":", value, sizeof(value))) nums = (uint8_t)strtoul(value, 0, 0);
            if (UARTHost_Value(line, "\"flags\":", value, sizeof(value))) flags = (uint8_t)strtoul(value, 0, 0);
            ok = PickTask_Start(type, nums, flags);
            snprintf(detail, sizeof(detail), "type=%u nums=%u flags=%u r=%u", type, nums, flags, ok);
            UARTHost_SendEvent(ok == 1 ? "PICK_START" : (ok == 2 ? "PICK_DUP" : "PICK_REJECT"), detail);
            ok = ok != 0;
        }
        else if (!strcmp(value, "ask"))
        {
            UARTHost_SendEvent("MAP_META", 0);
        }
        else ok = 0;
    }
    else if (!strcmp(line, "patrol") || !strcmp(line, "start")) App_SetMode(MODE_PATROL);
    else if (!strcmp(line, "manual")) App_SetMode(MODE_MANUAL);
    else if (g_mode == MODE_MANUAL && !Estop_IsActive()) UARTHost_Manual(line);
    else ok = 0;
    if (!ok) s_status.rxErrors++;
    return ok;
}

static void UARTHost_Write(const char *text)
{
    size_t length = strlen(text);
    if (length >= sizeof(s_status.lastTx)) length = sizeof(s_status.lastTx) - 1;
    memcpy(s_status.lastTx, text, length);
    s_status.lastTx[length] = 0;
    BT_SendString((char *)text);
}

void UARTHost_Init(void)
{
    memset(&s_status, 0, sizeof(s_status));
    s_lineLength = 0;
    s_discardLine = 0;
    s_frameState = 0;
    s_frameLength = 0;
    s_frameIndex = 0;
    s_frameMs = 0;
}

static void UARTHost_ExecuteFrame(uint32_t now)
{
    s_status.rxFrames++;
    s_status.lastRxMs = now;
    if (s_frameLength == 3)
    {
        LanyaCon_Feed(LANYA_FRAME_HEAD);
        LanyaCon_Feed((uint8_t)s_framePayload[0]);
        LanyaCon_Feed((uint8_t)s_framePayload[1]);
        LanyaCon_Feed((uint8_t)s_framePayload[2]);
        LanyaCon_Feed(LANYA_FRAME_TAIL);
        return;
    }
    if (!s_frameLength) return;
    memcpy(s_line, s_framePayload, s_frameLength);
    s_line[s_frameLength] = 0;
    strncpy(s_status.lastRx, s_line, sizeof(s_status.lastRx) - 1);
    s_status.lastRx[sizeof(s_status.lastRx) - 1] = 0;
    Command_Exec(s_line, "ESP");
}

void UARTHost_Process(uint32_t now)
{
    uint8_t byte;
    while (BT_ReadByte(&byte))
    {
        if (!s_frameState && s_lineLength == 0 && byte == UART_HOST_FRAME_HEAD)
        {
            s_frameState = 1;
            s_frameIndex = 0;
            s_frameMs = now;
            continue;
        }
        if (s_frameState)
        {
            if (s_frameIndex >= sizeof(s_framePayload))
            {
                s_status.rxFrameErrors++;
                s_frameState = 0;
                s_frameIndex = 0;
                continue;
            }
            s_framePayload[s_frameIndex++] = (char)byte;
            if (s_frameIndex == 1)
            {
                s_frameLength = byte;
                continue;
            }
            if (s_frameIndex == 4 && s_framePayload[3] == (char)UART_HOST_FRAME_TAIL)
            {
                s_status.rxFrames++;
                s_status.lastRxMs = now;
                LanyaCon_Feed(LANYA_FRAME_HEAD);
                LanyaCon_Feed((uint8_t)s_framePayload[0]);
                LanyaCon_Feed((uint8_t)s_framePayload[1]);
                LanyaCon_Feed((uint8_t)s_framePayload[2]);
                LanyaCon_Feed(LANYA_FRAME_TAIL);
                s_frameState = 0;
                s_frameIndex = 0;
                continue;
            }
            if (s_frameLength < UART_HOST_LINE_SIZE &&
                s_frameIndex == (uint16_t)s_frameLength + 2)
            {
                if (byte == UART_HOST_FRAME_TAIL)
                {
                    memmove(s_framePayload, s_framePayload + 1, s_frameLength);
                    UARTHost_ExecuteFrame(now);
                }
                else s_status.rxFrameErrors++;
                s_frameState = 0;
                s_frameIndex = 0;
                continue;
            }
            if (s_frameLength >= UART_HOST_LINE_SIZE && s_frameIndex == 4)
            {
                s_status.rxFrameErrors++;
                s_frameState = 0;
                s_frameIndex = 0;
            }
            continue;
        }
        if (byte == '\r' || byte == '\n')
        {
            if (s_lineLength)
            {
                s_line[s_lineLength] = 0;
                s_status.rxLines++;
                s_status.lastRxMs = now;
                strncpy(s_status.lastRx, s_line, sizeof(s_status.lastRx) - 1);
                s_status.lastRx[sizeof(s_status.lastRx) - 1] = 0;
                Command_Exec(s_line, "ESP");
                s_lineLength = 0;
            }
            s_discardLine = 0;
        }
        else if (s_lineLength == 0 && strchr("FBLRSM+-", byte))
        {
            char command[2] = { (char)byte, 0 };
            s_status.lastRx[0] = (char)byte;
            s_status.lastRx[1] = 0;
            Command_Exec(command, "ESP");
        }
        else if (!s_discardLine)
        {
            if ((uint32_t)s_lineLength + 1 < sizeof(s_line)) s_line[s_lineLength++] = (char)byte;
            else { s_discardLine = 1; s_lineLength = 0; s_status.rxErrors++; }
        }
    }
    if (s_frameState && (uint32_t)(now - s_frameMs) > 200)
    {
        s_status.rxFrameErrors++;
        s_frameState = 0;
        s_frameIndex = 0;
    }
    LanyaCon_Task(now);
}

void UARTHost_SendEvent(const char *event, const char *detail)
{
    char line[160];
    if (detail) snprintf(line, sizeof(line), "{\"ev\":\"%s\",\"detail\":\"%s\"}\r\n", event, detail);
    else
    {
        MiniMapTile_TypeDef *map;
        uint16_t i;
        snprintf(line, sizeof(line), "{\"ev\":\"%s\",\"maps\":%u}\r\n", event, MiniMapStore_GetCount());
        UARTHost_Write(line);
        for (i = 0; i < MiniMapStore_GetCount(); i++)
        {
            map = MiniMapStore_GetByIndex(i);
            snprintf(line, sizeof(line), "{\"map\":%u,\"name\":\"%s\",\"file\":\"%s\",\"sign\":[%d,%d]}\r\n",
                     map->info.id, map->info.name, map->info.fileName,
                     map->info.sign[0], map->info.sign[1]);
            UARTHost_Write(line);
        }
        return;
    }
    UARTHost_Write(line);
}

void UARTHost_SendTelemetry(uint32_t now)
{
    Location_DataTypeDef *loc = Location_GetData();
    GPS_DataTypeDef *gps = GPS_GetData();
    const MiniMapStatus_TypeDef *mmap = MiniMapStore_GetStatus();
    MiniMapTile_TypeDef *activeMap = MiniMapStore_GetActive();
    uint16_t mapId = activeMap ? activeMap->info.id : 0xFFFFu;
    char line[360];
    snprintf(line, sizeof(line),
        "{\"t\":%lu,\"x\":%.6f,\"y\":%.6f,\"h\":%.1f,\"v\":%.2f,\"mode\":\"%s\",\"bat\":%.2f,\"gps\":[%.6f,%.6f,%u],\"obs\":{\"front\":%u,\"left\":%u,\"right\":%u},\"basket\":%u,\"err\":%u},\"map\":[%u,%.0f,%.0f,%.0f]\r\n",
        (unsigned long)now, loc->longitude, loc->latitude, loc->heading, loc->speedKmh / 3.6f,
        Menu_GetModeName(), SensorADC_GetVoltage(ADC_CH_POWER1), gps->latitude, gps->longitude,
        loc->satellites, Lidar_GetMinDistance(0, 20), Lidar_GetMinDistance(90, 20),
        Lidar_GetMinDistance(270, 20), g_basket, Estop_GetSource(),
        mapId, mmap->xCm, mmap->yCm, mmap->heading);
    UARTHost_Write(line);
    s_status.txTelemetry++;
}

UARTHost_Status_TypeDef *UARTHost_GetStatus(void) { return &s_status; }
