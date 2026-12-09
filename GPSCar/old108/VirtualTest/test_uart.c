#include <stdio.h>
#include <string.h>
#include "uart_host.h"
#include "menu.h"
#include "car.h"
#include "estop.h"
#include "location.h"
#include "lanyacon.h"
#include "ff.h"

static int failed;
static uint8_t rx[1024], tx[4096];
static uint32_t rxRead, rxLength, txLen;
static int lastDirection, moveCalls;
static int specialKey;
static uint8_t stopped;
static int16_t remoteWheels[4];
WorkMode_TypeDef g_mode = MODE_IDLE;
int16_t g_speed = 30;
uint8_t g_basket;
#define CHECK(c) do { if (c) printf("PASS %s\n", #c); else { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); failed++; } } while (0)

uint8_t BT_ReadByte(uint8_t *b) { if (rxRead >= rxLength) return 0; *b = rx[rxRead++]; return 1; }
void BT_SendString(char *s) { size_t n = strlen(s); if (txLen + n < sizeof(tx)) { memcpy(tx + txLen, s, n); txLen += n; tx[txLen] = 0; } }
void Car_Move(CarDir_TypeDef d, int16_t s) { (void)s; lastDirection = d; moveCalls++; stopped = 0; }
void Car_Turn(CarDir_TypeDef d, int16_t s) { Car_Move(d, s); }
void Car_PostDir(uint8_t src, CarDir_TypeDef d, int16_t s) { (void)src; Car_Move(d, s); }
void Car_PostTurn(uint8_t src, CarDir_TypeDef d, int16_t s) { (void)src; Car_Turn(d, s); }
void Car_PostLR(uint8_t src, int16_t left, int16_t right)
{
    (void)src;
    remoteWheels[0] = remoteWheels[1] = left;
    remoteWheels[2] = remoteWheels[3] = right;
}
void CarLED_Toggle(uint8_t id) { (void)id; }
uint32_t Get_Ms(void) { return 1000; }
void Car_Stop(void) { stopped = 1; }
uint8_t SpecialTask_OnBluetoothKey(uint8_t key) { specialKey = key; return 1; }
void Estop_Request(uint8_t s) { (void)s; stopped = 1; }
uint8_t Estop_Reset(uint8_t s) { (void)s; return 1; }
uint8_t Estop_IsActive(void) { return stopped; }
uint8_t Estop_GetSource(void) { return stopped ? 2 : 0; }
void App_SetMode(WorkMode_TypeDef m) { g_mode = m; stopped = 0; }
void App_SwitchMode(void) { g_mode = MODE_MANUAL; }
const char *Menu_GetModeName(void) { return "TEST"; }
static Location_DataTypeDef loc;
static GPS_DataTypeDef gps;
Location_DataTypeDef *Location_GetData(void) { return &loc; }
GPS_DataTypeDef *GPS_GetData(void) { return &gps; }
uint16_t Lidar_GetMinDistance(uint16_t c, uint16_t w) { (void)c; (void)w; return 800; }
float SensorADC_GetVoltage(int c) { (void)c; return 12.0f; }

FRESULT f_open(FIL *f, const char *p, uint8_t m) { (void)f; (void)p; (void)m; return FR_NOT_READY; }
FRESULT f_read(FIL *f, void *b, UINT n, UINT *r) { return FR_NOT_READY; }
FRESULT f_write(FIL *f, const void *b, UINT n, UINT *w) { return FR_NOT_READY; }
FRESULT f_lseek(FIL *f, uint32_t p) { return FR_NOT_READY; }
FRESULT f_close(FIL *f) { return FR_OK; }
FRESULT f_mkdir(const char *p) { return FR_OK; }

#include "../Mid/Src/map_collent.c"
#include "../Program/Source/lanyacon.c"
#include "../Program/Source/uart_host.c"

static void feedBytes(const uint8_t *data, uint16_t length)
{
    memcpy(rx, data, length);
    rxLength = length;
    rxRead = 0;
    UARTHost_Process(1000);
}

static void feed(const char *s)
{
    feedBytes((const uint8_t *)s, (uint16_t)strlen(s));
}
int main(void)
{
    static const uint8_t joystickFrame[6] = {0xA5, 3, 128, 0, 0, 0x5A};
    static const char command[] = "{\"cmd\":\"speed\",\"v\":0.50}";
    uint8_t frame[96];
    uint8_t i;
    UARTHost_Init();
    Command_Exec("manual", "BT");
    feed("F");
    CHECK(g_mode == MODE_MANUAL && lastDirection == CAR_DIR_FORWARD && moveCalls == 1);
    feed("{\"cmd\": \"speed\", \"v\": 0.45}\r\n");
    CHECK(g_speed == 45);
    feed("{\"cmd\": \"teach\", \"act\": \"add\", \"type\": \"PARK\", \"x\": 1.5, \"y\": 2.5}\r\n");
    CHECK(MapCollent_GetCount() == 1);
    CHECK(MapCollent_GetNode(0)->x == 150 && MapCollent_GetNode(0)->y == 250);
    feed("{\"cmd\": \"voice\", \"text\": \"start\"}\r\n");
    CHECK(g_mode == MODE_PATROL);
    feed("{\"cmd\": \"estop\"}\n");
    CHECK(stopped);
    feed("F");
    CHECK(moveCalls == 1);
    feed("{\"cmd\": \"reset\"}\n");
    CHECK(g_mode == MODE_IDLE && !stopped);
    feed("{\"cmd\":\"key\",\"v\":4}\n");
    CHECK(specialKey == 4);
    feed("{\"cmd\": \"ask\", \"what\": \"map\"}\n");
    CHECK(strstr((char *)tx, "MAP_META") != 0);

    frame[0] = 0xA5;
    frame[1] = (uint8_t)strlen(command);
    memcpy(frame + 2, command, strlen(command));
    frame[2 + strlen(command)] = 0x5A;
    feedBytes(frame, (uint16_t)(3 + strlen(command)));
    CHECK(g_speed == 50 && UARTHost_GetStatus()->rxFrames == 1 && UARTHost_GetStatus()->rxFrameErrors == 0);
    g_mode = MODE_MANUAL;
    feedBytes(joystickFrame, sizeof(joystickFrame));
    CHECK(remoteWheels[0] == 60 && remoteWheels[1] == 60 && remoteWheels[2] == 60 && remoteWheels[3] == 60);
    CHECK(LanyaCon_GetData()->frames == 1 && UARTHost_GetStatus()->rxFrames == 2);
    for (i = 0; i < sizeof(joystickFrame); i++) frame[i] = joystickFrame[i];
    frame[sizeof(joystickFrame) - 1] = 0;
    feedBytes(frame, sizeof(joystickFrame));
    CHECK(UARTHost_GetStatus()->rxFrames == 2 && UARTHost_GetStatus()->rxFrameErrors == 1 && LanyaCon_GetData()->frames == 1);
    printf("UART RESULT: %s\n", failed ? "FAIL" : "PASS");
    return failed ? 1 : 0;
}
