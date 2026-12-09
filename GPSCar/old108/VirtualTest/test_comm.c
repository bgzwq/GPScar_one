#include <stdio.h>
#include <string.h>
#include "timer.h"
#include "menu.h"
#include "car.h"

static int failed;
static uint32_t nowMs;
WorkMode_TypeDef g_mode = MODE_MANUAL;
#define CHECK(c) do { if (c) printf("PASS %s\n", #c); else { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); failed++; } } while (0)

static int16_t remoteWheels[4];
uint32_t Get_Ms(void) { return nowMs; }
void Usart_Config(void) {}
void Car_Stop(void) { memset(remoteWheels, 0, sizeof(remoteWheels)); }
void Car_PostWheels(uint8_t src, const int16_t *w) { (void)src; memcpy(remoteWheels, w, sizeof(remoteWheels)); }
void Car_PostLR(uint8_t src, int16_t left, int16_t right)
{
    (void)src;
    remoteWheels[0] = remoteWheels[1] = left;
    remoteWheels[2] = remoteWheels[3] = right;
}
void CarLED_Toggle(uint8_t id) { (void)id; }
uint8_t SpecialTask_OnBluetoothKey(uint8_t key) { (void)key; return 0; }
void Buzzer_BeepAsync(uint16_t frequency, uint16_t duration) { (void)frequency; (void)duration; }
const char *Menu_GetModeName(void) { return "MANUAL"; }

#include "../Program/Source/bluetooth.c"
#include "../Program/Source/K230.c"

static void EspFeed(uint8_t byte)
{
    testUsartRx[1] = byte;
    USART2_IRQHandler();
}

static void K230Feed(uint8_t byte)
{
    testUsartRx[0] = byte;
    USART1_IRQHandler();
}

int main(void)
{
    static const uint8_t espFrame[4] = {0xA5, 0x80, 0x80, 0x04};
    static const uint8_t k230Frame[8] = {0x55, 0x00, 0x00, 0x14, 0x00, 0x00, 0x28, 0x00};
    static const uint8_t k230Tx[4] = {0xAA, 0x01, 0x00, 0xAB};
    uint8_t out[64];
    uint8_t count;
    uint8_t byte;
    uint8_t i;

    BT_Init();
    K230_Init();
    for (i = 0; i < sizeof(espFrame); i++) EspFeed(espFrame[i]);
    CHECK(BT_GetStatus()->rxBytes == 4 && BT_GetStatus()->rxDropped == 0);
    count = BT_CopyTrace(0, out, sizeof(out));
    CHECK(count == 4 && !memcmp(out, espFrame, sizeof(espFrame)));
    for (i = 0; i < sizeof(espFrame); i++) CHECK(BT_ReadByte(&byte) == 1 && byte == espFrame[i]);
    CHECK(BT_ReadByte(&byte) == 0);

    BT_SendString("OK\n");
    CHECK(BT_GetStatus()->txBytes == 3);
    count = BT_CopyTrace(1, out, sizeof(out));
    CHECK(count == 3 && !memcmp(out, "OK\n", 3));
    CHECK(testUsartTxLen[1] == 3 && !memcmp(testUsartTx[1], "OK\n", 3));

    for (i = 0; i < 70; i++) EspFeed(i);
    CHECK(BT_GetStatus()->rxBytes == 74 && BT_GetStatus()->rxDropped == 7);
    count = BT_CopyTrace(0, out, sizeof(out));
    CHECK(count == 64 && out[63] == 69);

    for (i = 0; i < 8; i++) K230Feed(0xFF);
    nowMs = 0;
    K230_Process();
    CHECK(K230_GetStatus()->rxBytes == 8 && K230_GetStatus()->rxFrames == 0);
    CHECK(K230_GetStatus()->overflow == 0);

    for (i = 0; i < sizeof(k230Frame); i++) K230Feed(k230Frame[i]);
    nowMs = 10;
    K230_Process();
    CHECK(K230_GetStatus()->rxBytes == 16 && K230_GetStatus()->rxFrames == 1);
    CHECK(K230_GetStatus()->raw.x == 20 && K230_GetStatus()->raw.y == 40 && K230_GetStatus()->online);
    count = K230_CopyTrace(0, out, 8);
    CHECK(count == 8 && !memcmp(out, k230Frame, sizeof(k230Frame)));

    K230_SendCmd(K230_CMD_TRACK_START, 0, 0);
    CHECK(K230_GetStatus()->txBytes == 4 && K230_GetStatus()->txFrames == 1);
    count = K230_CopyTrace(1, out, sizeof(out));
    CHECK(count == 4 && !memcmp(out, k230Tx, sizeof(k230Tx)));
    CHECK(testUsartTxLen[0] == 4 && !memcmp(testUsartTx[0], k230Tx, sizeof(k230Tx)));

    {
        static const uint8_t remoteFrame[5] = {0xA5, 128, 0, 0, 0x5A};
        static const uint8_t badRemoteFrame[5] = {0xA5, 128, 255, 0, 0x00};
        for (i = 0; i < sizeof(remoteFrame); i++) K230Feed(remoteFrame[i]);
        nowMs = 20;
        K230_Process();
        CHECK(K230_GetStatus()->rxRemoteFrames == 1 && K230_GetStatus()->rxRemoteErrors == 0);
        CHECK(remoteWheels[0] == 60 && remoteWheels[1] == 60 && remoteWheels[2] == 60 && remoteWheels[3] == 60);
        count = K230_CopyTrace(0, out, 5);
        CHECK(count == 5 && !memcmp(out, remoteFrame, sizeof(remoteFrame)));
        for (i = 0; i < sizeof(badRemoteFrame); i++) K230Feed(badRemoteFrame[i]);
        nowMs = 30;
        K230_Process();
        CHECK(K230_GetStatus()->rxRemoteFrames == 1 && K230_GetStatus()->rxRemoteErrors == 1 && remoteWheels[0] == 60);
    }

    printf("COMM RESULT: %s\n", failed ? "FAIL" : "PASS");
    return failed ? 1 : 0;
}
