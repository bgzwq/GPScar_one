#include <stdio.h>
#include <string.h>
#include "lidar.h"
static int failed;
#define CHECK(c) do { if (c) printf("PASS %s\n", #c); else { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); failed++; } } while (0)
#include "../Program/Source/lidar.c"

static uint16_t writePos;

static void FeedByte(uint8_t value)
{
    s_dma[writePos] = value;
    writePos = (writePos + 1) % LIDAR_DMA_SIZE;
    dma1Stream1Counter = LIDAR_DMA_SIZE - writePos;
}

static void FeedDescriptor(void)
{
    static const uint8_t descriptor[7] = {0xA5, 0x5A, 0x05, 0x00, 0x00, 0x40, 0x81};
    uint8_t i;
    for (i = 0; i < sizeof(descriptor); i++) FeedByte(descriptor[i]);
}

static void FeedNode(uint16_t angle, uint16_t distance, uint8_t start, uint8_t valid)
{
    uint16_t angleQ6 = angle * 64;
    uint16_t distanceQ2 = distance * 4;
    uint8_t node[5];
    node[0] = (47 << 2) | (start ? 0x01 : 0x02);
    node[1] = (uint8_t)((angleQ6 & 0x7F) << 1);
    if (valid) node[1] |= 1;
    node[2] = (uint8_t)(angleQ6 >> 7);
    node[3] = (uint8_t)distanceQ2;
    node[4] = (uint8_t)(distanceQ2 >> 8);
    for (start = 0; start < 5; start++) FeedByte(node[start]);
}

int main(void)
{
    Lidar_DataTypeDef *data;
    uint32_t errors;

    Lidar_Init();
    data = Lidar_GetData();
    CHECK(data->motorOn == 1 && data->motorPwm == LIDAR_DEFAULT_PWM);
    Lidar_Process(100);
    Lidar_Process(200);
    FeedByte(0x00);
    FeedByte(0xA5);
    FeedDescriptor();
    FeedNode(0, 1000, 1, 1);
    FeedNode(359, 850, 0, 1);
    FeedNode(90, 1200, 0, 1);
    Lidar_Process(300);
    CHECK(data->online == 1);
    CHECK(data->nodes == 3 && data->scans == 1);
    CHECK(data->distanceMm[0] == 1000);
    CHECK(data->distanceMm[359] == 850);
    CHECK(data->distanceMm[90] == 1200);
    CHECK(Lidar_GetMinDistance(0, 2) == 850);

    FeedNode(10, 500, 1, 1);
    Lidar_Process(400);
    CHECK(data->scans == 2);
    CHECK(data->rpm == 600);
    CHECK(data->distanceMm[0] == 0 && data->distanceMm[359] == 0);
    CHECK(data->distanceMm[10] == 500);

    errors = data->errors;
    FeedNode(20, 700, 0, 0);
    Lidar_Process(410);
    CHECK(data->errors > errors);

    Lidar_SetMotorPwm(1200);
    CHECK(data->motorPwm == 1000 && tim9Compare1 == RPLIDAR_PWM_PERIOD);
    Lidar_SetMotorEnabled(0);
    CHECK(data->motorOn == 0 && data->online == 0 && tim9Compare1 == 0);
    Lidar_SetMotorEnabled(1);
    Lidar_AdjustMotorPwm(-2000);
    CHECK(data->motorPwm == 0 && tim9Compare1 == 0);
    Lidar_AdjustMotorPwm(2000);
    CHECK(data->motorPwm == 1000 && tim9Compare1 == RPLIDAR_PWM_PERIOD);

    Lidar_Process(1000);
    CHECK(data->online == 0 && data->rpm == 0);
    CHECK(data->distanceMm[10] == 0);
    printf("LIDAR RESULT: %s\n", failed ? "FAIL" : "PASS");
    return failed ? 1 : 0;
}
