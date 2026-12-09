#include <stdio.h>
#include <math.h>
#include "i2c.h"
#include "hmc5883l.h"
static int failed;
#define CHECK(c) do { if (c) printf("PASS %s\n", #c); else { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); failed++; } } while (0)
#include "../Drive/Source/hmc5883l.c"

static void SetRaw(int16_t x, int16_t y, int16_t z)
{
    i2cRegisters[3] = (uint8_t)((uint16_t)x >> 8);
    i2cRegisters[4] = (uint8_t)x;
    i2cRegisters[5] = (uint8_t)((uint16_t)z >> 8);
    i2cRegisters[6] = (uint8_t)z;
    i2cRegisters[7] = (uint8_t)((uint16_t)y >> 8);
    i2cRegisters[8] = (uint8_t)y;
}

static void SetId(uint8_t a, uint8_t b, uint8_t c)
{
    i2cRegisters[10] = a;
    i2cRegisters[11] = b;
    i2cRegisters[12] = c;
}

int main(void)
{
    HMC5883L_DataTypeDef *data;
    uint8_t i;

    SetId('H', '4', '3');
    CHECK(HMC5883L_Init() == 0);
    data = HMC5883L_GetData();
    CHECK(data->online == 1);
    CHECK(i2cRegisters[0] == 0x70 && i2cRegisters[1] == 0x20 && i2cRegisters[2] == 0x00);
    SetRaw(100, 100, -200);
    CHECK(HMC5883L_Read() == 0);
    CHECK(data->rawX == 100 && data->rawY == 100 && data->rawZ == -200);
    CHECK(fabsf(data->heading - 45.0f) < 0.01f);
    CHECK(fabsf(data->xuT - 9.2f) < 0.01f && fabsf(data->yuT - 9.2f) < 0.01f && fabsf(data->zuT + 18.4f) < 0.01f);
    CHECK(data->samples == 1 && data->errors == 0);

    HMC5883L_SetCalibration(100.0f, 100.0f, 1.0f, 1.0f);
    CHECK(HMC5883L_Read() == 0 && fabsf(data->heading) < 0.01f);
    HMC5883L_SetCalibration(0.0f, 0.0f, 1.0f, 1.0f);
    SetRaw(100, -100, -200);
    CHECK(HMC5883L_Read() == 0 && fabsf(data->heading - 315.0f) < 0.01f);

    i2cBusy = 1;
    CHECK(HMC5883L_Read() == 1);
    CHECK(data->errors == 1 && data->online == 1);
    for (i = 1; i < 6; i++) HMC5883L_Read();
    CHECK(data->errors == 6 && data->online == 0);
    i2cBusy = 0;
    CHECK(HMC5883L_Read() == 0 && data->online == 1 && data->errors == 0);
    SetId('B', 'A', 'D');
    CHECK(HMC5883L_Init() == 2);
    CHECK(data->online == 0);
    printf("HMC RESULT: %s\n", failed ? "FAIL" : "PASS");
    return failed ? 1 : 0;
}
