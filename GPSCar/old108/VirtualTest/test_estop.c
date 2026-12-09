#include <stdio.h>
#include "timer.h"
#include "estop.h"

static int failed;
static uint32_t stopCalls;
#define CHECK(c) do { if (c) printf("PASS %s\n", #c); else { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); failed++; } } while (0)

void Car_Stop(void) { stopCalls++; }
void Delay_ms(uint32_t ms) { (void)ms; }

#include "../Program/Source/estop.c"

int main(void)
{
    testGpioInput[1] = GPIO_Pin_0;
    Estop_Init();
    CHECK((testGpioOutput[2] & GPIO_Pin_4) && !Estop_IsActive());
    Estop_Request(ESTOP_SRC_SOFT);
    CHECK(!(testGpioOutput[2] & GPIO_Pin_4) && stopCalls == 1 && Estop_GetCount() == 1);
    Estop_Request(ESTOP_SRC_SOFT);
    Estop_Task(5);
    CHECK(stopCalls == 2 && Estop_GetCount() == 1 && !(testGpioOutput[2] & GPIO_Pin_4));
    CHECK(Estop_Reset(ESTOP_SRC_SOFT) && !Estop_IsActive() && (testGpioOutput[2] & GPIO_Pin_4));
    testGpioInput[1] = 0;
    Estop_Task(10);
    Estop_Task(15);
    CHECK(!Estop_IsActive() && (testGpioOutput[2] & GPIO_Pin_4));
    Estop_Task(20);
    CHECK(Estop_IsActive() && Estop_GetCount() == 2 && !(testGpioOutput[2] & GPIO_Pin_4));
    CHECK(!Estop_Reset(ESTOP_SRC_SOFT) && Estop_IsActive() && !(testGpioOutput[2] & GPIO_Pin_4));
    testGpioInput[1] = GPIO_Pin_0;
    CHECK(Estop_Reset(ESTOP_SRC_SOFT) && (testGpioOutput[2] & GPIO_Pin_4));
    printf("ESTOP RESULT: %s\n", failed ? "FAIL" : "PASS");
    return failed ? 1 : 0;
}
