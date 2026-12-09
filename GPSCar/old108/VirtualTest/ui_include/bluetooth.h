#ifndef VIRTUAL_TEST_UI_BLUETOOTH_H
#define VIRTUAL_TEST_UI_BLUETOOTH_H
#include "ui_stubs.h"

typedef struct
{
    uint32_t rxBytes;
    uint32_t txBytes;
    uint32_t rxDropped;
} BT_Status_TypeDef;

BT_Status_TypeDef *BT_GetStatus(void);
uint8_t BT_CopyTrace(uint8_t tx, uint8_t *out, uint8_t capacity);
#endif
