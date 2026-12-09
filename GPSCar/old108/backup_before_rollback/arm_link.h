#ifndef __ARM_LINK_H
#define __ARM_LINK_H

#include "stm32f4xx.h"

/* Arm STM32 <-> chassis STM32 link, protocol v1 (USART1, PA9/PA10, 115200 8N1).
 *
 * Both directions use one fixed 5-byte frame: A5 X Y KEY 5A.
 * No SEQ, no CRC: every frame with a good head/tail is executed.
 * Old A6..6A, 26..62 and AF..FA frames are gone.
 *
 * Arm -> chassis KEY: 00 STOP | 01 spin left | 02 spin right | 03 forward |
 *                     04 backward | 08 RETURN
 * Spins (01/02) run at ARM_LINK_SPEED_FIXED (~40% duty); forward/backward
 * (03/04) follow the Y deviation (0..127 -> speed 15..60).
 * Chassis -> arm:     KEY|0x80 = ACK (echo X/Y)
 *                     0x40     = STOPPED (X/Y=80 80), sent only after
 *                                the wheels really stopped turning.
 *
 * Session rules implemented here:
 *  - no fresh motion frame for 250 ms -> chassis stops by itself.
 *  - RETURN starts the return once; repeats only get another 0x88 ACK.
 *  - a STOP clears the RETURN latch and opens a new session.
 */
#define ARM_LINK_HEAD               0xA5
#define ARM_LINK_TAIL               0x5A
#define ARM_LINK_LEN                5

#define ARM_KEY_STOP                0x00
#define ARM_KEY_SPIN_LEFT           0x01
#define ARM_KEY_SPIN_RIGHT          0x02
#define ARM_KEY_FORWARD             0x03
#define ARM_KEY_BACKWARD            0x04
#define ARM_KEY_RETURN              0x08
#define ARM_KEY_STOPPED             0x40
#define ARM_KEY_ACK_FLAG            0x80

#define ARM_LINK_RX_SIZE            128
#define ARM_LINK_TRACE_SIZE         64
#define ARM_LINK_ONLINE_MS          1000
#define ARM_LINK_FRAME_GAP_MS       80
#define ARM_LINK_MOTION_TIMEOUT_MS  250  /* remote heartbeat: stop when motion frames stop */
#define ARM_LINK_STILL_PULSES       1    /* |encoder pulses / 20ms| at or below = still  */
#define ARM_LINK_STILL_MS           100  /* must stay still this long before STOPPED     */
#define ARM_LINK_SPEED_FIXED        25   /* KEY 00..04 run at this fixed speed (~40% duty) */

typedef struct
{
    uint32_t rxBytes;
    uint32_t txBytes;
    uint32_t rxDropped;
    uint32_t rxFrames;
    uint32_t txFrames;
    uint32_t ackFrames;
    uint32_t stoppedFrames;
    uint32_t frameErrors;
    uint32_t timeouts;
    uint32_t lastRxMs;
    uint32_t lastTxMs;
    uint8_t online;
    uint8_t lastX;         /* X/Y/KEY of the last accepted command */
    uint8_t lastY;
    uint8_t lastKey;
    uint8_t motionActive;  /* wheels are driven by arm motion frames right now */
    uint8_t returnLatched; /* RETURN accepted, return runs once until next STOP */
    uint8_t stoppedSent;   /* STOPPED for the current STOP was already sent */
} ArmLink_Status_TypeDef;

void ArmLink_Init(void);
void ArmLink_Process(uint32_t now);
uint8_t ArmLink_IsOnline(void);
const char *ArmLink_GetStateName(void);
ArmLink_Status_TypeDef *ArmLink_GetStatus(void);
uint8_t ArmLink_CopyTrace(uint8_t tx, uint8_t *out, uint8_t capacity);

#endif
