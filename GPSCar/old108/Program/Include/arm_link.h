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
 *                     04 backward | 08 turn 180 then forward 30% | 09 RETURN
 * Spins (01/02) run at ARM_LINK_SPEED_FIXED (~40% duty); forward/backward
 * (03/04) follow the Y deviation (0..127 -> speed 13..49, i.e. >20%..<80% duty).
 * Chassis -> arm:     KEY|0x80 = ACK (echo X/Y)
 *                     0x40     = STOPPED (X/Y=80 80), sent only after
 *                                the wheels really stopped turning.
 *
 * Session rules implemented here:
 *  - commands are one-shot: a motion frame keeps driving until a STOP or a
 *    new motion frame arrives; failsafe: no valid frame for 3 s -> stop.
 *  - forward/backward with a centered Y (no deviation) use the default 40%.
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
#define ARM_KEY_TURNAROUND          0x08  /* spin 180 deg, then drive forward at 30% */
#define ARM_KEY_RETURN              0x09
#define ARM_KEY_STOPPED             0x40
#define ARM_KEY_ACK_FLAG            0x80

#define ARM_LINK_RX_SIZE            128
#define ARM_LINK_TRACE_SIZE         64
#define ARM_LINK_ONLINE_MS          1000
#define ARM_LINK_FRAME_GAP_MS       80
#define ARM_LINK_FAILSAFE_MS        3000 /* one-shot commands: motion runs until STOP;    */
                                         /* no valid frame for this long -> sender dead   */
#define ARM_LINK_STILL_PULSES       1    /* |encoder pulses / 20ms| at or below = still  */
#define ARM_LINK_STILL_MS           100  /* must stay still this long before STOPPED     */
#define ARM_LINK_SPEED_FIXED        25   /* spin keys 01/02: fixed speed (~40% duty)        */
#define ARM_LINK_SPEED_MIN          13   /* 03/04 variable window: PWM = speed x 16 per   */
#define ARM_LINK_SPEED_MAX          49   /* mille -> 13..49 = >20% .. <80% duty           */
#define ARM_LINK_SPEED_TURN_FWD     19   /* KEY 08: forward speed after the 180 (~30%)    */
#define ARM_LINK_SPEED_TURN_SPIN    38   /* KEY 08: in-place spin speed (~60% duty)       */

/* KEY 08 turnaround: closed-loop on the HMC5883 heading, with fallbacks.
 * Phase 2 (forward 30%) ends when lidar front <20cm or front US <10cm. */
#define ARM_TURN_TARGET_DEG         175.0f /* done threshold (a bit under 180)            */
#define ARM_TURN_SENSOR_MS          800  /* heading must move within this time ...       */
#define ARM_TURN_TIMED_MS           2500 /* ... otherwise fall back to this spin time    */
#define ARM_TURN_MAX_MS             6000 /* absolute cap, then drive forward anyway      */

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
