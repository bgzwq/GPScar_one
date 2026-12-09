#include "arm_link.h"
#include "hmc5883l.h"
#include "lidar.h"
#include "usart.h"
#include "timer.h"
#include "car.h"
#include "menu.h"
#include "estop.h"
#include "task_lxp.h"
#include "buzzer.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

static uint8_t s_rxBuf[ARM_LINK_RX_SIZE];
static volatile uint8_t s_rxWr;
static volatile uint8_t s_rxRd;
static ArmLink_Status_TypeDef s_st;
static uint8_t s_rxTrace[ARM_LINK_TRACE_SIZE];
static uint8_t s_txTrace[ARM_LINK_TRACE_SIZE];
static uint8_t s_rxTracePos;
static uint8_t s_txTracePos;

static uint8_t s_parseState;               /* 0 = waiting for A5, 1..6 = filling frame */
static uint8_t s_parseBuf[ARM_LINK_LEN - 1];
static uint32_t s_parseMs;

static uint8_t s_stopPending;              /* a STOP waits for the wheels to stand still */
static uint32_t s_stillSince;              /* wheels below threshold since ... */

static uint8_t s_turnState;                /* KEY 08: 1 = rotating, 2 = forward until obstacle */
static float   s_turnHeading0;             /* HMC5883 heading when the turn started */
static uint32_t s_turnStartMs;

static void ArmLink_TraceByte(uint8_t tx, uint8_t byte)
{
    uint8_t *buffer = tx ? s_txTrace : s_rxTrace;
    uint8_t *position = tx ? &s_txTracePos : &s_rxTracePos;
    buffer[*position] = byte;
    *position = (uint8_t)((*position + 1) % ARM_LINK_TRACE_SIZE);
    if (tx) s_st.txBytes++;
    else s_st.rxBytes++;
}

void USART1_IRQHandler(void)
{
    if (USART_GetITStatus(USART1, USART_IT_RXNE) != RESET)
    {
        uint8_t byte = (uint8_t)USART_ReceiveData(USART1);
        uint8_t next = (uint8_t)((s_rxWr + 1) % sizeof(s_rxBuf));
        ArmLink_TraceByte(0, byte);
        if (next != s_rxRd)
        {
            s_rxBuf[s_rxWr] = byte;
            s_rxWr = next;
        }
        else
        {
            s_st.rxDropped++;
        }
    }
}

void ArmLink_Init(void)
{
    NVIC_InitTypeDef NVIC_InitStructure;
    memset(&s_st, 0, sizeof(s_st));
    s_rxWr = 0;
    s_rxRd = 0;
    s_rxTracePos = 0;
    s_txTracePos = 0;
    s_parseState = 0;
    s_parseMs = 0;
    s_stopPending = 0;
    s_stillSince = 0;
    s_turnState = 0;
    s_turnHeading0 = 0.0f;
    s_turnStartMs = 0;

    Usart_Config();
    USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);

    NVIC_InitStructure.NVIC_IRQChannel = USART1_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 7;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);
}

/* The 5 bytes go out inside a critical section: USART1 is shared with printf
 * debug text, and an ACK that gets split by ASCII garbage would be dropped by
 * the arm's fixed-length parser. */
static void ArmLink_SendFrame(uint8_t x, uint8_t y, uint8_t key)
{
    uint8_t frame[ARM_LINK_LEN];
    uint8_t i;
    frame[0] = ARM_LINK_HEAD;
    frame[1] = x;
    frame[2] = y;
    frame[3] = key;
    frame[4] = ARM_LINK_TAIL;

    taskENTER_CRITICAL();
    for (i = 0; i < ARM_LINK_LEN; i++)
    {
        uint32_t guard = 100000u;
        ArmLink_TraceByte(1, frame[i]);
        USART_SendData(USART1, frame[i]);
        while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET)
        {
            if (--guard == 0) break;
        }
    }
    taskEXIT_CRITICAL();
    s_st.txFrames++;
    s_st.lastTxMs = Get_Ms();
}

static void ArmLink_SendAck(uint8_t x, uint8_t y, uint8_t key)
{
    ArmLink_SendFrame(x, y, (uint8_t)(key | ARM_KEY_ACK_FLAG));
    s_st.ackFrames++;
}

static void ArmLink_SendStopped(void)
{
    ArmLink_SendFrame(0x80, 0x80, ARM_KEY_STOPPED);
    s_st.stoppedFrames++;
}

/* Forward/backward speed follows the Y deviation from 0x80, mapped into the
 * (>20%, <80%) duty window: speed units ARM_LINK_SPEED_MIN..ARM_LINK_SPEED_MAX
 * (PWM = speed x 16 per mille). A centered Y carries no speed information:
 * fall back to the default 40% so a plain KEY 03/04 always moves the car. */
static int16_t ArmLink_DevSpeed(int16_t deviation)
{
    if (deviation < 0) deviation = 0;
    if (deviation > 127) deviation = 127;
    if (deviation == 0) return ARM_LINK_SPEED_FIXED;
    return (int16_t)(ARM_LINK_SPEED_MIN +
                     deviation * (ARM_LINK_SPEED_MAX - ARM_LINK_SPEED_MIN) / 127);
}

static uint8_t ArmLink_IsMotionKey(uint8_t key)
{
    return key == ARM_KEY_SPIN_LEFT || key == ARM_KEY_SPIN_RIGHT ||
           key == ARM_KEY_FORWARD || key == ARM_KEY_BACKWARD;
}

static void ArmLink_HandleFrame(uint32_t now)
{
    uint8_t x   = s_parseBuf[0];
    uint8_t y   = s_parseBuf[1];
    uint8_t key = s_parseBuf[2];

    s_st.lastRxMs = now;
    s_st.online = 1;
    s_st.rxFrames++;

    /* echo the received frame back unchanged (reception check on the arm side),
     * the ACK for an executed command follows separately */
    ArmLink_SendFrame(x, y, key);

    if (key != ARM_KEY_STOP && !ArmLink_IsMotionKey(key) &&
        key != ARM_KEY_RETURN && key != ARM_KEY_TURNAROUND)
        return;                                            /* reserved KEY: drop */

    if (s_st.returnLatched && key != ARM_KEY_RETURN)
        return;                                            /* after RETURN the session is over */

    if (ArmLink_IsMotionKey(key) || key == ARM_KEY_TURNAROUND)
    {
        if (g_mode != MODE_MANUAL && g_mode != MODE_VISION && g_mode != MODE_IDLE) return;
        if (Estop_IsActive())
        {
            /* stuck on the bumper: only a backward command may escape; it
             * force-clears the latch (GPIO re-trigger is muted briefly) */
            if (key != ARM_KEY_BACKWARD) return;
            Estop_ForceClear();
        }
    }
    else if (key == ARM_KEY_RETURN && Estop_IsActive())
    {
        return;
    }

    if (key != ARM_KEY_TURNAROUND) s_turnState = 0;        /* any other command cancels the turn */

    switch (key)
    {
        case ARM_KEY_STOP:
            s_st.motionActive = 0;
            s_st.returnLatched = 0;                        /* STOP opens a new session */
            Car_Stop();
            s_stopPending = 1;
            s_stillSince = 0;
            s_st.stoppedSent = 0;
            break;

        /* spins: fixed ~40% duty; forward/backward: speed follows Y deviation */
        case ARM_KEY_SPIN_LEFT:
            Car_PostTurn(CAR_SRC_ARM, CAR_DIR_LEFT, ARM_LINK_SPEED_FIXED);
            s_st.motionActive = 1;
            break;

        case ARM_KEY_SPIN_RIGHT:
            Car_PostTurn(CAR_SRC_ARM, CAR_DIR_RIGHT, ARM_LINK_SPEED_FIXED);
            s_st.motionActive = 1;
            break;

        case ARM_KEY_FORWARD:
            Car_PostDir(CAR_SRC_ARM, CAR_DIR_FORWARD, ArmLink_DevSpeed((int16_t)(0x80 - y)));
            s_st.motionActive = 1;
            break;

        case ARM_KEY_BACKWARD:
            Car_PostDir(CAR_SRC_ARM, CAR_DIR_BACKWARD, ArmLink_DevSpeed((int16_t)(y - 0x80)));
            s_st.motionActive = 1;
            break;

        /* spin 180 deg (closed loop on the HMC5883 heading), then forward at 30%
         * until an obstacle; supervised in ArmLink_Process */
        case ARM_KEY_TURNAROUND:
            s_turnHeading0 = HMC5883L_GetData()->heading;
            s_turnStartMs  = now;
            s_turnState    = 1;
            Car_PostTurn(CAR_SRC_ARM, CAR_DIR_LEFT, ARM_LINK_SPEED_TURN_SPIN);
            s_st.motionActive = 1;
            break;

        case ARM_KEY_RETURN:
            if (s_st.returnLatched)
                break;                                     /* already running: only re-ACK 0x89 */
            if (!SpecialTask_Start(2))                     /* return to the first map */
                return;                                    /* busy/estop: no ACK, arm retries */
            s_st.returnLatched = 1;
            s_st.motionActive = 0;
            Buzzer_BeepAsync(2400, 60);
            break;

        default:
            return;
    }

    s_st.lastX = x;
    s_st.lastY = y;
    s_st.lastKey = key;
    ArmLink_SendAck(x, y, key);
}

static void ArmLink_Feed(uint8_t byte, uint32_t now)
{
    if (s_parseState == 0)
    {
        if (byte == ARM_LINK_HEAD)
        {
            s_parseState = 1;
            s_parseMs = now;
        }
        return;
    }

    /* fixed length: an A5 or 5A inside the data never restarts/ends the frame */
    s_parseBuf[s_parseState - 1] = byte;
    s_parseState++;
    s_parseMs = now;
    if (s_parseState < ARM_LINK_LEN) return;
    s_parseState = 0;

    if (s_parseBuf[3] != ARM_LINK_TAIL)
    {
        s_st.frameErrors++;
        return;
    }
    ArmLink_HandleFrame(now);
}

void ArmLink_Process(uint32_t now)
{
    while (s_rxRd != s_rxWr)
    {
        uint8_t byte = s_rxBuf[s_rxRd];
        s_rxRd = (uint8_t)((s_rxRd + 1) % sizeof(s_rxBuf));
        ArmLink_Feed(byte, now);
    }
    if (s_parseState && (uint32_t)(now - s_parseMs) > ARM_LINK_FRAME_GAP_MS)
    {
        s_st.timeouts++;
        s_parseState = 0;
    }
    if (s_st.lastRxMs && (uint32_t)(now - s_st.lastRxMs) > ARM_LINK_ONLINE_MS)
    {
        s_st.online = 0;
    }

    /* KEY 08 task, phase 1: rotate until the HMC5883 heading moved ~180 deg.
     * Fallbacks: magnetometer dead -> timed rotation; absolute cap so the
     * car can never spin forever. Phase 2: forward at 30% until the lidar
     * sees <20cm ahead or the front ultrasonic <10cm, then stop: task over. */
    if (s_turnState == 1)
    {
        float dh = HMC5883L_GetData()->heading - s_turnHeading0;
        uint32_t elapsed = (uint32_t)(now - s_turnStartMs);
        uint8_t done = 0;
        while (dh > 180.0f) dh -= 360.0f;
        while (dh < -180.0f) dh += 360.0f;
        if (dh < 0) dh = -dh;
        if (dh >= ARM_TURN_TARGET_DEG) done = 1;
        else if (elapsed >= ARM_TURN_SENSOR_MS && dh < 3.0f && elapsed >= ARM_TURN_TIMED_MS) done = 1;
        else if (elapsed >= ARM_TURN_MAX_MS) done = 1;
        if (done)
        {
            s_turnState = 2;
            Car_PostDir(CAR_SRC_ARM, CAR_DIR_FORWARD, ARM_LINK_SPEED_TURN_FWD);
        }
    }
    else if (s_turnState == 2)
    {
        uint16_t front = Lidar_GetMinDistance(0, 45);
        if ((front && front < 200) || (g_distFixed > 0.0f && g_distFixed < 10.0f))
        {
            s_turnState = 0;
            s_st.motionActive = 0;
            Car_Stop();
            ArmLink_SendStopped();             /* KEY 40: the 08 task is over */
        }
    }

    /* one-shot commands keep driving until STOP / a new motion frame;
     * failsafe: nothing valid arrived for a while -> sender is probably dead.
     * The rotation phase of a turnaround is exempt (still executing). */
    if (s_st.motionActive && s_turnState != 1 && (uint32_t)(now - s_st.lastRxMs) > ARM_LINK_FAILSAFE_MS)
    {
        s_st.motionActive = 0;
        s_turnState = 0;
        Car_Stop();
    }

    /* STOPPED: only after the wheels really stand still for a while */
    if (s_stopPending && !s_st.stoppedSent)
    {
        uint8_t still = 1;
        uint8_t i;
        for (i = 0; i < MOTOR_NUM; i++)
        {
            int16_t v = Car_GetSpeed(i);
            if (v > ARM_LINK_STILL_PULSES || v < -ARM_LINK_STILL_PULSES) still = 0;
        }
        if (!still)
        {
            s_stillSince = 0;
        }
        else if (!s_stillSince)
        {
            s_stillSince = now;
        }
        else if ((uint32_t)(now - s_stillSince) >= ARM_LINK_STILL_MS)
        {
            ArmLink_SendStopped();
            s_st.stoppedSent = 1;
        }
    }
}

uint8_t ArmLink_IsOnline(void)
{
    if (!s_st.lastRxMs) return 0;
    return ((uint32_t)(Get_Ms() - s_st.lastRxMs) <= ARM_LINK_ONLINE_MS) ? 1 : 0;
}

const char *ArmLink_GetStateName(void)
{
    if (ArmLink_IsOnline()) return "ON  ";
    if (s_st.lastRxMs) return "LOST";
    return "WAIT";
}

ArmLink_Status_TypeDef *ArmLink_GetStatus(void)
{
    return &s_st;
}

uint8_t ArmLink_CopyTrace(uint8_t tx, uint8_t *out, uint8_t capacity)
{
    const uint8_t *buffer = tx ? s_txTrace : s_rxTrace;
    uint32_t total = tx ? s_st.txBytes : s_st.rxBytes;
    uint8_t position = tx ? s_txTracePos : s_rxTracePos;
    uint8_t available = total >= ARM_LINK_TRACE_SIZE ? ARM_LINK_TRACE_SIZE : (uint8_t)total;
    uint8_t count = capacity < available ? capacity : available;
    uint8_t start;
    uint8_t i;

    if (!out || !capacity) return 0;
    start = (uint8_t)((position + ARM_LINK_TRACE_SIZE - count) % ARM_LINK_TRACE_SIZE);
    for (i = 0; i < count; i++) out[i] = buffer[(start + i) % ARM_LINK_TRACE_SIZE];
    return count;
}
