#include "lidar.h"
#include "timer.h"
#include <math.h>
#include <string.h>

#define LIDAR_PWM_PERIOD          16800
#define LIDAR_PACKET_HEADER_SIZE  10
#define LIDAR_PACKET_MAX_SIZE     (LIDAR_PACKET_HEADER_SIZE + 2 * 255)
#define LIDAR_ONLINE_TIMEOUT_MS   500
#define LIDAR_FILTER_HOLD_SCANS 2
#define LIDAR_FILTER_JUMP_MM    500

static uint8_t s_dma[LIDAR_DMA_SIZE];
static uint16_t s_read;
static Lidar_DataTypeDef s_data;
static uint8_t s_cellAge[LIDAR_SECTORS];
static uint8_t s_packet[LIDAR_PACKET_MAX_SIZE];
static uint16_t s_packetLength;
static uint16_t s_expectedSize;
static uint32_t s_lastScanMs;

static uint16_t Lidar_ReadU16(const uint8_t *data)
{
    return (uint16_t)(data[0] | ((uint16_t)data[1] << 8));
}

static void Lidar_MotorApply(void)
{
    uint32_t pulse = s_data.motorOn ? (uint32_t)s_data.motorPwm : 0;
    TIM_SetCompare1(TIM9, (uint16_t)(pulse * LIDAR_PWM_PERIOD / 1000));
}

static void Lidar_MotorInit(void)
{
    GPIO_InitTypeDef gpio;
    TIM_TimeBaseInitTypeDef timer;
    TIM_OCInitTypeDef oc;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOE, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM9, ENABLE);

    gpio.GPIO_Mode = GPIO_Mode_AF;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_PuPd = GPIO_PuPd_NOPULL;
    gpio.GPIO_Speed = GPIO_Speed_100MHz;
    gpio.GPIO_Pin = GPIO_Pin_5;
    GPIO_Init(GPIOE, &gpio);
    GPIO_PinAFConfig(GPIOE, GPIO_PinSource5, GPIO_AF_TIM9);

    timer.TIM_Prescaler = 0;
    timer.TIM_CounterMode = TIM_CounterMode_Up;
    timer.TIM_Period = LIDAR_PWM_PERIOD - 1;
    timer.TIM_ClockDivision = TIM_CKD_DIV1;
    timer.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(TIM9, &timer);

    oc.TIM_OCMode = TIM_OCMode_PWM1;
    oc.TIM_OutputState = TIM_OutputState_Enable;
    oc.TIM_OutputNState = TIM_OutputNState_Disable;
    oc.TIM_Pulse = 0;
    oc.TIM_OCPolarity = TIM_OCPolarity_High;
    oc.TIM_OCNPolarity = TIM_OCNPolarity_High;
    oc.TIM_OCIdleState = TIM_OCIdleState_Reset;
    oc.TIM_OCNIdleState = TIM_OCIdleState_Reset;
    TIM_OC1Init(TIM9, &oc);
    TIM_OC1PreloadConfig(TIM9, TIM_OCPreload_Enable);
    TIM_ARRPreloadConfig(TIM9, ENABLE);
    TIM_Cmd(TIM9, ENABLE);
    Lidar_MotorApply();
}

static void Lidar_UartInit(void)
{
    GPIO_InitTypeDef gpio;
    USART_InitTypeDef uart;
    DMA_InitTypeDef dma;
    NVIC_InitTypeDef nvic;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOD | RCC_AHB1Periph_DMA1, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART3, ENABLE);
    gpio.GPIO_Mode = GPIO_Mode_AF;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_PuPd = GPIO_PuPd_UP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_Pin = GPIO_Pin_8 | GPIO_Pin_9;
    GPIO_Init(GPIOD, &gpio);
    GPIO_PinAFConfig(GPIOD, GPIO_PinSource8, GPIO_AF_USART3);
    GPIO_PinAFConfig(GPIOD, GPIO_PinSource9, GPIO_AF_USART3);

    uart.USART_BaudRate = LIDAR_BAUD_RATE;
    uart.USART_WordLength = USART_WordLength_8b;
    uart.USART_StopBits = USART_StopBits_1;
    uart.USART_Parity = USART_Parity_No;
    uart.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    uart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_Init(USART3, &uart);

    DMA_DeInit(DMA1_Stream1);
    {
        uint32_t guard = 100000u;
        while ((DMA_GetCmdStatus(DMA1_Stream1) != DISABLE) && (--guard != 0)) {}
    }
    dma.DMA_Channel = DMA_Channel_4;
    dma.DMA_PeripheralBaseAddr = (uint32_t)&USART3->DR;
    dma.DMA_Memory0BaseAddr = (uint32_t)s_dma;
    dma.DMA_DIR = DMA_DIR_PeripheralToMemory;
    dma.DMA_BufferSize = LIDAR_DMA_SIZE;
    dma.DMA_PeripheralInc = DMA_PeripheralInc_Disable;
    dma.DMA_MemoryInc = DMA_MemoryInc_Enable;
    dma.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte;
    dma.DMA_MemoryDataSize = DMA_MemoryDataSize_Byte;
    dma.DMA_Mode = DMA_Mode_Circular;
    dma.DMA_Priority = DMA_Priority_VeryHigh;
    dma.DMA_FIFOMode = DMA_FIFOMode_Disable;
    dma.DMA_FIFOThreshold = DMA_FIFOThreshold_Full;
    dma.DMA_MemoryBurst = DMA_MemoryBurst_Single;
    dma.DMA_PeripheralBurst = DMA_PeripheralBurst_Single;
    DMA_Init(DMA1_Stream1, &dma);
    DMA_Cmd(DMA1_Stream1, ENABLE);
    USART_DMACmd(USART3, USART_DMAReq_Rx, ENABLE);
    USART_ITConfig(USART3, USART_IT_IDLE, ENABLE);

    nvic.NVIC_IRQChannel = USART3_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 5;
    nvic.NVIC_IRQChannelSubPriority = 2;
    nvic.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&nvic);
    USART_Cmd(USART3, ENABLE);
}

void Lidar_Init(void)
{
    memset(&s_data, 0, sizeof(s_data));
    memset(s_cellAge, 0, sizeof(s_cellAge));
    s_read = 0;
    s_packetLength = 0;
    s_expectedSize = 0;
    s_lastScanMs = 0;
    s_data.motorPwm = LIDAR_DEFAULT_PWM;
    s_data.motorOn = 1;
    Lidar_UartInit();
    Lidar_MotorInit();
}

static uint8_t Lidar_IsArmMasked(uint16_t angle)
{
    return angle >= LIDAR_ARM_MASK_START_DEG && angle < LIDAR_ARM_MASK_END_DEG;
}

static uint8_t Lidar_IsPillarMasked(uint16_t angle)
{
    return angle >= LIDAR_PILLAR_MASK_START_DEG && angle < LIDAR_PILLAR_MASK_END_DEG;
}

static uint8_t Lidar_IsMasked(uint16_t angle)
{
    return Lidar_IsArmMasked(angle) || Lidar_IsPillarMasked(angle);
}

static void Lidar_AcceptPacket(uint32_t now)
{
    uint8_t ct = s_packet[2];
    uint8_t lsn = s_packet[3];
    uint16_t fsa = Lidar_ReadU16(&s_packet[4]);
    uint16_t lsa = Lidar_ReadU16(&s_packet[6]);
    uint16_t receivedCs = Lidar_ReadU16(&s_packet[8]);
    uint16_t calculatedCs = 0x55AA;
    uint16_t startAngle = (uint16_t)(fsa >> 1);
    uint16_t endAngle = (uint16_t)(lsa >> 1);
    uint16_t angleDiff;
    uint16_t i;

    calculatedCs ^= fsa;
    calculatedCs ^= lsa;
    calculatedCs ^= (uint16_t)(((uint16_t)lsn << 8) | ct);
    for (i = 0; i < lsn; i++)
        calculatedCs ^= Lidar_ReadU16(&s_packet[LIDAR_PACKET_HEADER_SIZE + i * 2u]);

    s_data.lastCt = ct;
    s_data.lastLsn = lsn;
    s_data.lastFsa = fsa;
    s_data.lastLsa = lsa;
    s_data.lastChecksum = receivedCs;
    s_data.lastCalculated = calculatedCs;
    if (receivedCs != calculatedCs)
    {
        s_data.lastPacketOk = 0;
        s_data.errors++;
        return;
    }

    s_data.lastPacketOk = 1;
    s_data.packets++;
    s_data.lastPacketMs = now;
    s_data.online = 1;

    if (ct & 0x01u)
    {
        uint32_t scanInterval = (uint32_t)(now - s_lastScanMs);
        uint8_t frequency10 = (uint8_t)(ct >> 1);
        if (frequency10)
            s_data.rpm = (uint16_t)frequency10 * 6u;
        else if (s_lastScanMs && scanInterval >= 20u && scanInterval <= 2000u)
            s_data.rpm = (uint16_t)(60000UL / scanInterval);
        s_lastScanMs = now;
        s_data.scans++;
        s_data.points = 0;
        for (i = 0; i < LIDAR_SECTORS; i++)
        {
            if (Lidar_IsMasked(i))
            {
                s_data.distanceMm[i] = 0;
                s_cellAge[i] = 0;
                continue;
            }
            if (s_cellAge[i] < 255u) s_cellAge[i]++;
            if (s_cellAge[i] >= LIDAR_FILTER_HOLD_SCANS) s_data.distanceMm[i] = 0;
        }
    }

    angleDiff = (uint16_t)(endAngle - startAngle);
    if (endAngle < startAngle) angleDiff = (uint16_t)(angleDiff + 360u * 64u);

    for (i = 0; i < lsn; i++)
    {
        uint16_t sample = Lidar_ReadU16(&s_packet[LIDAR_PACKET_HEADER_SIZE + i * 2u]);
        uint16_t distance = (uint16_t)(sample >> 2);
        int32_t angleQ6 = startAngle;
        float angle;
        uint16_t index;

        if (lsn > 1u)
            angleQ6 += (int32_t)((uint32_t)angleDiff * i / (lsn - 1u));
        angle = (float)angleQ6 / 64.0f;
        if (distance)
        {
            float correction = atanf(21.8f * (155.3f - (float)distance) /
                                     (155.3f * (float)distance)) * 57.2957795f;
            angle += correction;
        }
        while (angle < 0.0f) angle += 360.0f;
        while (angle >= 360.0f) angle -= 360.0f;
        index = (uint16_t)(angle + 0.5f);
        if (index >= LIDAR_SECTORS) index = 0;

        if (distance && !Lidar_IsMasked(index))
        {
            uint16_t previous = s_data.distanceMm[index];
            uint16_t difference = previous > distance ? (uint16_t)(previous - distance) :
                                                       (uint16_t)(distance - previous);
            if (previous && difference < LIDAR_FILTER_JUMP_MM)
                distance = (uint16_t)(((uint32_t)previous * 3u + distance + 2u) / 4u);
            s_data.distanceMm[index] = distance;
            s_cellAge[index] = 0;
            s_data.points++;
        }
        s_data.nodes++;
    }
}

static void Lidar_Byte(uint8_t value, uint32_t now)
{
    s_data.rxBytes++;
    s_data.lastRxMs = now;
    s_data.lastRx[s_data.lastRxIndex] = value;
    s_data.lastRxIndex = (uint8_t)((s_data.lastRxIndex + 1u) & 0x07u);

    if (s_packetLength == 0)
    {
        if (value == 0xAA)
        {
            s_packet[0] = value;
            s_packetLength = 1;
        }
        return;
    }
    if (s_packetLength == 1 && value != 0x55)
    {
        s_packetLength = 0;
        if (value == 0xAA)
        {
            s_packet[0] = value;
            s_packetLength = 1;
        }
        return;
    }

    s_packet[s_packetLength++] = value;
    if (s_packetLength == 4)
    {
        if (s_packet[3] == 0)
        {
            s_data.lastPacketOk = 0;
            s_data.errors++;
            s_packetLength = 0;
            return;
        }
        s_expectedSize = (uint16_t)(LIDAR_PACKET_HEADER_SIZE + 2u * s_packet[3]);
    }
    if (s_expectedSize && s_packetLength == s_expectedSize)
    {
        Lidar_AcceptPacket(now);
        s_packetLength = 0;
        s_expectedSize = 0;
    }
}

void Lidar_Process(uint32_t now)
{
    uint16_t write;
    uint16_t guard;

    write = (uint16_t)(LIDAR_DMA_SIZE - DMA_GetCurrDataCounter(DMA1_Stream1));
    if (write >= LIDAR_DMA_SIZE) write = 0;
    guard = 0;
    while (s_read != write)
    {
        Lidar_Byte(s_dma[s_read], now);
        s_read = (s_read + 1) % LIDAR_DMA_SIZE;
        if (++guard >= LIDAR_DMA_SIZE) break;
    }
    if (s_data.online && (uint32_t)(now - s_data.lastPacketMs) > LIDAR_ONLINE_TIMEOUT_MS)
    {
        s_data.online = 0;
        s_data.rpm = 0;
        s_data.points = 0;
        memset(s_data.distanceMm, 0, sizeof(s_data.distanceMm));
        memset(s_cellAge, 0, sizeof(s_cellAge));
    }
}

Lidar_DataTypeDef *Lidar_GetData(void)
{
    return &s_data;
}

uint16_t Lidar_GetMinDistance(uint16_t center, uint16_t halfWidth)
{
    int i;
    uint16_t min = 0;

    for (i = (int)center - halfWidth; i <= (int)center + halfWidth; i++)
    {
        uint16_t d = s_data.distanceMm[(i + LIDAR_SECTORS) % LIDAR_SECTORS];
        if (d && (min == 0 || d < min)) min = d;
    }
    return min;
}

void Lidar_SetMotorEnabled(uint8_t enabled)
{
    s_data.motorOn = enabled ? 1 : 0;
    if (!s_data.motorOn)
    {
        s_data.online = 0;
        s_data.rpm = 0;
        s_data.points = 0;
        memset(s_data.distanceMm, 0, sizeof(s_data.distanceMm));
        memset(s_cellAge, 0, sizeof(s_cellAge));
    }
    Lidar_MotorApply();
}

void Lidar_SetMotorPwm(uint16_t perMille)
{
    if (perMille > 1000) perMille = 1000;
    s_data.motorPwm = perMille;
    Lidar_MotorApply();
}

void Lidar_AdjustMotorPwm(int16_t delta)
{
    int32_t value = (int32_t)s_data.motorPwm + delta;
    if (value < 0) value = 0;
    if (value > 1000) value = 1000;
    Lidar_SetMotorPwm((uint16_t)value);
}

void USART3_IRQHandler(void)
{
    if (USART_GetITStatus(USART3, USART_IT_IDLE) != RESET)
        USART_ReceiveData(USART3);
}
