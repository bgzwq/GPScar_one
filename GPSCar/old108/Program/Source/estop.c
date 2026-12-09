#include "estop.h"
#include "car.h"
#include "timer.h"
#include "delay.h"

extern float g_distFixed;	/* 前超声波距离(cm), 0=无效 */

#define ESTOP_PORT      GPIOE
#define ESTOP_PIN       GPIO_Pin_0
#define ESTOP_CLK       RCC_AHB1Periph_GPIOE
#define ESTOP_STBY_PORT GPIOG
#define ESTOP_STBY_PIN  GPIO_Pin_4
#define ESTOP_STBY_CLK  RCC_AHB1Periph_GPIOG

#define ESTOP_RETREAT_INHIBIT_MS  1500  /* 后退脱困时抑制GPIO重复触发 */

#define ESTOP_US_TRIG_CM          2.0f  /* 超声波距墙<=2cm 触发急停 */
#define ESTOP_US_HOLD_MS          1000  /* 触发后保持1秒再自动解除 */
#define ESTOP_US_INHIBIT_MS       2000  /* 解除后至少2秒内不再被超声波触发 */

static uint8_t s_active;
static uint8_t s_source;
static uint8_t s_lowCount;
static uint32_t s_count;
static uint8_t  s_stopped;		// 1=本次急停已经停过车(避免每5ms重复写TIM1比较寄存器)
static uint32_t s_inhibitUntil;	/* Estop_ForceClear 后的 GPIO 触发抑制截止时间 */
static uint8_t  s_usActive;		/* 1=当前急停是超声波触发的 */
static uint32_t s_usTrigMs;		/* 超声波急停触发时刻 */
static uint32_t s_usInhibitUntil;	/* 超声波触发抑制截止时间 */

void Estop_Init(void)
{
    GPIO_InitTypeDef gpio;
    RCC_AHB1PeriphClockCmd(ESTOP_CLK | ESTOP_STBY_CLK, ENABLE);
    gpio.GPIO_Mode = GPIO_Mode_IN;
    gpio.GPIO_PuPd = GPIO_PuPd_UP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_Pin = ESTOP_PIN;
    GPIO_Init(ESTOP_PORT, &gpio);
    gpio.GPIO_Mode = GPIO_Mode_OUT;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_Pin = ESTOP_STBY_PIN;
    GPIO_Init(ESTOP_STBY_PORT, &gpio);
    GPIO_ResetBits(ESTOP_STBY_PORT, ESTOP_STBY_PIN);
    Delay_ms(2);
    GPIO_SetBits(ESTOP_STBY_PORT, ESTOP_STBY_PIN);
}

void Estop_Request(uint8_t source)
{
    if (!s_active) s_count++;
	s_stopped = 1;
    s_active = 1;
    s_source |= source;
    Car_Stop();
    GPIO_ResetBits(ESTOP_STBY_PORT, ESTOP_STBY_PIN);
}

void Estop_ForceClear(void)
{
    /* K230 后退脱困专用: 保险报关可能还按着, 强制解除锁存
     * 并短时抑制 GPIO 重复触发, 让车能退出来 */
    s_active = 0;
    s_source = 0;
    s_stopped = 0;
    s_lowCount = 0;
    s_inhibitUntil = Get_Ms() + ESTOP_RETREAT_INHIBIT_MS;
    GPIO_SetBits(ESTOP_STBY_PORT, ESTOP_STBY_PIN);
}

uint8_t Estop_Reset(uint8_t source)
{
    (void)source;
    if (GPIO_ReadInputDataBit(ESTOP_PORT, ESTOP_PIN) == Bit_RESET) return 0;
    s_active = 0;
    s_source = 0;
	s_stopped = 0;
    s_lowCount = 0;
    GPIO_SetBits(ESTOP_STBY_PORT, ESTOP_STBY_PIN);
    return 1;
}

void Estop_Task(uint32_t now)
{
    if (GPIO_ReadInputDataBit(ESTOP_PORT, ESTOP_PIN) == Bit_RESET)
    {
        if ((int32_t)(now - s_inhibitUntil) < 0)
        {
            s_lowCount = 0;             /* 后退脱困窗口: 不重复触发 */
        }
        else
        {
            if (s_lowCount < 3) s_lowCount++;
            if (s_lowCount >= 3) Estop_Request(ESTOP_SRC_GPIO);
        }
    }
    else s_lowCount = 0;
    /* 超声波撞墙急停: <=2cm 锁存急停; 保持1s后自动解除, 之后2s内不再被超声波触发 */
    if (s_usActive)
    {
        if ((uint32_t)(now - s_usTrigMs) >= ESTOP_US_HOLD_MS)
        {
            s_usActive = 0;
            Estop_ForceClear();
            s_usInhibitUntil = now + ESTOP_US_INHIBIT_MS;
        }
    }
    else if (!s_active && (int32_t)(now - s_usInhibitUntil) >= 0 &&
             g_distFixed > 0.0f && g_distFixed <= ESTOP_US_TRIG_CM)
    {
        s_usActive = 1;
        s_usTrigMs = now;
        Estop_Request(ESTOP_SRC_ULTRA);
    }
	if (s_active)
	{
		if (!s_stopped)			/* 只停一次: 之后每5ms只保证 STBY 是低的 */
		{
			s_stopped = 1;
			Car_Stop();
		}
		GPIO_ResetBits(ESTOP_STBY_PORT, ESTOP_STBY_PIN);
	}
}

uint8_t Estop_IsActive(void) { return s_active; }
uint8_t Estop_GetSource(void) { return s_source; }
uint32_t Estop_GetCount(void) { return s_count; }
