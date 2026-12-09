#ifndef __LANYACON_H
#define __LANYACON_H

#include "stm32f4xx.h"

/*---------------------- 遥控协议(5字节帧) ------------------*/
/*
 * 帧格式: 0xA5 | X | Y | KEY | 0x5A
 * X轴(0~255): 0x00=左极限, 0xFF=右极限
 * Y轴(0~255): 0x00=上极限(前进), 0xFF=下极限(后退)
	*  Key: 0x00=released, 0x01=e-stop; special task 1 uses 0x04=route return
 *
 * IDLE收到有效帧且无急停时自动进入手动; 其他非手动/非避障模式不抢占;
 * 超过 LANYA_TIMEOUT_MS 没有新帧则自动停车(掉线保护)
 */
#define LANYA_FRAME_HEAD	0xA5
#define LANYA_FRAME_TAIL	0x5A
#define LANYA_CENTER		128		// 摇杆中值
#define LANYA_DEADZONE		15		// 摇杆死区(中值附近视为松开)
#define LANYA_SPEED_MAX		60		// 满摇杆对应的目标速度(脉冲/20ms)
#define LANYA_TIMEOUT_MS	500		// 掉线保护超时
#define LANYA_BTN_DEBOUNCE_MS 50	// 急停按键消抖: 原始状态稳定该时长才确认

typedef enum
{
	LANYA_RESULT_WAIT = 0,
	LANYA_RESULT_RUN,
	LANYA_RESULT_STOP,
	LANYA_RESULT_SPECIAL,
	LANYA_RESULT_MODE,
	LANYA_RESULT_ESTOP,
	LANYA_RESULT_FRAME_ERROR,
	LANYA_RESULT_TIMEOUT
} LanyaCon_Result_TypeDef;

/*---------------------- 遥控数据 ----------------------------*/
typedef struct
{
	uint8_t x;			// 摇杆X
	uint8_t y;			// 摇杆Y
	uint8_t button;		// Raw key code: 1=e-stop, 4=special task 1 route return
	uint8_t online;		// 1=遥控在线(最近500ms内有完整帧)
	uint32_t frames;		// 有效完整帧数
	uint32_t errors;		// 帧尾错误数
	uint8_t result;		// 最近一次执行结果
} LanyaCon_DataTypeDef;

/*---------------------- 函数声明 ----------------------------*/

uint8_t LanyaCon_Feed(uint8_t byte);			// 喂入蓝牙收到的1字节, 返回1=属于遥控帧(已消费)
LanyaCon_DataTypeDef *LanyaCon_GetData(void);	// 获取最新遥控数据
const char *LanyaCon_GetResultName(void);	// 最近一次执行结果名称
void LanyaCon_Task(uint32_t now);				// 主循环调用: 掉线检测, 超时自动停车

#endif /* __LANYACON_H */
