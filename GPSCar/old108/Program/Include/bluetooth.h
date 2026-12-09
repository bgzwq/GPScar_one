#ifndef __BLUETOOTH_H
#define __BLUETOOTH_H

#include "stm32f4xx.h"

/*---------------------- ï¿½ï¿½ï¿½ï¿½/WiFiï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½Ãºï¿½ ------------------------*/
/*
 * USART2: TX=PD5, RX=PD6, ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½WiFiÄ£ï¿½é¹²ï¿½Ã´Ë´ï¿½ï¿½ï¿½
 * Ä¬ï¿½Ï²ï¿½ï¿½ï¿½ï¿½ï¿½ 115200, ï¿½ï¿½ï¿½ï¿½ï¿½Â·ï¿½ï¿½ï¿½ï¿½Þ¸ï¿½ï¿½ï¿½Æ¥ï¿½ï¿½Ä£ï¿½ï¿½
 */
#define BT_BaudRate			115200

#define BT_USART			USART2
#define BT_USART_CLK		RCC_APB1Periph_USART2
#define BT_IRQn				USART2_IRQn

#define BT_TX_PIN			GPIO_Pin_5
#define BT_TX_PORT			GPIOD
#define BT_TX_PinSource		GPIO_PinSource5
#define BT_RX_PIN			GPIO_Pin_6
#define BT_RX_PORT			GPIOD
#define BT_RX_PinSource		GPIO_PinSource6
#define BT_GPIO_CLK			RCC_AHB1Periph_GPIOD
#define BT_AF				GPIO_AF_USART2

#define BT_LINE_BUF_SIZE	64		// ï¿½ï¿½ï¿½ï¿½Ö¸ï¿½î»ºï¿½å³¤ï¿½ï¿½
#define BT_TRACE_SIZE       64      // Ô­Ê¼ÊÕ·¢¼àÊÓ»·ÐÎ»º³å

/* Ô­Ê¼×Ö½ÚÍ³¼ÆÓëÐ­ÒéÍ³¼Æ·Ö¿ª: ÈÎÒâ×Ö½Ú¶¼»á¼ÆÊý, ²»ÒªÇóÍêÕûÃüÁîÐÐ */
typedef struct
{
    uint32_t rxBytes;
    uint32_t txBytes;
    uint32_t rxDropped;
} BT_Status_TypeDef;

/*---------------------- ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ ----------------------------*/

void 	BT_Init(void);							// ï¿½ï¿½ï¿½ï¿½/WiFiï¿½ï¿½ï¿½Ú³ï¿½Ê¼ï¿½ï¿½
void 	BT_SendByte(uint8_t byte);				// ï¿½ï¿½ï¿½Íµï¿½ï¿½Ö½ï¿½
void 	BT_SendString(char *str);				// ï¿½ï¿½ï¿½ï¿½ï¿½Ö·ï¿½ï¿½ï¿½
void 	BT_SendData(uint8_t *data, uint16_t len);	// ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½Ý¿ï¿½
uint8_t BT_ReadLine(char *buf, uint8_t maxLen);	// ï¿½ï¿½È¡Ò»ï¿½ï¿½Ö¸ï¿½ï¿½, ï¿½ï¿½ï¿½ï¿½1ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½
uint8_t BT_ReadByte(uint8_t *byte);				// ï¿½ï¿½È¡ï¿½ï¿½ï¿½Ö½ï¿½, ï¿½ï¿½ï¿½ï¿½1ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½
BT_Status_TypeDef *BT_GetStatus(void);
/* °´Ê±¼äË³Ðò¸´ÖÆ×î½üÔ­Ê¼×Ö½Ú; tx=0¶ÁRX, tx=1¶ÁTX, ·µ»Ø¸´ÖÆÊýÁ¿ */
uint8_t BT_CopyTrace(uint8_t tx, uint8_t *out, uint8_t capacity);

#endif //__BLUETOOTH_H
