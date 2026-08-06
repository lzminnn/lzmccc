#ifndef __BSP_DEBUG_LINK_H
#define __BSP_DEBUG_LINK_H

#include "stm32h7xx.h"

/* Dedicated USB-TTL mapping: USART6, PC6 TX / PC7 RX. */
#define DEBUG_LINK_USART                 USART6
#define DEBUG_LINK_USART_CLK_ENABLE()    __HAL_RCC_USART6_CLK_ENABLE()
#define DEBUG_LINK_GPIO_PORT             GPIOC
#define DEBUG_LINK_GPIO_CLK_ENABLE()     __HAL_RCC_GPIOC_CLK_ENABLE()
#define DEBUG_LINK_TX_PIN                GPIO_PIN_6
#define DEBUG_LINK_RX_PIN                GPIO_PIN_7
#define DEBUG_LINK_GPIO_AF               GPIO_AF7_USART6
#define DEBUG_LINK_BAUDRATE              115200U

typedef enum
{
    DEBUG_LINK_CMD_NONE = 0,
    DEBUG_LINK_CMD_STOP,
    DEBUG_LINK_CMD_PID1,
    DEBUG_LINK_CMD_PID2,
    DEBUG_LINK_CMD_TARGET,
    DEBUG_LINK_CMD_KP,
    DEBUG_LINK_CMD_KI,
    DEBUG_LINK_CMD_PT
} DebugLinkCommandType;

typedef struct
{
    DebugLinkCommandType type;
    float value;
} DebugLinkCommand;

void DebugLink_Init(void);
void DebugLink_Process(void);
void DebugLink_RequestTelemetry(void);

#endif
