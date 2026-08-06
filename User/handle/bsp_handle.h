#ifndef __BSP_HANDLE_H
#define __BSP_HANDLE_H

#include "stm32h7xx.h"

// 手柄状态枚举
typedef enum {
    HANDLE_STATE_RELEASED = 0, // 未按下
    HANDLE_STATE_CLIMB,        // 爬升模式（input1）
    HANDLE_STATE_HOVER,        // 盘旋模式（input2）
    HANDLE_STATE_FAST,         // 快速收线（input3）
    HANDLE_STATE_SLOW,         // 慢速收线（input4）
    HANDLE_STATE_STOP          // 停止模式（input5）
} HandleState;

extern volatile HandleState pending_handle_state;

// 手柄引脚定义（可根据实际硬件修改）
#define HANDLE_INPUT1_GPIO_PORT GPIOC
#define HANDLE_INPUT1_PIN       GPIO_PIN_6
#define HANDLE_INPUT1_CLK_ENABLE() __HAL_RCC_GPIOC_CLK_ENABLE()

#define HANDLE_INPUT2_GPIO_PORT GPIOC
#define HANDLE_INPUT2_PIN       GPIO_PIN_1
#define HANDLE_INPUT2_CLK_ENABLE() __HAL_RCC_GPIOC_CLK_ENABLE()

#define HANDLE_INPUT3_GPIO_PORT GPIOC
#define HANDLE_INPUT3_PIN       GPIO_PIN_4
#define HANDLE_INPUT3_CLK_ENABLE() __HAL_RCC_GPIOC_CLK_ENABLE()

#define HANDLE_INPUT4_GPIO_PORT GPIOC
#define HANDLE_INPUT4_PIN       GPIO_PIN_5
#define HANDLE_INPUT4_CLK_ENABLE() __HAL_RCC_GPIOC_CLK_ENABLE()

#define HANDLE_INPUT5_GPIO_PORT GPIOB
#define HANDLE_INPUT5_PIN       GPIO_PIN_10
#define HANDLE_INPUT5_CLK_ENABLE() __HAL_RCC_GPIOB_CLK_ENABLE()

#define HANDLE_INPUT6_GPIO_PORT GPIOC
#define HANDLE_INPUT6_PIN       GPIO_PIN_7
#define HANDLE_INPUT6_CLK_ENABLE() __HAL_RCC_GPIOC_CLK_ENABLE()

// 外部函数声明
void Handle_Init(void);
void Handle_Scan(void);
HandleState Handle_GetState(void);

#endif


