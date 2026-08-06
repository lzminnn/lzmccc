#ifndef SCREEN_TEST_H
#define SCREEN_TEST_H

#include "stm32h7xx_hal.h"
#include <stdio.h>  // 包含 printf 所需的头文件

typedef enum {
    MODE_PID1 = 0,    // 爬升模式（使用climb_pull）
    MODE_PID2,        // 盘旋模式（使用hover_pull）
    MODE_DIRECT1,     // 快速收线模式（使用fast_torque）
    MODE_DIRECT2      // 慢速收线模式（使用slow_torque）
} WorkMode;

extern WorkMode control_mode;       // 当前控制模式

extern float climb_pull;       // 爬升显示框数据（PID目标值）
extern float hover_pull;       // 盘旋显示框数据（PID目标值）
extern int16_t fast_torque;    // 快速收线显示框数据（直接扭矩）
extern int16_t slow_torque;    // 慢速收线显示框数据（直接扭矩）
extern int16_t direct_torque_output;   // 直接发送的扭矩值


// 添加发送标志位（volatile确保中断和主程序可见性）
extern volatile uint8_t hmi_send_flag;  // 1=需要发送数据，0=无需发送

extern uint16_t hmi_divider;
extern volatile uint8_t hmi_slow_send_flag;
extern const uint16_t HMI_SEND_INTERVAL;
#define HMI_SEND_INTERVAL 5            // 分频系数（例如10表示：定时器中断10次才发送一次HMI数据）

extern uint8_t first_time_init;//首次初始化标志位（1=首次，0=非首次）
// 声明外部可调用的函数
void MainLoop_Run(void);



#endif 

