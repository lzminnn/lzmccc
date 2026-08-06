#ifndef __MAIN_H
#define __MAIN_H

#include "stm32h7xx_hal.h"
#include <stdint.h>

static void SystemClock_Config(void);



#define PULL_STEP 20          // 20的步进值
#define MAX_PULL 200          // 上限
#define MIN_PULL 0            // 下限

 //声明全局变量
extern float target_pull;    // 目标值
extern float actual_pull,actual_pull_std;    // 实际值
extern int16_t send_value;     // 油门输出值

extern float climb_pull;       // 爬升显示框数据（PID目标值）
extern float hover_pull;       // 盘旋显示框数据（PID目标值）
extern int16_t fast_torque;    // 快速收线显示框数据（直接扭矩）
extern int16_t slow_torque;    // 慢速收线显示框数据（直接扭矩）

extern uint8_t pid_step;  // 控制步骤：0=初始前馈,1=开始闭环
extern float date1[300];
extern int16_t date2[300];
extern float date3[300];
extern int16_t date4[300]; 

// 日志相关变量
extern uint8_t data_log_flag;       // 数据日志标志（定时器触发后置1）
extern uint32_t log_time_ms ;        // 日志时间戳（单位：ms，每50ms递增）
//typedef struct {
//    float adc_vol;
//    float target_pull;
//    float actual_pull;
//    int16_t send_value;
//	  int16_t direct_torque_output;
//} DebugInfo;

//// 声明调试结构体（在main.c中定义）
//extern DebugInfo debug_info;

// 控制模式枚举
//typedef enum {
//    MODE_PID = 0,    // PID控制模式（默认）
//    MODE_DIRECT      // 直接发送模式
//} WorkMode;

typedef enum {
    MODE_PID1 = 0,    // 爬升模式（使用climb_pull）
    MODE_PID2,        // 盘旋模式（使用hover_pull）
    MODE_DIRECT1,     // 快速收线模式（使用fast_torque）
    MODE_DIRECT2 ,     // 慢速收线模式（使用slow_torque）
	  MODE_STOP         // 停止模式（油门值置0）
} WorkMode;

extern WorkMode control_mode;       // 当前控制模式
extern int16_t direct_torque_output;   // 直接发送的扭矩值

// 添加发送标志位（volatile确保中断和主程序可见性）
extern volatile uint8_t hmi_send_flag;  // 1=需要发送数据，0=无需发送

extern uint16_t hmi_divider;
extern volatile uint8_t hmi_slow_send_flag;
extern const uint16_t HMI_SEND_INTERVAL;
#define HMI_SEND_INTERVAL 50            // 分频系数（例如10表示：定时器中断10次才发送一次HMI数据）

extern uint8_t first_time_init;//首次初始化标志位（1=首次，0=非首次）

#endif /* __MAIN_H */

