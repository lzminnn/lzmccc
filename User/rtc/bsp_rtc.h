#ifndef __RTC_H__
#define __RTC_H__

#include "stm32h7xx.h"

extern RTC_HandleTypeDef Rtc_Handle;
// 时钟源宏定义
#define RTC_CLOCK_SOURCE_LSE      
//#define RTC_CLOCK_SOURCE_LSI  

// 异步分频因子
#define ASYNCHPREDIV         0X7F
// 同步分频因子
#define SYNCHPREDIV          0XFF

/* 自定义时间结构体（用于获取时间） */
typedef struct {
    uint8_t hour;    // 0~23
    uint8_t minute;  // 0~59
    uint8_t second;  // 0~59
    uint8_t week;    // 1~7
    uint8_t day;     // 1~31
    uint8_t month;   // 1~12
    uint8_t year;    // 0~99（对应2000~2099）
} RTC_CurrentTimeTypeDef;

// 时间格式宏定义
#define RTC_Format_BINorBCD  RTC_FORMAT_BIN

// 备份域寄存器宏定义
#define RTC_BKP_DRX          RTC_BKP_DR0
// 写入到备份寄存器的数据宏定义
#define RTC_BKP_DATA         0X32F2

                                  
void RTC_CLK_Config(void);// RTC时钟初始化
void RTC_TimeAndDate_Init(void);// 重构：仅初始化时间，非死循环
uint32_t RTC_GetTimestamp(void);  // 获取时间戳（秒级，对接日志）
void RTC_GetCurrentTime(RTC_CurrentTimeTypeDef *time); // 获取当前时间

#endif // __RTC_H__

