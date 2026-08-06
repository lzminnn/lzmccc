/**
  ******************************************************************************
  * @file    main.c
  * @author  fire
  * @version V1.0
  * @date    2015-xx-xx
  * @brief   RTC驱动
  ******************************************************************************
  * @attention
  *
  * 实验平台:野火 STM32H743 开发板 
  * 论坛    :http://www.firebbs.cn
  * 淘宝    :http://firestm32.taobao.com
  *
  ******************************************************************************
  */
  
#include "stm32h7xx.h"
#include "./rtc/bsp_rtc.h"
#include "./usart/bsp_debug_usart.h"
#include "stm32h7xx_hal_pwr.h"

RTC_HandleTypeDef Rtc_Handle;

/**
 * @brief  重构：仅初始化RTC时间（移除死循环，非阻塞）
 * @note   仅在首次初始化时设置默认时间
 */
void RTC_TimeAndDate_Init(void)
  {
    RTC_DateTypeDef  RTC_DateStructure;
    RTC_TimeTypeDef  RTC_TimeStructure;
	
	  // 允许访问备份域
    HAL_PWR_EnableBkUpAccess();

        // 初始化默认时间：2024-01-01 周一 00:00:00
        RTC_TimeStructure.TimeFormat = RTC_HOURFORMAT12_AM; // 24小时制兼容
        RTC_TimeStructure.Hours = 0;        
        RTC_TimeStructure.Minutes = 0;      
        RTC_TimeStructure.Seconds = 0;    
        RTC_TimeStructure.DayLightSaving = RTC_DAYLIGHTSAVING_NONE;
        RTC_TimeStructure.StoreOperation = RTC_STOREOPERATION_RESET;
        HAL_RTC_SetTime(&Rtc_Handle, &RTC_TimeStructure, RTC_FORMAT_BIN);

        // 初始化日期
        RTC_DateStructure.WeekDay = 1;       
        RTC_DateStructure.Date = 1;         
        RTC_DateStructure.Month = 1;         
        RTC_DateStructure.Year = 26;        // 对应2024年
        HAL_RTC_SetDate(&Rtc_Handle, &RTC_DateStructure, RTC_FORMAT_BIN);
        
        // 写入备份寄存器，标记已初始化
        HAL_RTCEx_BKUPWrite(&Rtc_Handle, RTC_BKP_DRX, RTC_BKP_DATA);
        
   }

/**
 * @brief  新增：获取当前时间（填充到自定义结构体）
 */
void RTC_GetCurrentTime(RTC_CurrentTimeTypeDef *time)
{
    RTC_TimeTypeDef RTC_TimeStructure;
    RTC_DateTypeDef RTC_DateStructure;

    // 必须先读时间，再读日期（HAL库要求）
    HAL_RTC_GetTime(&Rtc_Handle, &RTC_TimeStructure, RTC_FORMAT_BIN);
    HAL_RTC_GetDate(&Rtc_Handle, &RTC_DateStructure, RTC_FORMAT_BIN);

    // 填充自定义时间结构体
    time->hour = RTC_TimeStructure.Hours;
    time->minute = RTC_TimeStructure.Minutes;
    time->second = RTC_TimeStructure.Seconds;
    time->week = RTC_DateStructure.WeekDay;
    time->day = RTC_DateStructure.Date;
    time->month = RTC_DateStructure.Month;
    time->year = RTC_DateStructure.Year;
}

/**
 * @brief  新增：获取时间戳（秒级，从2024-01-01 00:00:00开始计时）
 * @retval 秒级时间戳（对接日志的log_time_ms）
 */
uint32_t RTC_GetTimestamp(void)
{
    RTC_CurrentTimeTypeDef curr_time;
    RTC_GetCurrentTime(&curr_time);

    // 简化版时间戳：按天/小时/分钟/秒累加（如需精准可扩展闰年/月份天数）
    uint32_t day_sec = (curr_time.day - 1) * 86400;  // 日（秒）
    uint32_t hour_sec = curr_time.hour * 3600;       // 时（秒）
    uint32_t min_sec = curr_time.minute * 60;        // 分（秒）
    uint32_t sec = curr_time.second;                 // 秒

    return day_sec + hour_sec + min_sec + sec;
}
	
	
	
/**
  * @brief  RTC配置：选择RTC时钟源，设置RTC_CLK的分频系数
  * @param  无
  * @retval 无
  */
void RTC_CLK_Config(void)
{  
	RCC_OscInitTypeDef        RCC_OscInitStruct;
	RCC_PeriphCLKInitTypeDef  PeriphClkInitStruct;

	// 配置RTC外设
	Rtc_Handle.Instance = RTC;

	/*使能 PWR 时钟*/
	__HAL_RCC_RTC_ENABLE();
	/* PWR_CR:DBF置1，使能RTC、RTC备份寄存器和备份SRAM的访问 */
	HAL_PWR_EnableBkUpAccess();

	#if defined (RTC_CLOCK_SOURCE_LSI) 
	/* 使用LSI作为RTC时钟源会有误差 
	 * 默认选择LSE作为RTC的时钟源
	 */
	/* 初始化LSI */ 
	RCC_OscInitStruct.OscillatorType =  RCC_OSCILLATORTYPE_LSI;
	RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
	RCC_OscInitStruct.LSIState = RCC_LSI_ON;
	RCC_OscInitStruct.LSEState = RCC_LSE_OFF;
	HAL_RCC_OscConfig(&RCC_OscInitStruct);
	/* 选择LSI做为RTC的时钟源 */
	PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_RTC;
	PeriphClkInitStruct.RTCClockSelection = RCC_RTCCLKSOURCE_LSI;
	HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct);

	#elif defined (RTC_CLOCK_SOURCE_LSE)
	/* 初始化LSE */ 
	RCC_OscInitStruct.OscillatorType =  RCC_OSCILLATORTYPE_LSE;
	RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
	RCC_OscInitStruct.LSEState = RCC_LSE_ON;
	RCC_OscInitStruct.LSIState = RCC_LSI_OFF;
	HAL_RCC_OscConfig(&RCC_OscInitStruct);
	/* 选择LSE做为RTC的时钟源 */
	PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_RTC;
	PeriphClkInitStruct.RTCClockSelection = RCC_RTCCLKSOURCE_LSE;
	HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct);

	/* Configures the External Low Speed oscillator (LSE) drive capability */
	__HAL_RCC_LSEDRIVE_CONFIG(RCC_LSEDRIVE_HIGH);  

	#endif /* RTC_CLOCK_SOURCE_LSI */

	/* 使能RTC时钟 */
	__HAL_RCC_RTC_ENABLE(); 

	/* 等待 RTC APB 寄存器同步 */
	HAL_RTC_WaitForSynchro(&Rtc_Handle);

	/*=====================初始化同步/异步预分频器的值======================*/
	/* 驱动日历的时钟ck_spare = LSE/[(255+1)*(127+1)] = 1HZ */

	/* 设置异步预分频器的值 */
	Rtc_Handle.Init.AsynchPrediv = ASYNCHPREDIV;
	/* 设置同步预分频器的值 */
	Rtc_Handle.Init.SynchPrediv  = SYNCHPREDIV;	
	Rtc_Handle.Init.HourFormat   = RTC_HOURFORMAT_24; 
	/* 用RTC_InitStructure的内容初始化RTC寄存器 */
	if (HAL_RTC_Init(&Rtc_Handle) != HAL_OK)
	{
		printf("\n\r RTC 时钟初始化失败 \r\n");
	}	
}
/**********************************END OF FILE*************************************/

