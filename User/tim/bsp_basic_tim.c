/**
  ******************************************************************************
  * @file    bsp_basic_tim.c
  * @author  STMicroelectronics
  * @version V1.0
  * @date    2015-xx-xx
  * @brief   基本定时器定时范例
  ******************************************************************************
  * @attention
  *
  * 实验平台:秉火  STM32 F429 开发板  
  * 论坛    :http://www.firebbs.cn
  * 淘宝    :https://fire-stm32.taobao.com
  *
  ******************************************************************************
  */
  
#include "./tim/bsp_basic_tim.h" 
#include "./can/bsp_can.h"
#include "./pid/bsp_pid.h"  
#include "main.h" 
#include "./screen/bsp_screen.h"
#include "./handle/bsp_handle.h"




TIM_HandleTypeDef TIM_Base;
extern __IO uint16_t ADC_ConvertedValue;
float feedforward_smooth = 0;  // 平滑后的前馈值
const float FEEDFORWARD_STEP = 20;  // 每次递增的步长
static float limit_rate(float current, float target, float max_step);  // 函数声明
//static int i=0;
int16_t pid_output = 0;
static uint8_t tension_fault_latched = 0;

//手柄
volatile uint8_t handle_mode_changed = 0;
volatile HandleState pending_handle_state = HANDLE_STATE_RELEASED;
//新增全局变量：记录上一次发送的油门值
int16_t last_sent_throttle = 0;

static float Pull_Filter_Update(float raw_value);
static float Median3(float a, float b, float c);



 /**
  * @brief  基本定时器 TIMx,x[6,7]中断优先级配置
  * @param  无
  * @retval 无
  */
static void TIMx_NVIC_Configuration(void)
{
    HAL_NVIC_SetPriority(BASIC_TIM_IRQn, 0, 1);
    HAL_NVIC_EnableIRQ(BASIC_TIM_IRQn);
}
/*
 * 注意：TIM_TimeBaseInitTypeDef结构体里面有5个成员，TIM6和TIM7的寄存器里面只有
 * TIM_Prescaler和TIM_Period，所以使用TIM6和TIM7的时候只需初始化这两个成员即可，
 * 另外三个成员是通用定时器和高级定时器才有.
 *-----------------------------------------------------------------------------
 * TIM_Prescaler         都有
 * TIM_CounterMode			 TIMx,x[6,7]没有，其他都有（基本定时器）
 * TIM_Period            都有
 * TIM_ClockDivision     TIMx,x[6,7]没有，其他都有(基本定时器)
 * TIM_RepetitionCounter TIMx,x[1,8]才有(高级定时器)
 *-----------------------------------------------------------------------------
 */
static void TIMx_Configuration(void)
{
    BASIC_TIM_CLK_ENABLE();
     
    TIM_Base.Instance = BASIC_TIM;
    /* 累计 TIM_Period个后产生一个更新或者中断*/		
    //当定时器从0计数到10000-1，即为10000次，为一个定时周期
    //TIM_Base.Init.Period = 10000 - 1;
	
    //定时器时钟源TIMxCLK = 2 * PCLK1  
    //				PCLK1 = HCLK / 4 
    //				=> TIMxCLK=HCLK/2=SystemCoreClock/2=240MHz
    // 设定定时器频率为=TIMxCLK/(TIM_Prescaler+1)=10000Hz
   // TIM_Base.Init.Prescaler =  240000 - 1;
	
	 /* 系统时钟240MHz，定时器时钟=120MHz（APB1外设）*2 */
    // 预分频：120000000Hz / 2400 = 50000Hz (PSC+1)
	
//	//      1 0ms =【240MHz/（11999+1）】*（199＋1）
//    TIM_Base.Init.Prescaler = 11999; 
//    TIM_Base.Init.Period = 199; 
	
	  //20
	  TIM_Base.Init.Prescaler = 23999; 
    TIM_Base.Init.Period = 199; 
//		//40
//	  TIM_Base.Init.Prescaler = 23999; 
//    TIM_Base.Init.Period = 399; 
//	  //60
//	  TIM_Base.Init.Prescaler = 23999; 
//    TIM_Base.Init.Period = 599; 
//		//80
//	  TIM_Base.Init.Prescaler = 23999; 
//    TIM_Base.Init.Period = 799; 
//		//100
//	  TIM_Base.Init.Prescaler = 23999; 
//    TIM_Base.Init.Period = 999; 
	

    // 初始化定时器TIM
    HAL_TIM_Base_Init(&TIM_Base);
    // 开启定时器更新中断
    HAL_TIM_Base_Start_IT(&TIM_Base);
}

/**
  * @brief  初始化基本定时器定时，100ms产生一次中断
  * @param  无
  * @retval 无
  */
void TIM_Basic_Init(void)
{
    TIMx_Configuration();
  
    TIMx_NVIC_Configuration();
}

/**
  * @brief  限制值的变化率（防止单次变化过大）
  * @param  current: 当前值
  * @param  target: 目标值
  * @param  max_step: 最大允许变化步长
  * @return 平滑后的值
  */
static float limit_rate(float current, float target, float max_step)
{
    if (target > current + max_step) {
        return current + max_step;  // 不超过最大增幅
    } 
		if (target < current - max_step) {
        return current - max_step;  // 不超过最大降幅
    }
    return target;  // 在允许范围内直接返回目标值
}


/* =====【新增2：三点中值计算】===== */
static float Median3(float a, float b, float c)
{
    float temp;

    if (a > b)
    {
        temp = a;
        a = b;
        b = temp;
    }

    if (b > c)
    {
        temp = b;
        b = c;
        c = temp;
    }

    if (a > b)
    {
        temp = a;
        a = b;
        b = temp;
    }

    return b;
}

/* =====【新增3：中值滤波＋一阶低通】===== */
static float Pull_Filter_Update(float raw_value)
{
    static uint8_t initialized = 0;
    static float raw_last_1 = 0.0f;
    static float raw_last_2 = 0.0f;
    static float filtered_value = 0.0f;

    if (initialized == 0)
    {
        raw_last_1 = raw_value;
        raw_last_2 = raw_value;
        filtered_value = raw_value;
        initialized = 1;

        return filtered_value;
    }

    /*
     * 先用三点中值滤波删除孤立毛刺。
     */
    float median_value =
        Median3(raw_value,
                raw_last_1,
                raw_last_2);

    raw_last_2 = raw_last_1;
    raw_last_1 = raw_value;

    /*
     * 再做一阶低通滤波：
     * y(k)=y(k-1)+α[x(k)-y(k-1)]
     */
    filtered_value += 0.25f *(median_value - filtered_value);
    return filtered_value;
}



//// ================= 核心修改：转矩限幅平滑函数 =================
//static int16_t Constrain_Throttle_Change(int16_t target_throttle)
//{
//    // 1. 计算当前目标与上一次发送值的差值
//    int16_t delta = target_throttle - last_sent_throttle;
//    
//    // 2. 限制变化幅度：每20ms变化不超过 300
//    if (delta > 300) {
//        delta = 300; // 最大正向增加300
//    } else if (delta < -300) {
//        delta = -300; // 最大反向减小300
//    }
//    
//    // 3. 计算真正发送的数值
//    int16_t send_val = last_sent_throttle + delta;
//    
//    // 4. 更新“上一次发送值”为本次计算结果，留作下一次计算
//    last_sent_throttle = send_val;
//    
//    return send_val;
//}



/**
  * @brief  定时器更新中断回调函数
  * @param  htim : TIM句柄
  * @retval 无
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if(htim->Instance == TIM6)
		{
			
/*1. 读取ADC值前，无效化Cache（确保读到最新数据）*/
        SCB_InvalidateDCache_by_Addr((uint32_t*)&ADC_ConvertedValue, sizeof(ADC_ConvertedValue));
        //读取中断时刻最新的ADC采样值（DMA实时更新）
        uint16_t latest_adc = ADC_ConvertedValue;
        //转换为电压（中断中实时计算）
        float adc_vol = (float)(latest_adc * 3.3f / 65536.0f);
        //计算中断时刻的实际扭矩（同步值）
				float actual_pull_raw = (adc_vol - 0.01f) * (300.0f / 3.0f);
//				actual_pull = (actual_pull_std + actual_pull_raw )/2.0f;  
			  actual_pull = Pull_Filter_Update(actual_pull_raw);
			  actual_pull_std=actual_pull;
			
/*=====【修改:实际张力硬保护】=====实际张力达到40 N后锁定停止*/
        if (actual_pull_raw >= 100.0f)
          {
            tension_fault_latched = 1;
					}
         /* 目标值异常同样进入锁定停止 */
        if ((target_pull < 0.0f) ||(target_pull > 25.0f))
          {
             tension_fault_latched = 1; //故障
          }
			
			
///*2. 执行PID计算（基于中断中同步的actual_torque）*/
//        if(control_mode == MODE_PID1|| control_mode == MODE_PID2)
//       {
//				float target_feedforward = pid.Pt * target_pull;
//        if (pid_step == 0) {
//					//当实际值大于等于目标值时，才进入PID计算阶段
//					pid_output = target_feedforward;
//					if (actual_pull >= target_pull) {
//					pid_step = 1;
//					}	
//					
//        } else {
////					  float pid_calc = PID_realize(target_pull, actual_pull);
////            pid_output = limit_rate(pid_output, pid_calc, 200);  // 最大步长15（可调整）
//					pid_output = PID_realize(target_pull, actual_pull);
//        } 
//				
//         //限幅保护（与原逻辑保持一致）
////        if(pid_output > 150) pid_output = 150;  
////        if(pid_output < -200) pid_output = -200; 
//				 if (target_pull > 0) 
//					 {
//             float output_limit = target_pull * pid.output_limit_coeff;
//             if (pid_output > output_limit) pid_output = output_limit;
//            }
//         if (pid_output < 0.0f) pid_output = 0.0f; // 拉力输出不允许为负
//         send_value = (int16_t)pid_output;
//				// send_value = Constrain_Throttle_Change(pid_output);
//        }	
//			 
//			 else if(control_mode == MODE_DIRECT1 || control_mode == MODE_DIRECT2) // MODE_DIRECT
//         {
//            // 直接模式：不执行PID计算，使用直接扭矩值   重置PID状态（避免切换回PID时的累积误差）
//            pid_step = 0;
//            pid.sum_03e = 0.0f;
//					  pid.err = 0.0f;

//            // 限制直接扭矩范围（与PID输出一致）
//			  		if (target_pull > 0) 
//							{  
//                 float output_limit = target_pull * pid.output_limit_coeff;
//                 if (direct_torque_output > output_limit) direct_torque_output = output_limit;
//              }
//            if (direct_torque_output < 0.0f) direct_torque_output = 0.0f; // 拉力输出不允许为负
//           send_value = (int16_t)direct_torque_output;
//						//send_value = Constrain_Throttle_Change(direct_torque_output);
//           }
//				else if(control_mode == MODE_STOP)
//        {
//            send_value = 0;  // 强制确保油门值为0
//          }
        /*====================================================
 * =====【修改5：故障锁定，优先级最高】=====
 *===================================================*/
if (tension_fault_latched==1)
{
    /*
     * 故障时直接输出0，不经过缓慢下降。
     */
    control_mode = MODE_STOP;
    send_value = 0;
    pid_output = 0.0f;
    last_sent_throttle = 0;
    pid_step = 0;
    pid.sum_03e = 0.0f;
    pid.err = 0.0f;
    pid.prev_err = 0.0f;
    pid.Kd_term = 0.0f;
    pid.PID_term = 0.0f;
}
/* 2、PID张力模式*/
else if ((control_mode == MODE_PID1) ||(control_mode == MODE_PID2))
{
    /*
     * =====【修改5：PID从启动阶段立即参与控制】=====
     *
     * 不再等待 actual_pull >= target_pull。
     */
	  float pid_calc;
    if (pid_step == 0)
    {
        pid.sum_03e = 0.0f;
        pid.Kd_term = 0.0f;
        pid.PID_term = 0.0f;
        /*
         * 避免第一次计算出现微分冲击。
         */
        pid.prev_err = target_pull - actual_pull;
        pid_step = 1;
    }
    pid_calc  = PID_realize(target_pull,actual_pull);

    /*
     * =====【修改5：固定输出硬上限】=====
     */
    if (pid_calc  > 300.0f)
    {
        pid_calc  = 300.0f;
    }

    if (pid_calc  < 0.0f)
    {
        pid_calc  = 0.0f;
    }

    /*
     * =====【修改5：每20 ms限制输出变化量】=====
     */
    pid_calc = limit_rate((float)last_sent_throttle, pid_calc, 10.0f);
		pid_output =(int16_t)pid_calc;
    send_value = pid_output;
    last_sent_throttle = send_value;
}


/*====================================================
 * 直接转矩模式
 *===================================================*/
else if ((control_mode == MODE_DIRECT1) || (control_mode == MODE_DIRECT2))
{
    float direct_command =(float)direct_torque_output;

    pid_step = 0;
    pid.sum_03e = 0.0f;
    pid.err = 0.0f;
    pid.prev_err = 0.0f;
    pid.Kd_term = 0.0f;
    pid.PID_term = 0.0f;

    /*
     * =====【修改5：直接模式也使用固定硬上限】=====
     *
     * 不再使用target_pull进行直接模式限幅，
     * 因为直接模式下target_pull可能是旧值。
     */
    if (direct_command > 150.0f)
    {
        direct_command = 150.0f;
    }

    if (direct_command < 0.0f)
    {
        direct_command = 0.0f;
    }

    direct_command =limit_rate((float)last_sent_throttle,direct_command, 10.0f);
    send_value =(int16_t)direct_command;
    last_sent_throttle =send_value;
}


/*====================================================
 * 停止模式
 *===================================================*/
else
{
    /*
     * =====【修改5：停止时立即输出0】=====
     *
     * 急停不经过输出变化率限制。
     */
    send_value = 0;
    pid_output = 0.0f;
    last_sent_throttle = 0;

    pid_step = 0;
    pid.sum_03e = 0.0f;
    pid.err = 0.0f;
    pid.prev_err = 0.0f;
    pid.Kd_term = 0.0f;
    pid.PID_term = 0.0f;
}
/*====================================================
 *以上 修改5
 *===================================================*/

	
/*3. 发送CAN数据（严格对应本次中断的计算结果）*/
        CAN_Send_TorqueControl_Ext(0, send_value, 1);
				
/*4. 扫描手柄状态（快速操作）*/
        Handle_Scan();
				
/*5. 仅设置发送标志，不直接发送数据 */
        hmi_divider++;                  // 每次定时器中断，计数器+1
        if (hmi_divider >= HMI_SEND_INTERVAL)
        {
            hmi_slow_send_flag = 1;      // 达到分频值，设置慢发送标志
            hmi_divider = 0;             // 重置计数器
        }
				if(hmi_divider%10 == 0)
				{
				data_log_flag=1;
				}
//				// 每20ms触发一次日志标志（假设定时器周期是20ms）
//       data_log_flag = 1;
       log_time_ms += 20;  // 时间戳累加（单位：20ms）
				
		 	 
//				date4[i]=i;
//				date1[i]=actual_pull;
//				date2[i]=send_value;
//				date3[i]=pid.err;
//				
//				if(i==299)
//				{
//				printf("actual_pull:");
//				for(int j=0;j<300;j++)
//				printf("%.2f,",date1[j]);
//				printf("\r\n ");
//				printf("send_value:");
//				for(int j=0;j<300;j++)
//				printf("%d,",date2[j]);
//				printf("\r\n ");
//				printf("err:");
//				for(int j=0;j<300;j++)
//				printf("%.3f,",date3[j]);
//				printf("\r\n ");						
//				printf("time:");
//				for(int j=0;j<300;j++)
//				printf("%d,",date4[j]);
//				printf("\r\n ");					
//				}
//					
//				i++;
//				if(i>=300) i=0;

				
				
//			  printf("date1: %.2f \n ,date2: %d \n ,date4: %d \n ",
//               date1[i], date2[i], date4[i]);
        
        // 打印中断中关键数据（验证同步性）
//        printf("Sync ADC: %d\r\n Voltage: %.3fV\r\n Target Torque: %.1fkg\r\n Actual Torque: %.1fkg\r\n PID Output: %.1fNm\r\n",
//               latest_adc, adc_vol, target_torque,actual_torque, pid_output);
//        printf("====================================\r\n");
			
//				printf("%.3f, %.1f, %.1f, %.1f,%.2f, %.2f, %.2f, %.2f, %.2f, %.2f, %.2f\r\n", 
//				       adc_vol, 
//				       target_pull,
//				       actual_pull,
//				       pid_output,
//				       pid.err,      
//               pid.PT_term,            // 前馈项
//               pid.KP_term,            // 比例项
//               pid.Ki_term,            // 积分项
//               pid.sum_03e,            // 积分累积
//               pid.integral_term,      // 积分项计算值
//               pid.PI_term             // PI项（限幅后）
//				);

          // 7. 更新调试结构体（仅赋值，不打印）
//        debug_info.adc_vol = adc_vol;
//        debug_info.target_pull = target_pull;
//        debug_info.actual_pull = actual_pull;
//        debug_info.send_value = send_value;
//        pid.err = pid.err;
//        pid.PT_term = pid.PT_term;
//        pid.KP_term = pid.KP_term;
//				pid.Ki_term = pid.Ki_term;
//        pid.sum_03e = pid.sum_03e;
//        pid.integral_term = pid.integral_term;
//        pid.PI_term = pid.PI_term;
//				debug_info.direct_torque_output = direct_torque_output; //直接扭矩值

    }
		
		
}


/*********************************************END OF FILE**********************/

