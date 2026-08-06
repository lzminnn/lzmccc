/**
  ******************************************************************
  * @file    main.c
  * @author  fire
  * @version V1.0
  * @date    2018-xx-xx
  * @brief   USART—USART1接发例程
  ******************************************************************
  * @attention
  *
  * 实验平台:野火 STM32H743开发板
  * 论坛    :http://www.firebbs.cn
  * 淘宝    :http://firestm32.taobao.com
  *
  ******************************************************************
  */
#include "stm32h7xx.h"
#include "main.h"
#include "./usart/bsp_debug_usart.h"
#include "./adc/bsp_adc.h"
#include "./delay/core_delay.h"
#include "./can/bsp_can.h"
#include "./key/bsp_key.h"
#include "./led/bsp_led.h"
#include "./tim/bsp_basic_tim.h"
#include "./pid/bsp_pid.h"
#include "systick/bsp_SysTick.h"
#include <string.h>  // 提供 strlen 函数声明
#include "./screen/bsp_screen.h"
#include "./sd_card/bsp_sdio_sd.h"
#include "./mpu/bsp_mpu.h"
#include "./handle/bsp_handle.h"
#include "./control/bsp_control.h"
#include "./scheduler/bsp_periodic_work.h"
#include "./debug_link/bsp_debug_link.h"
/* FatFs includes component */
#include "ff.h"
#include "ff_gen_drv.h"
#include "sd_diskio.h"


float target_pull = 0.0f;    // 目标转矩
float actual_pull = 0.0f;    // 实际转矩
int16_t send_value = 0;     // 油门输出值

//初始化
float climb_pull = 10.0f;       // 爬升初始值
float hover_pull = 5.0f;       // 盘旋初始值
int16_t fast_torque = 50;       // 快速收线初始值
int16_t slow_torque = 20;       // 慢速收线初始值

//PID工作
uint8_t pid_step = 0;        // 全局变量定义
extern _pid pid;             //声明，引用


//WorkMode control_mode = MODE_PID1;       // 默认PID模式
WorkMode control_mode = MODE_STOP;//修改：默认停止模式
int16_t direct_torque_output = 0;       // 初始直接输出值

volatile uint8_t Rxflag=0;
uint8_t ucTemp;

//定时器分频计数
uint16_t hmi_divider = 0;               // 分频计数器（记录定时器中断次数）
volatile uint8_t hmi_slow_send_flag = 0;
float rounded_err;
uint8_t first_time_init = 1; // 初始化为1，表示首次设置
float actual_pull_std=0;

///* RTC相关变量 */
//RTC_HandleTypeDef hrtc;         // RTC句柄
//char log_filename[32] = {0};    // 存储动态生成的日志文件名（如"0:20240520123045.txt"）
//uint8_t file_created_flag = 0;  // 文件创建标志（0=未创建，1=已创建）

/**
  ******************************************************************************
  *                              定义变量
  ******************************************************************************
  */
char SDPath[4]; /* SD逻辑驱动器路径 */
static FATFS fs = {0};								/* FatFs文件系统对象 */
static FIL fnew = {0};								/* 文件对象 */
static FRESULT res_sd;                /* 文件操作结果 */
UINT fnum;            			  /* 文件成功读写数量 */
BYTE ReadBuffer[1024]={0};        /* 读缓冲区 */
BYTE WriteBuffer[] =              /* 写缓冲区*/
"欢迎使用野火STM32 H743开发板 今天是个好日子，新建文件系统测试文件\r\n";

extern FATFS flash_fs;
extern Diskio_drvTypeDef  SD_Driver;

// 日志相关变量
uint8_t data_log_flag = 0;       // 数据日志标志（定时器触发后置1）
uint32_t log_time_ms = 0;        // 日志时间戳（单位：ms，每50ms递增）
char log_buffer[128] = {0};      // 日志数据缓冲区（格式化字符串用）

/**
 * @brief 根据状态切换工作模式（统一接口，支持手柄和串口屏）
 * @param state：手柄状态（HANDLE_STATE_xxx）
 */
void SetWorkModeByState(HandleState state)
	{
		WorkMode old_mode = control_mode;
		// 仅当状态不是“释放”时才更新模式（确保无指令时不触发）
    if (state == HANDLE_STATE_RELEASED)

			 {
        return;
       }

    switch(state) {
        case HANDLE_STATE_CLIMB:
            control_mode = MODE_PID1;
            target_pull = climb_pull;
            LED_RED;
            break;
        case HANDLE_STATE_HOVER:
            control_mode = MODE_PID2;
            target_pull = hover_pull;
            LED_YELLOW;
            break;
        case HANDLE_STATE_FAST:
            control_mode = MODE_DIRECT1;
            direct_torque_output = fast_torque;
            LED_RED;
            break;
        case HANDLE_STATE_SLOW:
            control_mode = MODE_DIRECT2;
            direct_torque_output = slow_torque;
            LED_YELLOW;
            break;
        case HANDLE_STATE_STOP:
           // NVIC_SystemReset(); // 停止对应系统复位
				    control_mode = MODE_STOP;

            /* =====【修改2：停止时同时清除控制目标】===== */
            target_pull = 0.0f;
            direct_torque_output = 0;

				    LED_BLUE;                 // 停止模式指示灯（蓝色）
            break;
        case HANDLE_STATE_RELEASED:
            // 释放状态不切换模式（保持当前模式）
            break;
        default:
            break;
	}


	 /*
     * =====【修改：PID1和PID2之间切换时保留积分】=====
     *
     * 这样进行5→20→10 N切换时，
     * 输出不会突然掉回启动阶段。
     */
    if (((old_mode == MODE_PID1) || (old_mode == MODE_PID2)) &&((control_mode == MODE_PID1) || (control_mode == MODE_PID2)))
    {
        /*
         * 保留sum_03e，仅消除目标跳变产生的微分冲击。
         */
        pid.prev_err = target_pull - actual_pull;
        pid.Kd_term = 0.0f;
        pid_step = 1;
    }
    else
    {
        /*
         * PID和直接模式、停止模式之间切换时，
         * 才完整清除PID状态。
         */
        pid_step = 0;
        pid.sum_03e = 0.0f;
        pid.err = 0.0f;
        pid.prev_err = 0.0f;
        pid.Kd_term = 0.0f;
        pid.PID_term = 0.0f;

		  	pid.PT_term = 0.0f;
        pid.KP_term = 0.0f;
        pid.Ki_term = 0.0f;
        pid.integral_term = 0.0f;
        pid.PI_term = 0.0f;
    }



//    // 重置PID状态（通用逻辑）
//    pid_step = 0;
//    pid.sum_03e = 0.0f;
//	//修改3
//	  pid.err = 0.0f;
//    pid.prev_err = 0.0f;
//	  pid.Kd_term = 0.0f;
//    pid.PID_term = 0.0f;
    switch (state) {
        case HANDLE_STATE_CLIMB: Control_RequestProfile(MODE_PID1, climb_pull); break;
        case HANDLE_STATE_HOVER: Control_RequestProfile(MODE_PID2, hover_pull); break;
        case HANDLE_STATE_FAST:
        case HANDLE_STATE_SLOW:
        case HANDLE_STATE_STOP: Control_RequestStop(); break;
        default: break;
    }
    return;

  }

/**
  * @brief  主函数
  * @param  无
  * @retval 无
  */
int main(void)
{
	/* 系统时钟初始化成480MHz */
	SystemClock_Config();

	/* 配置 MPU*/
   Board_MPU_Config(0, MPU_Normal_WT, 0x30000000, MPU_128KB);
   Board_MPU_Config(1, MPU_Normal_WT, 0x24000000, MPU_512KB);

   SCB_EnableICache();    // 使能指令 Cache
   SCB_EnableDCache();    // 使能数据 Cache
	/* LED 端口初始化 */
	LED_GPIO_Config();
  LED_BLUE;
	/* 初始化时间戳 */
  HAL_InitTick(0);

	/* 配置串口1为：115200 8-N-1 */
	DEBUG_USART_Config();

	/* 系统定时器初始化 */
	SysTick_Init();

	/* 初始化独立按键 */
	Key_GPIO_Config();

  /* 1ADC初始化子程序 */
	ADC_Init();
	printf("ADC Initialized\r\n");

	 /* 2CAN初始化子程序 */
	CAN_Config();
	printf("\r\n CAN Initialized \r\n");

	 /* 4PID初始化子程序 */
	PID_param_init();
  Control_Init();
  PeriodicWork_Init();
  DebugLink_Init();
  printf("\r\n PID Initialized \r\n");

	 /* 5初始化帧解析器子程序 */
  BSP_UartParse_Init();

	/* 6添加手柄初始化 */
  Handle_Init();

 /* 3TIM初始化子程序 */
  TIM_Basic_Init();
  printf("\r\n TIM Initialized \r\n");

  //链接驱动器，创建盘符
    FATFS_LinkDriver(&SD_Driver, SDPath);
    //在外部SD卡挂载文件系统，文件系统挂载时会对SD卡初始化
    res_sd = f_mount(&fs,"0:",1);

    /*----------------------- 格式化测试 ---------------------------*/
    /* 如果没有文件系统就格式化创建创建文件系统 */
    if(res_sd == FR_NO_FILESYSTEM)
    {
      printf("》SD卡还没有文件系统，即将进行格式化...\r\n");
      /* 格式化 */
      res_sd=f_mkfs("0:",0,0);

      if(res_sd == FR_OK)
      {
        printf("》SD卡已成功格式化文件系统。\r\n");
        /* 格式化后，先取消挂载 */
        res_sd = f_mount(NULL,"0:",1);
        /* 重新挂载	*/
        res_sd = f_mount(&fs,"0:",1);
      }
      else
      {
        LED_RED;
        printf("《《格式化失败。》》\r\n");
        while(1);
      }
    }
    else if(res_sd!=FR_OK)
    {
      printf("！！SD卡挂载文件系统失败。(%d)\r\n",res_sd);
      printf("！！可能原因：SD卡初始化不成功。\r\n");
      while(1);
    }
    else
    {
      printf("》文件系统挂载成功，可以进行读写测试\r\n");
    }

//    /*----------------------- 文件系统测试：写测试 -----------------------------*/
//    /* 打开文件，如果文件不存在则创建它 */
//    printf("\r\n****** 即将进行文件写入测试... ******\r\n");
//    res_sd = f_open(&fnew, "0:FatFs读写测试文件.txt",FA_CREATE_ALWAYS | FA_WRITE );
//    if ( res_sd == FR_OK )
//    {
//      printf("》打开/创建FatFs读写测试文件.txt文件成功，向文件写入数据。\r\n");
//      /* 将指定存储区内容写入到文件内 */
//      res_sd=f_write(&fnew,WriteBuffer,sizeof(WriteBuffer),&fnum);
//      if(res_sd==FR_OK)
//      {
//        printf("》文件写入成功，写入字节数据：%d\n",fnum);
//        printf("》向文件写入的数据为：\r\n%s\r\n",WriteBuffer);
//      }
//      else
//      {
//        printf("！！文件写入失败：(%d)\n",res_sd);
//      }
//      /* 不再读写，关闭文件 */
//      f_close(&fnew);
//    }
//    else
//    {
//      LED_RED;
//      printf("！！打开/创建文件失败。\r\n");
//    }
//
//  /*------------------- 文件系统测试：读测试 ------------------------------------*/
//    printf("****** 即将进行文件读取测试... ******\r\n");
//    res_sd = f_open(&fnew, "0:FatFs读写测试文件.txt", FA_OPEN_EXISTING | FA_READ);
//    if(res_sd == FR_OK)
//    {
//      LED_GREEN;
//      printf("》打开文件成功。\r\n");
//      res_sd = f_read(&fnew, ReadBuffer, sizeof(ReadBuffer), &fnum);
//      if(res_sd==FR_OK)
//      {
//        printf("》文件读取成功,读到字节数据：%d\r\n",fnum);
//        printf("》读取得的文件数据为：\r\n%s \r\n", ReadBuffer);
//      }
//      else
//      {
//        printf("！！文件读取失败：(%d)\n",res_sd);
//      }
//    }
//    else
//    {
//      LED_RED;
//      printf("！！打开文件失败。\r\n");
//    }
//    /* 不再读写，关闭文件 */
//    f_close(&fnew);
//
//    /* 不再使用文件系统，取消挂载文件系统 */
//    f_mount(NULL,"0:",1);
//
//    /* 操作完成，停机 */


  while(1)
	{
        DebugLink_Process();
        if (PeriodicWork_TakeDebugDue() != 0U) { DebugLink_RequestTelemetry(); }
		//手柄
		static HandleState last_handle_state = HANDLE_STATE_RELEASED;
    HandleState current_handle_state = Handle_GetState();
    if (current_handle_state != last_handle_state) {
        SetWorkModeByState(current_handle_state);
        last_handle_state = current_handle_state; // 记录上次状态，避免重复触发
    }

		//解析串口屏
    if (Rxflag) {
        // 调用 BSP 解析字节，处理结果
        UartParseResult parse_res = BSP_UartParse_ProcessByte(ucTemp);
        if (parse_res.is_frame_complete) {
					  HandleState target_state; // 转换为对应的手柄状态
            if (parse_res.cmd_type == 0x01) {                                        //爬升
							  target_state = HANDLE_STATE_CLIMB;
            } else if (parse_res.cmd_type == 0x02) {                              //盘旋
							  target_state = HANDLE_STATE_HOVER;
            }else if (parse_res.cmd_type == 0x03) {                                   //快速收线
							  target_state = HANDLE_STATE_FAST;
            }else if (parse_res.cmd_type == 0x04) {                                    //慢速收线
							  target_state = HANDLE_STATE_SLOW;
						}else if (parse_res.cmd_type == 0x18) {                                        //爬升显示框
                // VAL 指令：拆分整数为小数格式
                int32_t integer_part = parse_res.parsed_value / 100;
                int32_t decimal_part = parse_res.parsed_value % 100;
							  climb_pull  = integer_part + decimal_part / 100.0f;
							  LED_RED;
                target_state = HANDLE_STATE_RELEASED;
            } else if (parse_res.cmd_type == 0x19) {                              //盘旋显示框
                int32_t integer_part = parse_res.parsed_value / 100;
                int32_t decimal_part = parse_res.parsed_value % 100;
							  hover_pull = integer_part + decimal_part / 100.0f;
							  LED_YELLOW;
							  target_state = HANDLE_STATE_RELEASED;
            }else if (parse_res.cmd_type == 0x20) {                                   //快速收线显示框
                // ACL 指令：将整数赋值给有符号整型变量
                fast_torque = (int16_t)parse_res.parsed_value;
						    LED_RED;
							  target_state = HANDLE_STATE_RELEASED;
            }else if (parse_res.cmd_type == 0x21) {                                    //慢速收线显示框
                // ACL 指令：将整数赋值给有符号整型变量
                slow_torque  = (int16_t)parse_res.parsed_value;
							  LED_YELLOW;
							  target_state = HANDLE_STATE_RELEASED;
            }else if (parse_res.cmd_type == 0x05) {                                    //停止
							target_state = HANDLE_STATE_STOP;

            }else if (parse_res.cmd_type == 0x12) {                                          //KP
                // VAL 指令：拆分整数为小数格式
                int32_t integer_part = parse_res.parsed_value / 100;
                int32_t decimal_part = parse_res.parsed_value % 100;
							  Control_RequestGain(CONTROL_GAIN_KP, integer_part + decimal_part / 100.0f);
							  target_state = HANDLE_STATE_RELEASED;
//                printf("解析到VAL: %d.%02d\r\n", integer_part, decimal_part);
            } else if (parse_res.cmd_type == 0x13) {	                                  //KI
                // VAL 指令：拆分整数为小数格式
                int32_t integer_part = parse_res.parsed_value / 100;
                int32_t decimal_part = parse_res.parsed_value % 100;
							  Control_RequestGain(CONTROL_GAIN_KI, integer_part + decimal_part / 100.0f);
							  target_state = HANDLE_STATE_RELEASED;
//                printf("解析到VAL: %d.%02d\r\n", integer_part, decimal_part);
            } else if (parse_res.cmd_type == 0x14) {	                                  //PT
                // VAL 指令：拆分整数为小数格式
                int32_t integer_part = parse_res.parsed_value / 100;
                int32_t decimal_part = parse_res.parsed_value % 100;
							  target_state = HANDLE_STATE_RELEASED;
							  Control_RequestGain(CONTROL_GAIN_PT, integer_part + decimal_part / 100.0f);
//                printf("解析到VAL: %d.%02d\r\n", integer_part, decimal_part);
						} else if (parse_res.cmd_type == 0x15){	                                  //Kd
                // VAL 指令：拆分整数为小数格式
                int32_t integer_part = parse_res.parsed_value / 100;
                int32_t decimal_part = parse_res.parsed_value % 100;
							  /* Parameter is intentionally not exposed in the approved PI interface. */
							  target_state = HANDLE_STATE_RELEASED;
            } else if (parse_res.cmd_type == 0x16) {	                                  //差值上限
                // VAL 指令：拆分整数为小数格式
                int32_t integer_part = parse_res.parsed_value / 100;
                int32_t decimal_part = parse_res.parsed_value % 100;
							  /* Parameter is intentionally not exposed in the approved PI interface. */
							  target_state = HANDLE_STATE_RELEASED;
//                printf("解析到VAL: %d.%02d\r\n", integer_part, decimal_part);
            } else if (parse_res.cmd_type == 0x17) {	                                  //差值下限
                // VAL 指令：拆分整数为小数格式
                int32_t integer_part = parse_res.parsed_value / 100;
                int32_t decimal_part = parse_res.parsed_value % 100;
							  /* Parameter is intentionally not exposed in the approved PI interface. */
							  target_state = HANDLE_STATE_RELEASED;
//                printf("解析到VAL: %d.%02d\r\n", integer_part, decimal_part);
						}else if (parse_res.cmd_type == 0x22) {	                                  //积分占比
                // VAL 指令：拆分整数为小数格式
                int32_t integer_part = parse_res.parsed_value / 100;
                int32_t decimal_part = parse_res.parsed_value % 100;
							  /* Parameter is intentionally not exposed in the approved PI interface. */
							  target_state = HANDLE_STATE_RELEASED;
//                printf("解析到VAL: %d.%02d\r\n", integer_part, decimal_part);
            }else if (parse_res.cmd_type == 0x23) {	                                  //转速补偿
                // VAL 指令：拆分整数为小数格式
                int32_t integer_part = parse_res.parsed_value / 100;
                int32_t decimal_part = parse_res.parsed_value % 100;
							  /* Parameter is intentionally not exposed in the approved PI interface. */
							  target_state = HANDLE_STATE_RELEASED;
//                printf("解析到VAL: %d.%02d\r\n", integer_part, decimal_part);
						}
						SetWorkModeByState(target_state);
//						LED_YELLOW; // LED 控制（业务逻辑）
					}
        Rxflag = 0;
        __HAL_UART_ENABLE_IT(&UartHandle, UART_IT_RXNE);
    }
//			if( Key_Scan(KEY1_GPIO_PORT,KEY1_PIN) == KEY_ON  )

//		if (hmi_send_flag == 1)

		//定时向串口屏发送数据
		if (PeriodicWork_TakeHmiDue() != 0U)

		{
      printf("\xff\xff\xff");  // 同步帧
      HMI_send_float("main.x5.val", actual_pull);	//拉力
		  HMI_send_number("main.n0.val", send_value);	//油门  (已经改为整型)
      HMI_send_float("main.x3.val", pid.Kp);	//KP
      HMI_send_float("main.x2.val", pid.Ki);	//KI
      HMI_send_float("main.x6.val", pid.Pt);	//pt
      HMI_send_float("main.x10.val", pid.Kd);	//Kd
		  // 对pid.err进行四舍五入保留两位小数后再发送
      rounded_err = (float)((int)(pid.err * 100 + 0.5f)) / 100.0f;    //取差值ERR的小数点前两位
      HMI_send_float("main.x4.val", rounded_err);	//差值ERR
      HMI_send_float("main.x0.val", motor_status.bus_voltage * 0.1f);	//母线电压
      HMI_send_float("main.x1.val", motor_status.bus_current * 0.1f);	//母线电流
      HMI_send_float("main.x12.val", motor_status.motor_temp);	//电机温度
      HMI_send_float("main.x13.val", motor_status.ctrl_temp);	//电驱温度
//      HMI_send_float("main.x14.val", motor_status.torque);	//电机扭矩
		  //测试单片机接收的数据赋值正确
      HMI_send_float("main.x8.val", target_pull);	//爬升、盘旋
      HMI_send_number("main.n14.val", direct_torque_output);	//快速收线、慢速收线
      HMI_send_float("page0.x3.val", pid.Kp);	//KP
      HMI_send_float("page0.x4.val", pid.Ki);	//KI
      HMI_send_float("page0.x5.val", pid.Pt);	//pt
      HMI_send_float("page0.x13.val", pid.Kd);	//Kd
//      HMI_send_float("page0.x1.val", pid.err_max);	//差值上限
//      HMI_send_float("page0.x2.val", pid.err_min);	//差值下限
      HMI_send_float("page0.x6.val", pid.pi_limit_ratio);	//积分占比限制
			HMI_send_float("page0.x15.val", pid.K_ff_rpm);	//转速补偿
      HMI_send_number("page0.n0.val", motor_status.rpm);  // 显示转速
			HMI_send_number("page0.n0.val", motor_status.rpm);  // 显示转速

      hmi_slow_send_flag = 0;  // 重置标志位，避免重复发送
//      HAL_Delay(10);  // 短暂延时，避免串口缓冲区溢出
	  }

   // TF卡：每50ms写入日志数据 **********
  if (PeriodicWork_TakeLogDue() != 0U)
  {
    data_log_flag = 0;  // 清除标志，避免重复写入

    // 1. 格式化数据到缓冲区（时间戳, actual_pull, send_value, rounded_err）
    // 格式示例："50,12.34,500,0.25\r\n"（时间ms, 实际拉力, 油门值, 四舍五入误差）
//    sprintf(log_buffer, "%u,%.2f,%.2f,%d,%.2f,%.2f,%.2f,%.2f\r\n",
//		        log_time_ms,
		sprintf(log_buffer, "%u,%.2f,%.2f,%d,%.2f,%.2f,%.2f,%.2f\r\n",
            PeriodicWork_GetTimeMs(),
		        target_pull,
            actual_pull,
            send_value,
            pid.err,
//		        pid.KP_term,       // KP项
            pid.Ki_term, // 积分项
            pid.PID_term,       // PID项
//            pid.PT_term,       // 前馈项
            pid.Kd_term        //KD项
		);

    // 2. 打开文件（追加模式：不存在则创建，存在则追加到末尾）
    res_sd = f_open(&fnew, "0:DataLog.txt", FA_OPEN_ALWAYS | FA_WRITE);
    if (res_sd == FR_OK)
    {
      // 3. 移动文件指针到末尾（实现追加）
      f_lseek(&fnew, f_size(&fnew));

      // 4. 写入数据
      res_sd = f_write(&fnew, log_buffer, strlen(log_buffer), &fnum);
      if (res_sd != FR_OK)
      {
        printf("日志写入失败：%d\r\n", res_sd);
      }

      // 5. 关闭文件（必须关闭，否则数据可能未真正写入SD卡）
      f_close(&fnew);
    }
    else
    {
      printf("打开日志文件失败：%d\r\n", res_sd);
    }
	}

  }
}

/**
  * @brief  System Clock 配置
  *         system Clock 配置如下:
	*            System Clock source  = PLL (HSE)
	*            SYSCLK(Hz)           = 480000000 (CPU Clock)
	*            HCLK(Hz)             = 240000000 (AXI and AHBs Clock)
	*            AHB Prescaler        = 2
	*            D1 APB3 Prescaler    = 2 (APB3 Clock  120MHz)
	*            D2 APB1 Prescaler    = 2 (APB1 Clock  120MHz)
	*            D2 APB2 Prescaler    = 2 (APB2 Clock  120MHz)
	*            D3 APB4 Prescaler    = 2 (APB4 Clock  120MHz)
	*            HSE Frequency(Hz)    = 25000000
	*            PLL_M                = 5
	*            PLL_N                = 192
	*            PLL_P                = 2
	*            PLL_Q                = 4
	*            PLL_R                = 2
	*            VDD(V)               = 3.3
	*            Flash Latency(WS)    = 4
  * @param  None
  * @retval None
  */
/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** 启用电源配置更新
  */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);
  /** 配置主内稳压器输出电压
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}
  /** 初始化CPU、AHB和APB总线时钟
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 5;
  RCC_OscInitStruct.PLL.PLLN = 192;
  RCC_OscInitStruct.PLL.PLLP = 2;
  //RCC_OscInitStruct.PLL.PLLQ = 2;
	RCC_OscInitStruct.PLL.PLLQ = 24;  /* fdcan_ker_ck = 40 MHz  20 */
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_2;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
		while(1);
  }
  /** 初始化CPU、AHB和APB总线时钟
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
		while(1);
  }
}
/****************************END OF FILE***************************/

