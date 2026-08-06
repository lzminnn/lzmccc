#include "stm32h7xx.h"
#include "./can/bsp_can.h"
#include "./led/bsp_led.h"
#include "./pid/bsp_pid.h"
#include "./screen/bsp_screen.h"
#include "screen_test.h"

volatile uint8_t Rxflag=0;
uint8_t ucTemp;
//定时器分频计数
uint16_t hmi_divider = 0;               // 分频计数器（记录定时器中断次数）
volatile uint8_t hmi_slow_send_flag = 0;
float rounded_err;
uint8_t first_time_init = 1; // 初始化为1，表示首次设置

//初始化
float climb_pull = 0.0f;       // 爬升初始值
float hover_pull = 0.0f;       // 盘旋初始值
int16_t fast_torque = 0;       // 快速收线初始值
int16_t slow_torque = 0;       // 慢速收线初始值
int16_t direct_torque_output = 0;       // 初始直接输出值

/**
 * 提取的while(1)循环内的逻辑
 */
void MainLoop_Run(void) {
   if (Rxflag) {
        // 调用 BSP 解析字节，处理结果
        UartParseResult parse_res = BSP_UartParse_ProcessByte(ucTemp);
						
        if (parse_res.is_frame_complete) {
            if (parse_res.cmd_type == 0x01) {                                        //爬升
							  control_mode = MODE_PID1;  //切换到PID模式
							  target_pull = climb_pull;  // 加载爬升存储数据到工作变量
                pid_step = 0;  // 重置PID状态
                pid.sum_03e = 0.0f;
							  LED_RED; 	
//                printf("解析到VAL: %d.%02d\r\n", integer_part, decimal_part);
            } else if (parse_res.cmd_type == 0x02) {                              //盘旋
							  control_mode = MODE_PID2;  //切换到PID模式
							  target_pull = hover_pull;  // 加载盘旋存储数据到工作变量
                pid_step = 0;
                pid.sum_03e = 0.0f;
							  LED_YELLOW;
            }else if (parse_res.cmd_type == 0x03) {                                   //快速收线
							  control_mode = MODE_DIRECT1; //直接模式
							  direct_torque_output = fast_torque;  // 加载快速收线存储数据
                pid_step = 0;  // 重置PID状态
                pid.sum_03e = 0.0f;
						    LED_RED; 
            }else if (parse_res.cmd_type == 0x04) {                                    //慢速收线
							  control_mode = MODE_DIRECT2; //直接模式
							  direct_torque_output = slow_torque;  // 加载慢速收线存储数据
                pid_step = 0;
                pid.sum_03e = 0.0f;
							  LED_YELLOW;
						}else if (parse_res.cmd_type == 0x18) {                                        //爬升显示框
                // VAL 指令：拆分整数为小数格式
                int32_t integer_part = parse_res.parsed_value / 100;
                int32_t decimal_part = parse_res.parsed_value % 100;
							  climb_pull  = integer_part + decimal_part / 100.0f;
							  LED_RED; 	
            } else if (parse_res.cmd_type == 0x19) {                              //盘旋显示框
                int32_t integer_part = parse_res.parsed_value / 100;
                int32_t decimal_part = parse_res.parsed_value % 100;
							  hover_pull = integer_part + decimal_part / 100.0f;
							  LED_YELLOW;
            }else if (parse_res.cmd_type == 0x20) {                                   //快速收线显示框
                // ACL 指令：将整数赋值给有符号整型变量
                fast_torque = (int16_t)parse_res.parsed_value;
						    LED_RED; 
            }else if (parse_res.cmd_type == 0x21) {                                    //慢速收线显示框
                // ACL 指令：将整数赋值给有符号整型变量
                slow_torque  = (int16_t)parse_res.parsed_value;
							  LED_YELLOW;
            }else if (parse_res.cmd_type == 0x05) {                                    //停止
							LED_RED;  // 可选：通过LED指示复位动作
//              HAL_Delay(100);  // 等待LED指示完成（可选）
              NVIC_SystemReset();		// 触发系统复位（等效于硬件复位）	
            }else if (parse_res.cmd_type == 0x12) {                                          //KP
                // VAL 指令：拆分整数为小数格式
                int32_t integer_part = parse_res.parsed_value / 100;
                int32_t decimal_part = parse_res.parsed_value % 100;
							  pid.Kp = integer_part + decimal_part / 100.0f;
//                printf("解析到VAL: %d.%02d\r\n", integer_part, decimal_part);
            } else if (parse_res.cmd_type == 0x13) {	                                  //KI
                // VAL 指令：拆分整数为小数格式
                int32_t integer_part = parse_res.parsed_value / 100;
                int32_t decimal_part = parse_res.parsed_value % 100;
							  pid.Ki = integer_part + decimal_part / 100.0f;
//                printf("解析到VAL: %d.%02d\r\n", integer_part, decimal_part);
            } else if (parse_res.cmd_type == 0x14) {	                                  //PT
                // VAL 指令：拆分整数为小数格式
                int32_t integer_part = parse_res.parsed_value / 100;
                int32_t decimal_part = parse_res.parsed_value % 100;
							  pid.Pt = integer_part + decimal_part / 100.0f;
//                printf("解析到VAL: %d.%02d\r\n", integer_part, decimal_part);
            } else if (parse_res.cmd_type == 0x16) {	                                  //差值上限
                // VAL 指令：拆分整数为小数格式
                int32_t integer_part = parse_res.parsed_value / 100;
                int32_t decimal_part = parse_res.parsed_value % 100;
							  pid.err_max = integer_part + decimal_part / 100.0f;
//                printf("解析到VAL: %d.%02d\r\n", integer_part, decimal_part);
            } else if (parse_res.cmd_type == 0x17) {	                                  //差值下限
                // VAL 指令：拆分整数为小数格式
                int32_t integer_part = parse_res.parsed_value / 100;
                int32_t decimal_part = parse_res.parsed_value % 100;
							  pid.err_min = integer_part + decimal_part / 100.0f;
//                printf("解析到VAL: %d.%02d\r\n", integer_part, decimal_part);            
						}
//						LED_YELLOW; // LED 控制（业务逻辑）
					}
        Rxflag = 0;
        __HAL_UART_ENABLE_IT(&UartHandle, UART_IT_RXNE);
    }
//			if( Key_Scan(KEY1_GPIO_PORT,KEY1_PIN) == KEY_ON  )
		
//		if (hmi_send_flag == 1)
		
		if (hmi_slow_send_flag == 1)
		
		{

      HMI_send_float("main.x5.val", actual_pull);	//拉力	  
		  HMI_send_number("main.n0.val", send_value);	//油门  (已经改为整型)	
      HMI_send_float("main.x3.val", pid.Kp);	//KP	   
      HMI_send_float("main.x2.val", pid.Ki);	//KI			
      HMI_send_float("main.x6.val", pid.Pt);	//pt	
		  // 对pid.err进行四舍五入保留两位小数后再发送
      rounded_err = (float)((int)(pid.err * 100 + 0.5f)) / 100.0f;    //取差值ERR的小数点前两位
      HMI_send_float("main.x4.val", rounded_err);	//差值ERR  		
      HMI_send_float("main.x0.val", motor_status.bus_voltage * 0.1f);	//母线电压		
      HMI_send_float("main.x1.val", motor_status.bus_current * 0.1f);	//母线电流		
      HMI_send_float("main.x12.val", motor_status.motor_temp);	//电机温度		
      HMI_send_float("main.x13.val", motor_status.ctrl_temp);	//电驱温度   
      HMI_send_float("main.x14.val", motor_status.torque);	//电机扭矩				
		  //测试单片机接收的数据赋值正确
      HMI_send_float("main.x8.val", target_pull);	//爬升、盘旋
      HMI_send_number("main.n14.val", direct_torque_output);	//快速收线、慢速收线  	
      HMI_send_float("page0.x3.val", pid.Kp);	//KP	   
      HMI_send_float("page0.x4.val", pid.Ki);	//KI			
      HMI_send_float("page0.x5.val", pid.Pt);	//pt			
      HMI_send_float("page0.x1.val", pid.err_max);	//差值上限     
      HMI_send_float("page0.x2.val", pid.err_min);	//差值下限
      HMI_send_number("page0.n0.val", motor_status.circle_count);  // 显示圈数
			
      hmi_slow_send_flag = 0;  // 重置标志位，避免重复发送
      HAL_Delay(10);  // 短暂延时，避免串口缓冲区溢出
	  }		

    // 原while(1)中其他逻辑（如按键扫描等，根据需要保留）
}

