/**
  ******************************************************************************
  * @file    bsp_can.c
  * @author  fire
  * @version V1.0
  * @date    2016-xx-xx
  * @brief   can驱动（回环模式）
  ******************************************************************************
  * @attention
  *
  * 实验平台:野火STM32 H743开发板  
  * 论坛    :http://www.firebbs.cn
  * 淘宝    :http://firestm32.taobao.com
  *
  ******************************************************************************
  */ 

#include "./can/bsp_can.h"
#include <inttypes.h>
#include "./led/bsp_led.h"

FDCAN_HandleTypeDef hfdcan;
FDCAN_RxHeaderTypeDef RxHeader;
uint8_t RxData[8];
// 效仿ADC的固定内存地址存储（0x30000020为示例地址，需确保未被其他变量占用）
__attribute__((at(0x30000020))) __IO Motor_Status motor_status = {0};

//// ===== 新增：转速滤波静态变量（仅CAN模块可见）=====
//#define RPM_FILTER_LEN 8  // 8点滑动平均
//static uint16_t rpm_filter_buf[RPM_FILTER_LEN] = {0}; // 转速缓存数组
//static uint8_t rpm_filter_idx = 0;                    // 缓存索引
//static float last_filtered_rpm = 0.0f;                // 上一周期滤波转速
//// ===== 全局变量：滤波后转速、转速变化率（供PID调用）=====
//volatile float filtered_rpm = 0.0f;
//volatile float rpm_change_rate = 0.0f;


/*
 * 函数名：CAN_GPIO_Config
 * 描述  ：CAN的GPIO 配置
 * 输入  ：无
 * 输出  : 无
 * 调用  ：内部调用
 */
static void CAN_GPIO_Config(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;
	RCC_PeriphCLKInitTypeDef RCC_PeriphClkInit;

	/* 使能引脚时钟 */
	CAN_TX_GPIO_CLK_ENABLE();
	CAN_RX_GPIO_CLK_ENABLE();	

	/* Select PLL1Q as source of FDCANx clock */
	RCC_PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_FDCAN;
	RCC_PeriphClkInit.FdcanClockSelection = RCC_FDCANCLKSOURCE_PLL;
	HAL_RCCEx_PeriphCLKConfig(&RCC_PeriphClkInit);

	/* 配置CAN发送引脚 */
	GPIO_InitStructure.Pin = CAN_TX_PIN;
	GPIO_InitStructure.Mode = GPIO_MODE_AF_PP;
	GPIO_InitStructure.Speed = GPIO_SPEED_FREQ_HIGH;
	GPIO_InitStructure.Pull  = GPIO_PULLUP;
	GPIO_InitStructure.Alternate =  GPIO_AF9_FDCAN1;
	HAL_GPIO_Init(CAN_TX_GPIO_PORT, &GPIO_InitStructure);

	/* 配置CAN接收引脚 */
	GPIO_InitStructure.Pin = CAN_RX_PIN ;
	HAL_GPIO_Init(CAN_RX_GPIO_PORT, &GPIO_InitStructure);
}

/*
 * 函数名：CAN_NVIC_Config
 * 描述  ：CAN的NVIC 配置,第1优先级组，0，0优先级
 * 输入  ：无
 * 输出  : 无
 * 调用  ：内部调用
 */
static void CAN_NVIC_Config(void)
{
  /* NVIC for FDCANx */
  HAL_NVIC_SetPriority(FDCANx_IT0_IRQn, 2, 0);
  HAL_NVIC_SetPriority(FDCANx_IT1_IRQn, 2, 0);
  HAL_NVIC_SetPriority(FDCAN_CAL_IRQn, 2, 0);
  HAL_NVIC_EnableIRQ(FDCANx_IT0_IRQn);
  HAL_NVIC_EnableIRQ(FDCANx_IT1_IRQn);
  HAL_NVIC_EnableIRQ(FDCAN_CAL_IRQn);
}

/*
 * 函数名：CAN_Mode_Config
 * 描述  ：CAN的模式 配置
 * 输入  ：无
 * 输出  : 无
 * 调用  ：内部调用
 */
static void CAN_Mode_Config(void)
{

	/************************CAN通信参数设置**********************************/
	/* 使能CAN时钟 */
	CAN_CLK_ENABLE();

  /* 初始化FDCAN外设工作在环回模式 */
  hfdcan.Instance = CANx;
  hfdcan.Init.FrameFormat = FDCAN_FRAME_CLASSIC;
  hfdcan.Init.Mode = FDCAN_MODE_NORMAL;//FDCAN_MODE_EXTERNAL_LOOPBACK
  hfdcan.Init.AutoRetransmission = ENABLE;//启动自动重传
  hfdcan.Init.TransmitPause = DISABLE;
  hfdcan.Init.ProtocolException = ENABLE;
  /* 位时序配置:
    ************************
    位时序参数         		| Nominal      |  Data
    ----------------------|--------------|----------------
    CAN子系统内核时钟输入	| 40 MHz       | 40 MHz
    时间常量 (tq)      		| 25 ns        | 25 ns
    同步段    						| 1 tq         | 1 tq
    传播段        				| 23 tq        | 23 tq
    相位段1            		| 8 tq         | 8 tq
    相位段2  	          	| 8 tq         | 8 tq
    同步跳转宽度					| 8 tq         | 8 tq
    位长度         				| 40 tq = 1 us | 40 tq = 1 us
    位速率             		| 1 MBit/s  	 | 1 MBit/s
  */
	
	//修改为250kbps
  hfdcan.Init.NominalPrescaler = 2; /* tq = NominalPrescaler x (1/40MHz) */
  hfdcan.Init.NominalSyncJumpWidth = 0x8;
  hfdcan.Init.NominalTimeSeg1 = 0x3F; /* NominalTimeSeg1 = 传播段 + 相位段1 */
  hfdcan.Init.NominalTimeSeg2 = 16;
  hfdcan.Init.MessageRAMOffset = 0;
  hfdcan.Init.StdFiltersNbr = 1;
  hfdcan.Init.ExtFiltersNbr = 1;
  hfdcan.Init.RxFifo0ElmtsNbr = 1;
  hfdcan.Init.RxFifo0ElmtSize = FDCAN_DATA_BYTES_8;
  hfdcan.Init.RxFifo1ElmtsNbr = 2;
  hfdcan.Init.RxFifo1ElmtSize = FDCAN_DATA_BYTES_8;
  hfdcan.Init.RxBuffersNbr = 1;
  hfdcan.Init.RxBufferSize = FDCAN_DATA_BYTES_8;
  hfdcan.Init.TxEventsNbr = 2;//发送事件
  hfdcan.Init.TxBuffersNbr = 1;//发送缓冲区
  hfdcan.Init.TxFifoQueueElmtsNbr = 2;//发送FIFO队列
  hfdcan.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;
  hfdcan.Init.TxElmtSize = FDCAN_DATA_BYTES_8;
  HAL_FDCAN_Init(&hfdcan);
    /* 启动FDCAN模块 */
  HAL_FDCAN_Start(&hfdcan);
}

/*
 * 函数名：CAN_Filter_Config
 * 描述  ：CAN的过滤器 配置
 * 输入  ：无
 * 输出  : 无
 * 调用  ：内部调用
 */
static void CAN_Filter_Config(void)
{
	FDCAN_FilterTypeDef  sFilterConfig;
  /* 配置标准ID接收过滤器到Rx缓冲区0 */
  sFilterConfig.IdType = FDCAN_EXTENDED_ID;
  sFilterConfig.FilterIndex = 0;
  sFilterConfig.FilterType = FDCAN_FILTER_MASK;
  sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
  sFilterConfig.FilterID1 =  0x00000000;
  sFilterConfig.FilterID2 =  0x00000000;
  sFilterConfig.RxBufferIndex = 0;
  HAL_FDCAN_ConfigFilter(&hfdcan, &sFilterConfig);
 
}

// 解析状态帧1
static void Parse_Frame1(uint8_t* data, volatile Motor_Status* status)
{
    // 基本状态信息 (BYTE1-3)
   // status->gear = data[0] & 0x03;      // 低2位: 挡位
	  status->mode = (data[3]>>4 )& 0x0F;
    status->rotate = (data[2] >> 5) & 0x01;   //0-电机逆时针转 1-电机顺时针转。
    
    // 温度 (BYTE7-8)
    status->motor_temp = data[6] + 40;   // 电机温度偏移+40℃
    status->ctrl_temp = data[7] + 40;    // 电驱温度偏移+40℃
}
// 解析状态帧2
static void Parse_Frame2(uint8_t* data, volatile Motor_Status* status)
{
	  // 控制数据 （BYTE1-2）  
  	//status->torque_value = (data[1] << 8) | data[0];
    // 扭矩 (BYTE3-4)
   // status->torque = (data[3] << 8) | data[2];
    
    // 相电流 (BYTE5-6)
   // status->phase_current = (data[5] << 8) | data[4];
    
    // 转速 (BYTE7-8)
    status->rpm = (data[7] << 8) | data[6];
}
// 解析状态帧3
static void Parse_Frame3(uint8_t* data, volatile Motor_Status* status)
{
    // 母线电压 (BYTE1-2)
    status->bus_voltage = (data[1] << 8) | data[0];
    
    // 母线电流 (BYTE3-4)
    int16_t current_raw = (data[3] << 8) | data[2];
    status->bus_current = current_raw; // 处理符号位
    
    // 圈数计数 (BYTE5-8)
    status->circle_count = (uint32_t)((data[7] << 24) | (data[6] << 16) | 
                                      (data[5] << 8) | data[4]);
}

// 统一处理接收到的所有帧
void CAN_ProcessFrames(uint32_t id, uint8_t* data)
{
    
    // 提取帧类型和ID信息
    uint8_t PF = (id >> 16) & 0xFF;   // 帧格式
    uint8_t SA = id & 0xFF;           // 源地址
    //uint8_t PS = (id >> 8) & 0xFF;    // 特定ID
    
   // printf("\nID: 0x%08lX [PF:0x%02X SA:0x%02X]", id, PF, SA);
//	  printf("\nID: 0x%08X [PF:0x%02X SA:0x%02X]", (unsigned int)id, PF, SA);
    
    // 只处理速度脉冲4 (SA=0x38)
    if(SA == 0x08) { // 速度脉冲 = 1
        switch(PF) {
            case 0xF8: // 状态帧1
                Parse_Frame1(data, &motor_status);
//                printf("\nFrame1: rotate=%d | mode=%d | Temp: M%d/C%dC", 
//                       motor_status.rotate, motor_status.mode, 
//                       motor_status.motor_temp, motor_status.ctrl_temp);
                break;
                
            case 0xF9: // 状态帧2
                Parse_Frame2(data, &motor_status);
//                printf("\nFrame2: torque_value=%.1fNm |Torque=%.1fNm | PhA=%.1fA | RPM=%d", 
//                       motor_status.torque_value * 0.1,
//						           motor_status.torque * 0.1, 
//                       motor_status.phase_current * 0.1,
//                       motor_status.rpm);
                break;
                
            case 0xFA: // 状态帧3
                Parse_Frame3(data, &motor_status);
               // printf("\nFrame3: V=%.1fV | I=%.1fA | Circle=%lu", 
//						   printf("\nFrame3: V=%.1fV | I=%.1fA | Circle=%" PRIu32 " ", 

//                       motor_status.bus_voltage * 0.1, 
//                       motor_status.bus_current * 0.1,
//                       motor_status.circle_count);
                break;
        }
    }
	}

/*
 * 函数名：CAN_Config
 * 描述  ：完整配置CAN的功能
 * 输入  ：无
 * 输出  : 无
 * 调用  ：外部调用
 */
void CAN_Config(void)
{
  CAN_GPIO_Config();
  CAN_NVIC_Config();
  CAN_Mode_Config();
  CAN_Filter_Config();
	
	// 在CAN_Config()中添加中断使能
  HAL_FDCAN_ActivateNotification(&hfdcan, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);
}
 
		
/*
 * 函数名：CAN_Send_TorqueControl_Ext
 * 描述  ：CAN通信报文内容设置,设置一个数据内容为0-7的数据包
 * 输入  ：发送报文结构体
 * 输出  : 无
 * 调用  ：外部调用
 */
// 转矩模式控制帧发送函数（扩展帧）
void CAN_Send_TorqueControl_Ext(uint8_t motor_direction, int16_t pid_output, uint8_t speed_pulse)  //motor_direction（电机方向）、torque（扭矩）、speed_pulse（速度脉冲）
{
    FDCAN_TxHeaderTypeDef TxHeader;
    uint8_t TxData[8];
    
    /* 1. 构造扩展帧ID */
    // ID格式: P(4) R(0) DP(0) PF(0xF8) PS(speed_pulse) SA(0x07)
    // speed_pulse = 0x08 + (脉冲数-1)*0x10 (脉冲范围1-16)
    uint8_t ps_value = 0x08 + (speed_pulse - 1) * 0x10;
    uint32_t ext_id = (4 << 26) | (0xF8 << 16) | (ps_value << 8) | 0x07;

    /* 2. 设置报文头 */
    TxHeader.Identifier = ext_id;      // 扩展帧ID
    TxHeader.IdType = FDCAN_EXTENDED_ID;
    TxHeader.TxFrameType = FDCAN_DATA_FRAME;
    TxHeader.DataLength = FDCAN_DLC_BYTES_8;
    TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    TxHeader.BitRateSwitch = FDCAN_BRS_OFF;
    TxHeader.FDFormat = FDCAN_CLASSIC_CAN;
    TxHeader.TxEventFifoControl = FDCAN_STORE_TX_EVENTS;
    TxHeader.MessageMarker = 0x01;
    
    /* 3. 构建转矩控制数据 */
    TxData[0] = 0x0D;  // BIT2=1(CAN档位有效)+BIT1-0=00(空挡)
    
    // 字节1: 保留位
    TxData[1] = 0x00;
    
    // 字节2: 仅设置BIT6（电机方向），其他位清零
    // motor_direction & 0x01 确保只取最低位 (0或1)
    TxData[2] = (motor_direction & 0x01) << 6;  // BIT6 = 电机方向

    
    // 字节3: 控制模式 (0x0A<<4 表示转矩模式)
    TxData[3] = 0x0A << 4;
    
    /* 4. 转矩值处理 */
    // 范围: -2048~8192 (对应-204.8Nm ~ 819.2Nm)
    //int16_t torque = torque_value*10; // 实际扭矩 => 0.1Nm/bit
    
    // 字节4-5: 原始转矩值 (小端格式)
    TxData[4] = pid_output & 0xFF;       // 低字节
    TxData[5] = (pid_output >> 8) & 0xFF; // 高字节
    
    // 字节6-7: 重复转矩值 (协议要求)
    TxData[6] = TxData[4];
    TxData[7] = TxData[5];
    
//		printf("\r\n  - all send: ");
//    for (int i = 0; i < 8; i++) {
//        printf("0x%02X ", TxData[i]);
//    }
//		printf("\r\n");
		
    /* 5. 发送报文 */
    HAL_FDCAN_AddMessageToTxBuffer(&hfdcan, &TxHeader, TxData, FDCAN_TX_BUFFER0);
    HAL_FDCAN_EnableTxBufferRequest(&hfdcan, FDCAN_TX_BUFFER0);
}


//// ===== 新增：滑动平均滤波函数（静态，仅CAN模块内调用）=====
//static float Calc_Filtered_RPM(uint16_t raw_rpm) {
//    // 1. 更新缓存
//    rpm_filter_buf[rpm_filter_idx++] = raw_rpm;
//    if (rpm_filter_idx >= RPM_FILTER_LEN) rpm_filter_idx = 0;
//    // 2. 计算8点平均值
//    uint32_t rpm_sum = 0;
//    for (uint8_t i = 0; i < RPM_FILTER_LEN; i++) rpm_sum += rpm_filter_buf[i];
//    return (float)(rpm_sum / RPM_FILTER_LEN);
//}

//// ===== 新增：更新滤波转速和变化率（供外部调用）=====
//void Update_RPM_Filter_And_ChangeRate(void) {
//    // 1. 读取CAN解析的原始转速
//    uint16_t raw_rpm = motor_status.rpm;
//    // 2. 计算滤波后转速
//    filtered_rpm = Calc_Filtered_RPM(raw_rpm);
//    // 3. 计算转速变化率（当前-上一周期，控制周期固定无需除时间）
//    rpm_change_rate = filtered_rpm - last_filtered_rpm;
//    // 4. 更新缓存
//    last_filtered_rpm = filtered_rpm;
//}



// 接收FIFO0新消息回调函数
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
  if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != RESET)
  {
    // 读取接收消息
    if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &RxHeader, RxData) == HAL_OK)
    {
     
      // LED指示（短亮后熄灭，避免阻塞中断）
      LED_GREEN;
//			printf("\r\nReceived CAN message from FIFO0\r\n");
			 // 处理接收数据
      CAN_ProcessFrames(RxHeader.Identifier, RxData);
			
//			// ===== 新增：更新转速滤波和变化率 =====
//      Update_RPM_Filter_And_ChangeRate();
			
      // 注意：中断中应避免使用HAL_Delay，改用延时函数或直接翻转
      for (volatile uint32_t i = 0; i < 10000; i++); // 简单延时
      LED_RGBOFF;
    }
  }
}
/**************************END OF FILE************************************/
