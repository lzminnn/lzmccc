#ifndef __CAN_H
#define	__CAN_H

#include "stm32h7xx.h"
#include <stdio.h>

extern FDCAN_HandleTypeDef Can_Handle;

#define CANx                   			FDCAN2
#define CAN_CLK_ENABLE()     				__HAL_RCC_FDCAN_CLK_ENABLE()
#define CAN_RX_IRQ				   				FDCAN2_IT0_IRQn
#define CAN_RX_IRQHandler		  			FDCAN2_IRQHandler


#define CAN_RX_PIN                 	GPIO_PIN_6
#define CAN_TX_PIN                 	GPIO_PIN_5
#define CAN_TX_GPIO_PORT           	GPIOB
#define CAN_RX_GPIO_PORT           	GPIOB
#define CAN_TX_GPIO_CLK_ENABLE()   	__GPIOB_CLK_ENABLE()
#define CAN_RX_GPIO_CLK_ENABLE()   	__GPIOB_CLK_ENABLE()
#define CAN_AF_PORT                	GPIO_AF9_FDCAN2 


/* Definition for FDCANx's NVIC IRQ and IRQ Handlers */
#define FDCANx_IT0_IRQn   FDCAN2_IT0_IRQn
#define FDCANx_IT1_IRQn   FDCAN2_IT1_IRQn
#define FDCANx_IRQHandler FDCAN2_IRQHandler


/*debug*/

#define CAN_DEBUG_ON         1
#define CAN_DEBUG_ARRAY_ON   1
#define CAN_DEBUG_FUNC_ON    1
   
   
// Log define
#define CAN_INFO(fmt,arg...)           printf("<<-CAN-INFO->> "fmt"\n",##arg)
#define CAN_ERROR(fmt,arg...)          printf("<<-CAN-ERROR->> "fmt"\n",##arg)
#define CAN_DEBUG(fmt,arg...)          do{\
                                         if(CAN_DEBUG_ON)\
                                         printf("<<-CAN-DEBUG->> [%d]"fmt"\n",__LINE__, ##arg);\
                                       }while(0)


typedef struct {
    // 状态帧1数据
    uint8_t mode;                    //  0x5: 油门控制， 0xA: 转矩控制， 0xC: 转速控制
    uint8_t rotate;                   // 转动方向，0-电机逆时针转 1-电机顺时针转
    int8_t motor_temp;               // 电机温度(℃)
    int8_t ctrl_temp;                // 控制器温度(℃)
    uint16_t bus_voltage;            // 母线电压(0.1V)
    int16_t bus_current;             // 母线电流(0.1A)
    
    // 状态帧2数据
	  int16_t torque_value;            //控制数据（0.1Nm）
    int16_t torque;                 // 当前扭矩(0.1Nm)
    int16_t phase_current;          // 相电流(0.1A)
    int16_t rpm;                    // 转速(rpm)
    
    // 状态帧3数据
    uint32_t circle_count;          // 圈数计数
	  uint8_t valid;                // 数据有效性标志（0=无效，1=有效）
} Motor_Status;

// 声明固定地址的全局变量（供外部访问，如ESP8266通信模块）
extern __IO Motor_Status motor_status;


void CAN_ProcessFrames(uint32_t id, uint8_t* data);
void Parse_Frame1(uint8_t* data, volatile Motor_Status* status);
void Parse_Frame2(uint8_t* data, volatile Motor_Status* status);
void Parse_Frame3(uint8_t* data, volatile Motor_Status* status);


static void CAN_GPIO_Config(void);
static void CAN_NVIC_Config(void);
static void CAN_Mode_Config(void);
static void CAN_Filter_Config(void);
void CAN_Config(void);
void CAN_Send_TorqueControl_Ext(uint8_t gear, int16_t torque, uint8_t speed_pulse);

// ===== 新增：转速滤波相关全局变量声明 =====
//extern volatile float filtered_rpm;    // 滤波后的转速（供PID调用）
//extern volatile float rpm_change_rate; // 转速变化率（当前-上一周期，供PID调用）
// ===== 新增：更新转速滤波/变化率的函数声明 =====
//void Update_RPM_Filter_And_ChangeRate(void);

#endif







