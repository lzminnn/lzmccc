#ifndef __TEST_H
#define	__TEST_H

#include "stm32h7xx_hal.h"
#include <stdio.h>  // 包含 printf 所需的头文件

// 帧解析状态枚举
typedef enum {
    FRAME_WAIT_HEADER = 0,  // 等待帧头（0x55）
    FRAME_WAIT_CMD,         // 等待指令类型（0x01/0x02）
    FRAME_WAIT_DATA,        // 等待4字节数据
    FRAME_WAIT_END1,        // 等待结束符1（0x0D）
    FRAME_WAIT_END2         // 等待结束符2（0x0A）
} FrameParseState;

// 解析结果结构体（传递给主程序）
typedef struct {
    uint8_t cmd_type;       // 指令类型（0x01=VAL，0x02=ACL）
    int32_t parsed_value;   // 解析出的整数值
    uint8_t is_frame_complete; // 帧是否解析完成（1=完成）
} UartParseResult;

// 添加DMA发送相关声明
#define HMI_TX_BUF_SIZE 128  // 发送缓冲区大小（根据实际数据长度调整）
extern uint8_t hmi_tx_buf[HMI_TX_BUF_SIZE];
extern volatile uint8_t hmi_tx_busy;  // 0:空闲 1:发送中

// 初始化帧解析器（重置状态和缓冲区）
void BSP_UartParse_Init(void);

// 处理单字节数据，返回解析结果
UartParseResult BSP_UartParse_ProcessByte(uint8_t byte);

// 函数声明：供外部模块调用
void HMI_send_string(char* name, char* showdata);
void HMI_send_number(char* name, int num);
void HMI_send_float(char* name, float num);


#endif
