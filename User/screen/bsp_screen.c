#include "./screen/bsp_screen.h"
#include "./usart/bsp_debug_usart.h"
#include "./led/bsp_led.h"
#include <string.h> 



// 静态变量（仅模块内部可见）
static uint8_t frame_buf[8];       // 帧数据缓冲区
static FrameParseState frame_state = FRAME_WAIT_HEADER; // 初始状态
static uint8_t data_index = 0;     // 数据字节计数
// DMA发送缓冲区和状态（新增）
uint8_t hmi_tx_buf[HMI_TX_BUF_SIZE];
volatile uint8_t hmi_tx_busy = 0;  // 发送状态标志


// 初始化帧解析器
void BSP_UartParse_Init(void) {
    frame_state = FRAME_WAIT_HEADER;
    data_index = 0;
    // 可选：清空缓冲区
    for (uint8_t i = 0; i < 8; i++) {
        frame_buf[i] = 0;
    }
}


// 处理单字节，返回解析结果
UartParseResult BSP_UartParse_ProcessByte(uint8_t byte) {
    UartParseResult result = {0}; // 初始化为未完成
    result.is_frame_complete = 0;

    switch (frame_state) {
        case FRAME_WAIT_HEADER:
            if (byte == 0x55) {
                frame_buf[0] = byte;
                frame_state = FRAME_WAIT_CMD;
            }
            break;

        case FRAME_WAIT_CMD:
            if (byte == 0x01 || byte == 0x02|| byte == 0x03|| byte == 0x04|| byte == 0x05|| byte == 0x12|| byte == 0x13|| byte == 0x14|| byte == 0x16|| byte == 0x17|| byte == 0x18|| byte == 0x19|| byte == 0x20|| byte == 0x21|| byte == 0x22 || byte == 0x15 || byte == 0x23 ) {
                frame_buf[1] = byte;
                data_index = 0;
                frame_state = FRAME_WAIT_DATA;
            } else {
                frame_state = FRAME_WAIT_HEADER;
            }
            break;

        case FRAME_WAIT_DATA:
            frame_buf[2 + data_index] = byte;
            data_index++;
            if (data_index >= 4) {
                frame_state = FRAME_WAIT_END1;
            }
            break;

        case FRAME_WAIT_END1:
            if (byte == 0x0D) {
                frame_buf[6] = byte;
                frame_state = FRAME_WAIT_END2;
            } else {
                frame_state = FRAME_WAIT_HEADER;
            }
            break;

        case FRAME_WAIT_END2:
            if (byte == 0x0A) {
                frame_buf[7] = byte;

                // 字节转 int32_t
                union {
                    uint8_t bytes[4];
                    int32_t int_val;
                } data_conv;
                memcpy(data_conv.bytes, &frame_buf[2], 4);

                // 填充结果
                result.cmd_type = frame_buf[1];
                result.parsed_value = data_conv.int_val;
								
							
							
							
								
								
                result.is_frame_complete = 1;
                frame_state = FRAME_WAIT_HEADER; // 重置状态
            } else {
                frame_state = FRAME_WAIT_HEADER;
            }
            break;

        default:
            frame_state = FRAME_WAIT_HEADER;
            break;
    }

    return result;
}

//// 发送字符串到 HMI
//void HMI_send_string(char* name, char* showdata)
//{
//    printf("%s=\"%s\"\xff\xff\xff", name, showdata);
//}

//// 发送整数到 HMI
//void HMI_send_number(char* name, int num)
//{
//    printf("%s=%d\xff\xff\xff", name, num);
//}

//// 发送浮点数到 HMI（放大 100 倍转为整数，保留两位小数效果）
//void HMI_send_float(char* name, float num)
//{
//    printf("%s=%d\xff\xff\xff", name, (int)(num * 100));
//}


//实时显示数据

// 字符串发送（DMA方式）
void HMI_send_string(char* name, char* showdata)
{
    while (hmi_tx_busy);  // 等待上一次发送完成
    hmi_tx_busy = 1;      // 标记为发送中
    
    char buf[128];
    int len = sprintf(buf, "%s=\"%s\"\xff\xff\xff", name, showdata);
    HAL_UART_Transmit_DMA(&UartHandle, (uint8_t*)buf, len);
}

// 数值发送（DMA方式）
void HMI_send_number(char* name, int num)
{
    while (hmi_tx_busy);
    hmi_tx_busy = 1;
    
    char buf[128];
    int len = sprintf(buf, "%s=%d\xff\xff\xff", name, num);
    HAL_UART_Transmit_DMA(&UartHandle, (uint8_t*)buf, len);
}

// 浮点发送（DMA方式）
void HMI_send_float(char* name, float num)
{
    while (hmi_tx_busy);
    hmi_tx_busy = 1;
    
    char buf[128];
    int len = sprintf(buf, "%s=%d\xff\xff\xff", name, (int)(num * 100));
    HAL_UART_Transmit_DMA(&UartHandle, (uint8_t*)buf, len);
}

// DMA发送完成回调（在usart中断文件中实现）
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == DEBUG_USART) 
    {
        hmi_tx_busy = 0;  // 发送完成，标记为空闲
    }
}
