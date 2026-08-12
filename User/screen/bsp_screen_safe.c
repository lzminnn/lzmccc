#include "./screen/bsp_screen.h"
#include "./usart/bsp_debug_usart.h"
#include <stdio.h>
#include <string.h>

/* The HMI is a display adapter. A failed display transfer must never stall the
 * foreground loop that processes STOP, debug telemetry, and logging. */
#define HMI_TX_QUEUE_DEPTH      32U
#define HMI_TX_TIMEOUT_MS       200U

static uint8_t frame_buf[8];
static FrameParseState frame_state = FRAME_WAIT_HEADER;
static uint8_t data_index;

/* DMA sources are persistent AXI-SRAM globals, not temporary stack buffers. */
uint8_t hmi_tx_buf[HMI_TX_BUF_SIZE];
volatile uint8_t hmi_tx_busy;
static uint8_t hmi_tx_queue[HMI_TX_QUEUE_DEPTH][HMI_TX_BUF_SIZE];
static uint8_t hmi_tx_length[HMI_TX_QUEUE_DEPTH];
static volatile uint8_t hmi_tx_head;
static volatile uint8_t hmi_tx_tail;
static volatile uint32_t hmi_tx_started_ms;
static volatile uint32_t hmi_tx_drop_count;

static uint8_t HMI_NextIndex(uint8_t index)
{
    index++;
    if (index >= HMI_TX_QUEUE_DEPTH) index = 0U;
    return index;
}

static void HMI_CleanDCache(const uint8_t *buffer, uint8_t length)
{
    uint32_t start = ((uint32_t)buffer) & ~31UL;
    uint32_t end = (((uint32_t)buffer + (uint32_t)length + 31UL) & ~31UL);
    SCB_CleanDCache_by_Addr((uint32_t *)start, (int32_t)(end - start));
}

static void HMI_StartNextFrame(void)
{
    HAL_StatusTypeDef status;
    uint8_t frame_index;

    if ((hmi_tx_busy != 0U) || (hmi_tx_head == hmi_tx_tail)) return;

    frame_index = hmi_tx_head;
    hmi_tx_busy = 1U;
    hmi_tx_started_ms = HAL_GetTick();
    HMI_CleanDCache(hmi_tx_queue[frame_index], hmi_tx_length[frame_index]);
    status = HAL_UART_Transmit_DMA(&UartHandle, hmi_tx_queue[frame_index], hmi_tx_length[frame_index]);
    if (status != HAL_OK)
    {
        hmi_tx_head = HMI_NextIndex(hmi_tx_head);
        hmi_tx_busy = 0U;
        hmi_tx_drop_count++;
    }
}

static void HMI_RecoverTimedOutTransfer(void)
{
    if ((hmi_tx_busy == 0U) || ((HAL_GetTick() - hmi_tx_started_ms) <= HMI_TX_TIMEOUT_MS)) return;

    /* The current frame is lost, but the MCU foreground path remains live. */
    (void)HAL_UART_AbortTransmit(&UartHandle);
    hmi_tx_head = HMI_NextIndex(hmi_tx_head);
    hmi_tx_busy = 0U;
    hmi_tx_drop_count++;
}

static void HMI_QueueFrame(const char *frame, int length)
{
    uint8_t next_tail;

    HMI_RecoverTimedOutTransfer();
    if ((length <= 0) || (length >= (int)HMI_TX_BUF_SIZE))
    {
        hmi_tx_drop_count++;
        return;
    }

    next_tail = HMI_NextIndex(hmi_tx_tail);
    if (next_tail == hmi_tx_head)
    {
        hmi_tx_drop_count++;
        return;
    }

    memcpy(hmi_tx_queue[hmi_tx_tail], frame, (uint32_t)length);
    hmi_tx_length[hmi_tx_tail] = (uint8_t)length;
    __DMB();
    hmi_tx_tail = next_tail;
    HMI_StartNextFrame();
}

void BSP_UartParse_Init(void)
{
    frame_state = FRAME_WAIT_HEADER;
    data_index = 0U;
    memset(frame_buf, 0, sizeof(frame_buf));
}

UartParseResult BSP_UartParse_ProcessByte(uint8_t byte)
{
    UartParseResult result = {0};

    switch (frame_state)
    {
        case FRAME_WAIT_HEADER:
            if (byte == 0x55U)
            {
                frame_buf[0] = byte;
                frame_state = FRAME_WAIT_CMD;
            }
            break;

        case FRAME_WAIT_CMD:
            if ((byte == 0x01U) || (byte == 0x02U) || (byte == 0x03U) || (byte == 0x04U) ||
                (byte == 0x05U) || (byte == 0x12U) || (byte == 0x13U) || (byte == 0x14U) ||
                (byte == 0x15U) || (byte == 0x16U) || (byte == 0x17U) || (byte == 0x18U) ||
                (byte == 0x19U) || (byte == 0x20U) || (byte == 0x21U) || (byte == 0x22U) ||
                (byte == 0x23U))
            {
                frame_buf[1] = byte;
                data_index = 0U;
                frame_state = FRAME_WAIT_DATA;
            }
            else frame_state = FRAME_WAIT_HEADER;
            break;

        case FRAME_WAIT_DATA:
            frame_buf[2U + data_index] = byte;
            data_index++;
            if (data_index >= 4U) frame_state = FRAME_WAIT_END1;
            break;

        case FRAME_WAIT_END1:
            if (byte == 0x0DU)
            {
                frame_buf[6] = byte;
                frame_state = FRAME_WAIT_END2;
            }
            else frame_state = FRAME_WAIT_HEADER;
            break;

        case FRAME_WAIT_END2:
            if (byte == 0x0AU)
            {
                union { uint8_t bytes[4]; int32_t int_val; } data_conv;
                frame_buf[7] = byte;
                memcpy(data_conv.bytes, &frame_buf[2], sizeof(data_conv.bytes));
                result.cmd_type = frame_buf[1];
                result.parsed_value = data_conv.int_val;
                result.is_frame_complete = 1U;
            }
            frame_state = FRAME_WAIT_HEADER;
            break;

        default:
            frame_state = FRAME_WAIT_HEADER;
            break;
    }
    return result;
}

void HMI_send_string(char* name, char* showdata)
{
    char frame[HMI_TX_BUF_SIZE];
    int length = snprintf(frame, sizeof(frame), "%s=\"%s\"\xff\xff\xff", name, showdata);
    HMI_QueueFrame(frame, length);
}

void HMI_send_number(char* name, int num)
{
    char frame[HMI_TX_BUF_SIZE];
    int length = snprintf(frame, sizeof(frame), "%s=%d\xff\xff\xff", name, num);
    HMI_QueueFrame(frame, length);
}

void HMI_send_float(char* name, float num)
{
    char frame[HMI_TX_BUF_SIZE];
    int length = snprintf(frame, sizeof(frame), "%s=%d\xff\xff\xff", name, (int)(num * 100.0f));
    HMI_QueueFrame(frame, length);
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance != DEBUG_USART) return;

    hmi_tx_head = HMI_NextIndex(hmi_tx_head);
    hmi_tx_busy = 0U;
    HMI_StartNextFrame();
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if ((huart->Instance != DEBUG_USART) || (hmi_tx_busy == 0U)) return;

    hmi_tx_head = HMI_NextIndex(hmi_tx_head);
    hmi_tx_busy = 0U;
    hmi_tx_drop_count++;
    HMI_StartNextFrame();
}
