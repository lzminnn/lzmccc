#include "./debug_link/bsp_debug_link.h"
#include "./pid/bsp_pid.h"
#include "main.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define DEBUG_LINK_LINE_SIZE       64U
#define DEBUG_LINK_TX_SIZE         192U
#define DEBUG_LINK_TELEMETRY_MS    100U

static UART_HandleTypeDef debug_link_uart;
static char rx_line[DEBUG_LINK_LINE_SIZE];
static uint8_t rx_length;
static char tx_buffer[DEBUG_LINK_TX_SIZE];
static volatile uint16_t tx_length;
static volatile uint16_t tx_index;
static uint32_t last_telemetry_ms;
static DebugLinkCommand pending_command;
static volatile uint8_t pending_command_valid;

static void DebugLink_QueueCommand(DebugLinkCommandType type, float value)
{
    if (pending_command_valid == 0U)
    {
        pending_command.type = type;
        pending_command.value = value;
        pending_command_valid = 1U;
    }
}

static void DebugLink_ParseLine(void)
{
    char *end;
    float value;

    if (strcmp(rx_line, "STAT?") == 0) last_telemetry_ms = 0U;
    else if (strcmp(rx_line, "STOP") == 0) DebugLink_QueueCommand(DEBUG_LINK_CMD_STOP, 0.0f);
    else if (strcmp(rx_line, "MODE PID1") == 0) DebugLink_QueueCommand(DEBUG_LINK_CMD_PID1, 0.0f);
    else if (strcmp(rx_line, "MODE PID2") == 0) DebugLink_QueueCommand(DEBUG_LINK_CMD_PID2, 0.0f);
    else if (strncmp(rx_line, "TARGET ", 7U) == 0)
    {
        value = strtof(&rx_line[7], &end);
        if ((*end == '\0') && (value >= 0.0f) && (value <= CONTROL_TARGET_LIMIT_N)) DebugLink_QueueCommand(DEBUG_LINK_CMD_TARGET, value);
    }
    else if (strncmp(rx_line, "KP ", 3U) == 0)
    {
        value = strtof(&rx_line[3], &end);
        if ((*end == '\0') && (value >= 0.0f) && (value <= 20.0f)) DebugLink_QueueCommand(DEBUG_LINK_CMD_KP, value);
    }
    else if (strncmp(rx_line, "KI ", 3U) == 0)
    {
        value = strtof(&rx_line[3], &end);
        if ((*end == '\0') && (value >= 0.0f) && (value <= 20.0f)) DebugLink_QueueCommand(DEBUG_LINK_CMD_KI, value);
    }
    else if (strncmp(rx_line, "PT ", 3U) == 0)
    {
        value = strtof(&rx_line[3], &end);
        if ((*end == '\0') && (value >= 0.0f) && (value <= 20.0f)) DebugLink_QueueCommand(DEBUG_LINK_CMD_PT, value);
    }
}

static void DebugLink_BuildTelemetry(void)
{
    int length;
    if (tx_index != tx_length) return;
    length = snprintf(tx_buffer, sizeof(tx_buffer), "TLM,%lu,%u,%.2f,%.2f,%u,%d,%.3f,%.3f,%.3f,%u\r\n",
        (unsigned long)log_time_ms, (unsigned int)control_mode, target_pull, actual_pull,
        (unsigned int)Control_GetLatestAdc(), (int)send_value, pid.err, pid.integral_term,
        pid.PI_term, (unsigned int)Control_IsTensionFaultLatched());
    if ((length > 0) && ((uint16_t)length < sizeof(tx_buffer)))
    {
        tx_length = (uint16_t)length;
        tx_index = 0U;
    }
}

void DebugLink_Init(void)
{
    GPIO_InitTypeDef gpio = {0};
    DEBUG_LINK_GPIO_CLK_ENABLE();
    DEBUG_LINK_USART_CLK_ENABLE();
    gpio.Pin = DEBUG_LINK_TX_PIN | DEBUG_LINK_RX_PIN;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    gpio.Alternate = DEBUG_LINK_GPIO_AF;
    HAL_GPIO_Init(DEBUG_LINK_GPIO_PORT, &gpio);
    debug_link_uart.Instance = DEBUG_LINK_USART;
    debug_link_uart.Init.BaudRate = DEBUG_LINK_BAUDRATE;
    debug_link_uart.Init.WordLength = UART_WORDLENGTH_8B;
    debug_link_uart.Init.StopBits = UART_STOPBITS_1;
    debug_link_uart.Init.Parity = UART_PARITY_NONE;
    debug_link_uart.Init.Mode = UART_MODE_TX_RX;
    debug_link_uart.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    debug_link_uart.Init.OverSampling = UART_OVERSAMPLING_16;
    debug_link_uart.Init.OneBitSampling = UART_ONEBIT_SAMPLING_DISABLED;
    debug_link_uart.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
    (void)HAL_UART_Init(&debug_link_uart);
}

void DebugLink_Process(void)
{
    uint8_t byte;
    while (__HAL_UART_GET_FLAG(&debug_link_uart, UART_FLAG_RXNE) != RESET)
    {
        byte = (uint8_t)(DEBUG_LINK_USART->RDR & 0xFFU);
        if ((byte == '\r') || (byte == '\n'))
        {
            if (rx_length > 0U) { rx_line[rx_length] = '\0'; DebugLink_ParseLine(); rx_length = 0U; }
        }
        else if ((byte >= 0x20U) && (byte <= 0x7EU))
        {
            if (rx_length < (DEBUG_LINK_LINE_SIZE - 1U)) rx_line[rx_length++] = (char)byte;
            else rx_length = 0U;
        }
    }
    if ((log_time_ms - last_telemetry_ms) >= DEBUG_LINK_TELEMETRY_MS)
    {
        last_telemetry_ms = log_time_ms;
        DebugLink_BuildTelemetry();
    }
    if ((tx_index < tx_length) && (__HAL_UART_GET_FLAG(&debug_link_uart, UART_FLAG_TXE) != RESET))
        DEBUG_LINK_USART->TDR = (uint8_t)tx_buffer[tx_index++];
}

uint8_t DebugLink_TakeCommand(DebugLinkCommand *command)
{
    if (pending_command_valid == 0U) return 0U;
    *command = pending_command;
    pending_command_valid = 0U;
    return 1U;
}
