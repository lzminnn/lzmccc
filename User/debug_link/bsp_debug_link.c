#include "./debug_link/bsp_debug_link.h"
#include "./control/bsp_control.h"
#include "./control/bsp_control_limits.h"
#include "./pid/bsp_pid.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define DEBUG_LINK_LINE_SIZE       64U
#define DEBUG_LINK_TX_SIZE         192U

static UART_HandleTypeDef debug_link_uart;
static char rx_line[DEBUG_LINK_LINE_SIZE];
static uint8_t rx_length;
static char tx_buffer[DEBUG_LINK_TX_SIZE];
static volatile uint16_t tx_length;
static volatile uint16_t tx_index;
static uint8_t debug_link_ready;
static void DebugLink_ParseLine(void)
{
    char *end;
    float value;

    if (strcmp(rx_line, "STAT?") == 0) DebugLink_RequestTelemetry();
    else if (strcmp(rx_line, "STOP") == 0) Control_RequestEmergencyStop();
    else if (strcmp(rx_line, "MODE PID1") == 0) Control_RequestMode(MODE_PID1);
    else if (strcmp(rx_line, "MODE PID2") == 0) Control_RequestMode(MODE_PID2);
    else if (strncmp(rx_line, "TARGET ", 7U) == 0)
    {
        value = strtof(&rx_line[7], &end);
        if ((*end == '\0') && (value >= 0.0f) && (value < CONTROL_TARGET_LIMIT_N)) Control_RequestTarget(value);
    }
    else if (strncmp(rx_line, "KP ", 3U) == 0)
    {
        value = strtof(&rx_line[3], &end);
        if ((*end == '\0') && (value >= 0.0f) && (value <= 20.0f)) Control_RequestGain(CONTROL_GAIN_KP, value);
    }
    else if (strncmp(rx_line, "KI ", 3U) == 0)
    {
        value = strtof(&rx_line[3], &end);
        if ((*end == '\0') && (value >= 0.0f) && (value <= 20.0f)) Control_RequestGain(CONTROL_GAIN_KI, value);
    }
    else if (strncmp(rx_line, "PT ", 3U) == 0)
    {
        value = strtof(&rx_line[3], &end);
        if ((*end == '\0') && (value >= 0.0f) && (value <= 20.0f)) Control_RequestGain(CONTROL_GAIN_PT, value);
    }
}

static void DebugLink_BuildTelemetry(void)
{
    int length;
    ControlSnapshot snapshot;
    if (tx_index != tx_length) return;
    Control_GetSnapshot(&snapshot);
    length = sprintf(tx_buffer, "TLM,%lu,%u,%.2f,%.2f,%u,%d,%.3f,%.3f,%.3f,%u,%u,%u,%.2f,%u,%.2f,%.3f,%.3f,%.3f\r\n",
        (unsigned long)snapshot.time_ms, (unsigned int)snapshot.mode, snapshot.target_n, snapshot.actual_n,
        (unsigned int)snapshot.adc_raw, (int)snapshot.output, snapshot.pid_error,
        snapshot.pid_integral, snapshot.pid_feedback, (unsigned int)snapshot.fault_latched,
        (unsigned int)snapshot.fault_reason, (unsigned int)snapshot.fault_adc_raw,
        snapshot.fault_raw_n, (unsigned int)snapshot.fault_mode, snapshot.fault_target_n,
        pid.Kp, pid.Ki, pid.Kd);
    if ((length > 0) && ((uint16_t)length < sizeof(tx_buffer)))
    {
        tx_length = (uint16_t)length;
        tx_index = 0U;
    }
}

void DebugLink_Init(void)
{
    GPIO_InitTypeDef gpio = {0};
    RCC_PeriphCLKInitTypeDef periph_clock = {0};

    periph_clock.PeriphClockSelection = DEBUG_LINK_RCC_PERIPHCLK;
    periph_clock.Usart234578ClockSelection = DEBUG_LINK_RCC_CLOCK_SOURCE;
    if (HAL_RCCEx_PeriphCLKConfig(&periph_clock) != HAL_OK) return;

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
    if (HAL_UART_Init(&debug_link_uart) != HAL_OK) return;

    debug_link_ready = 1U;
}

void DebugLink_Process(void)
{
    uint8_t byte;
    if (debug_link_ready == 0U) return;
    if (__HAL_UART_GET_FLAG(&debug_link_uart, UART_FLAG_ORE) != RESET)
    {
        __HAL_UART_CLEAR_OREFLAG(&debug_link_uart);
    }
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
    if ((tx_index < tx_length) && (__HAL_UART_GET_FLAG(&debug_link_uart, UART_FLAG_TXE) != RESET))
        DEBUG_LINK_USART->TDR = (uint8_t)tx_buffer[tx_index++];
}

void DebugLink_RequestTelemetry(void)
{
    if (debug_link_ready == 0U) return;
    DebugLink_BuildTelemetry();
}
