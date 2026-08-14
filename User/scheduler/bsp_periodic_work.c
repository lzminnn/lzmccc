#include "./scheduler/bsp_periodic_work.h"

#define CONTROL_TICK_MS       20U
#define HMI_PERIOD_MS         1000U
#define LOG_PERIOD_MS         200U
/* Read-only USART2 telemetry is attempted at the 20 ms control cadence.
 * A busy transmitter drops its frame in the foreground and never delays TIM6. */
#define DEBUG_PERIOD_MS       20U

static uint32_t elapsed_ms;
static uint16_t hmi_elapsed_ms;
static uint16_t log_elapsed_ms;
static uint16_t debug_elapsed_ms;
static volatile uint8_t hmi_due;
static volatile uint8_t log_due;
static volatile uint8_t debug_due;

void PeriodicWork_Init(void)
{
    elapsed_ms = 0U;
    hmi_elapsed_ms = 0U;
    log_elapsed_ms = 0U;
    debug_elapsed_ms = 0U;
    hmi_due = 0U;
    log_due = 0U;
    debug_due = 0U;
}

void PeriodicWork_OnControlTick(void)
{
    elapsed_ms += CONTROL_TICK_MS;
    hmi_elapsed_ms += CONTROL_TICK_MS;
    log_elapsed_ms += CONTROL_TICK_MS;
    debug_elapsed_ms += CONTROL_TICK_MS;
    if (hmi_elapsed_ms >= HMI_PERIOD_MS) { hmi_elapsed_ms = 0U; hmi_due = 1U; }
    if (log_elapsed_ms >= LOG_PERIOD_MS) { log_elapsed_ms = 0U; log_due = 1U; }
    if (debug_elapsed_ms >= DEBUG_PERIOD_MS) { debug_elapsed_ms = 0U; debug_due = 1U; }
}

uint8_t PeriodicWork_TakeHmiDue(void) { uint8_t due = hmi_due; hmi_due = 0U; return due; }
uint8_t PeriodicWork_TakeLogDue(void) { uint8_t due = log_due; log_due = 0U; return due; }
uint8_t PeriodicWork_TakeDebugDue(void) { uint8_t due = debug_due; debug_due = 0U; return due; }
uint32_t PeriodicWork_GetTimeMs(void) { return elapsed_ms; }
