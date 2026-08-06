#include "./tim/bsp_basic_tim.h"
#include "./adc/bsp_adc.h"
#include "./can/bsp_can.h"
#include "./control/bsp_control.h"
#include "./scheduler/bsp_periodic_work.h"
#include "./handle/bsp_handle.h"

TIM_HandleTypeDef TIM_Base;
extern __IO uint16_t ADC_ConvertedValue;

static void TIMx_NVIC_Configuration(void)
{
    HAL_NVIC_SetPriority(BASIC_TIM_IRQn, 0, 1);
    HAL_NVIC_EnableIRQ(BASIC_TIM_IRQn);
}

static void TIMx_Configuration(void)
{
    BASIC_TIM_CLK_ENABLE();
    TIM_Base.Instance = BASIC_TIM;
    TIM_Base.Init.Prescaler = 23999;
    TIM_Base.Init.Period = 199;
    HAL_TIM_Base_Init(&TIM_Base);
    HAL_TIM_Base_Start_IT(&TIM_Base);
}

void TIM_Basic_Init(void)
{
    TIMx_Configuration();
    TIMx_NVIC_Configuration();
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    uint16_t latest_adc;
    int16_t output;

    if (htim->Instance != TIM6) return;

    SCB_InvalidateDCache_by_Addr((uint32_t *)&ADC_ConvertedValue, sizeof(ADC_ConvertedValue));
    latest_adc = ADC_ConvertedValue;

    PeriodicWork_OnControlTick();
    output = Control_Tick(latest_adc, PeriodicWork_GetTimeMs());
    CAN_Send_TorqueControl_Ext(0, output, 1);

    /* Existing handle debouncing remains at the 20 ms control cadence. */
    Handle_Scan();
}
