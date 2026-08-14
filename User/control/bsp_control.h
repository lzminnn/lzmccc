#ifndef __BSP_CONTROL_H
#define __BSP_CONTROL_H

#include "stm32h7xx.h"
#include "main.h"

typedef enum
{
    CONTROL_FAULT_NONE = 0,
    CONTROL_FAULT_RAW_TENSION,
    CONTROL_FAULT_TARGET_REQUEST,
    CONTROL_FAULT_DIRECT_REQUEST,
    CONTROL_FAULT_TARGET_STATE
} ControlFaultReason;

typedef struct
{
    uint32_t time_ms;
    uint16_t adc_raw;
    float target_n;
    float actual_n;
    int16_t output;
    WorkMode mode;
    uint8_t fault_latched;
    ControlFaultReason fault_reason;
    uint16_t fault_adc_raw;
    float fault_raw_n;
    WorkMode fault_mode;
    float fault_target_n;
    float pid_error;
    float pid_integral;
    float pid_feedback;
} ControlSnapshot;

typedef enum
{
    CONTROL_GAIN_KP,
    CONTROL_GAIN_KI,
    CONTROL_GAIN_PT
} ControlGain;

void Control_Init(void);
void Control_RequestProfile(WorkMode mode, float target_n);
void Control_RequestMode(WorkMode mode);
void Control_RequestTarget(float target_n);
void Control_RequestStop(void);
void Control_RequestEmergencyStop(void);
void Control_RequestGain(ControlGain gain, float value);
int16_t Control_Tick(uint16_t adc_raw, uint32_t time_ms);
void Control_GetSnapshot(ControlSnapshot *snapshot);

#endif
