#ifndef __BSP_PID_H
#define __BSP_PID_H

#include "stm32h7xx.h"

typedef struct
{
    float target_val;
    float actual_val;
    float err;
    float sum_03e;
    float Kp;
    float Ki;
    float Kd;
    float Pt;
    float PT_term;
    float KP_term;
    float Ki_term;
    float Kd_term;
    float integral_term;
    float PI_term;
    float PID_term;
    float err_max;
    float err_min;
    float prev_err;
    float err_change;
    float filter_coeff;
    float disturb_threshold;
    uint8_t is_disturb;
    uint8_t disturb_cnt;
    uint8_t disturb_duration;
    float pi_limit_ratio;
    float integral_limit_coeff;
    float kd_limit;
    float output_limit_coeff;
    float ki_limit_coeff;
    float K_ff_rpm;
    float Kp_rpm;
} _pid;

extern _pid pid;

void PID_param_init(void);
void PID_ResetAdaptiveState(void);
float PID_realize(float target_val, float actual_val);

#endif
