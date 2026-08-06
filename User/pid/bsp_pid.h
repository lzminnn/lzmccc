#include "./pid/bsp_pid.h"

_pid pid;

/* Active Simulink controller: discrete PI plus an external feedforward sum. */
#define PID_SAMPLE_TIME_S  (0.02f)

void PID_param_init(void)
{
    pid.target_val = 0.0f;
    pid.actual_val = 0.0f;
    pid.err = 0.0f;
    pid.sum_03e = 0.0f;
    /* Kp/Ki map to Simulink Kpw/Kiw. Keep established hardware tuning. */
    pid.Kp = 1.0f;
    pid.Ki = 4.0f;
    pid.Kd = 0.0f;
    pid.Pt = 5.0f;
    pid.err_max = 50.0f;
    pid.err_min = -20.0f;
    pid.prev_err = 0.0f;
    pid.integral_limit_coeff = 10.0f;
    pid.output_limit_coeff = 30.0f;
    pid.ki_limit_coeff = 30.0f;
    pid.PT_term = 0.0f;
    pid.KP_term = 0.0f;
    pid.Ki_term = 0.0f;
    pid.integral_term = 0.0f;
    pid.PI_term = 0.0f;
    pid.PID_term = 0.0f;
    pid.Kd_term = 0.0f;
    pid.K_ff_rpm = 0.0f;
    pid.Kp_rpm = 0.0f;
}

float PID_realize(float target_val, float actual_val)
{
    float feedback_limit;
    float integral_state_limit;
    float p_term;
    float i_term;
    float pi_term;
    float feedforward_term;
    float output;
    uint8_t allow_integral = 1U;

    pid.target_val = target_val;
    pid.actual_val = actual_val;
    if (target_val <= 0.0f)
    {
        pid.err = 0.0f;
        pid.sum_03e = 0.0f;
    }
    else
    {
        pid.err = target_val - actual_val;
        if (pid.err > pid.err_max) pid.err = pid.err_max;
        if (pid.err < pid.err_min) pid.err = pid.err_min;
    }

    feedback_limit = 10.0f * target_val;
    if (feedback_limit < 30.0f) feedback_limit = 30.0f;
    if ((pid.PID_term >= feedback_limit) && (pid.err > 0.0f)) allow_integral = 0U;
    if ((pid.PID_term <= -feedback_limit) && (pid.err < 0.0f)) allow_integral = 0U;
    if ((target_val > 0.0f) && (allow_integral != 0U))
        pid.sum_03e += PID_SAMPLE_TIME_S * pid.err;

    integral_state_limit = pid.integral_limit_coeff * target_val;
    if (pid.sum_03e > integral_state_limit) pid.sum_03e = integral_state_limit;
    if (pid.sum_03e < -integral_state_limit) pid.sum_03e = -integral_state_limit;

    p_term = pid.Kp * pid.err;
    if (p_term > 5.0f * target_val) p_term = 5.0f * target_val;
    if (p_term < -5.0f * target_val) p_term = -5.0f * target_val;
    i_term = pid.Ki * pid.sum_03e;
    if (i_term > target_val * pid.ki_limit_coeff) i_term = target_val * pid.ki_limit_coeff;
    if (i_term < -target_val * pid.ki_limit_coeff) i_term = -target_val * pid.ki_limit_coeff;

    pi_term = p_term + i_term;
    if (pi_term > feedback_limit) pi_term = feedback_limit;
    if (pi_term < -feedback_limit) pi_term = -feedback_limit;

    /* PT is deliberately outside the PI block, matching the active model. */
    feedforward_term = pid.Pt * target_val;
    if (feedforward_term < 0.0f) feedforward_term = 0.0f;
    output = feedforward_term + pi_term;
    if (output > target_val * pid.output_limit_coeff)
        output = target_val * pid.output_limit_coeff;
    if (output < 0.0f) output = 0.0f;

    pid.PT_term = feedforward_term;
    pid.KP_term = p_term;
    pid.Ki_term = i_term;
    pid.integral_term = pid.sum_03e;
    pid.PI_term = pi_term;
    pid.PID_term = pi_term;
    pid.Kd_term = 0.0f;
    pid.prev_err = pid.err;
    return output;
}
