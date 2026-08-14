#include "./control/bsp_control.h"
#include "./control/bsp_control_limits.h"
#include "./pid/bsp_pid.h"

typedef enum
{
    CONTROL_REQUEST_NONE,
    CONTROL_REQUEST_PROFILE,
    CONTROL_REQUEST_TARGET,
    CONTROL_REQUEST_STOP,
    CONTROL_REQUEST_GAIN
} ControlRequestType;

typedef struct
{
    ControlRequestType type;
    WorkMode mode;
    ControlGain gain;
    float value;
} ControlRequest;

static volatile uint8_t request_ready;
static ControlRequest pending_request;
static ControlSnapshot state;
static float previous_output;
static float raw_last_1;
static float raw_last_2;
static float filtered_pull;
static uint8_t filter_initialized;

static void Control_LatchFault(ControlFaultReason reason, uint16_t adc_raw,
                               float raw_pull, WorkMode mode, float target_n)
{
    if (state.fault_latched != 0U) return;

    state.fault_latched = 1U;
    state.fault_reason = reason;
    state.fault_adc_raw = adc_raw;
    state.fault_raw_n = raw_pull;
    state.fault_mode = mode;
    state.fault_target_n = target_n;
}

static float Control_Median3(float a, float b, float c)
{
    float temp;
    if (a > b) { temp = a; a = b; b = temp; }
    if (b > c) { temp = b; b = c; c = temp; }
    if (a > b) { temp = a; a = b; b = temp; }
    return b;
}

static float Control_FilterPull(float raw_value)
{
    float median_value;
    if (filter_initialized == 0U)
    {
        raw_last_1 = raw_value;
        raw_last_2 = raw_value;
        filtered_pull = raw_value;
        filter_initialized = 1U;
        return filtered_pull;
    }
    median_value = Control_Median3(raw_value, raw_last_1, raw_last_2);
    raw_last_2 = raw_last_1;
    raw_last_1 = raw_value;
    filtered_pull += 0.25f * (median_value - filtered_pull);
    return filtered_pull;
}

static float Control_LimitRate(float current, float target)
{
    if (target > current + CONTROL_OUTPUT_STEP) return current + CONTROL_OUTPUT_STEP;
    if (target < current - CONTROL_OUTPUT_STEP) return current - CONTROL_OUTPUT_STEP;
    return target;
}

static void Control_ResetPid(void)
{
    pid_step = 0U;
    PID_ResetAdaptiveState();
    pid.sum_03e = 0.0f;
    pid.err = 0.0f;
    pid.prev_err = 0.0f;
    pid.Kd_term = 0.0f;
    pid.PID_term = 0.0f;
}

static uint8_t Control_IsPidMode(WorkMode mode)
{
    return ((mode == MODE_PID1) || (mode == MODE_PID2)) ? 1U : 0U;
}

/*
 * A climb/hover target change remains on the same tension-control plant.
 * Keep the integral and adaptive states that hold the current rope force,
 * but rebase the discrete derivative so a target step is not treated as a
 * measured-force step. STOP, faults, and direct-torque transitions still
 * use Control_ResetPid().
 */
static void Control_RebasePidForTarget(float target_n)
{
    float error = target_n - state.actual_n;

    if (error > pid.err_max) error = pid.err_max;
    if (error < pid.err_min) error = pid.err_min;
    pid.err = error;
    pid.prev_err = error;
    pid.err_change = 0.0f;
    pid.Kd_term = 0.0f;
    pid_step = 1U;
}

static void Control_Queue(ControlRequest request)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    /* A queued STOP stays dominant until the control ISR consumes it. */
    if (!((request_ready != 0U) &&
          (pending_request.type == CONTROL_REQUEST_STOP) &&
          (request.type != CONTROL_REQUEST_STOP)))
    {
        pending_request = request;
        __DMB();
        request_ready = 1U;
    }
    if (primask == 0U) __enable_irq();
}

static void Control_ApplyRequest(uint16_t adc_raw, float raw_pull)
{
    ControlRequest request;
    if (request_ready == 0U) return;
    request = pending_request;
    request_ready = 0U;

    if (state.fault_latched != 0U) return;
    if (request.type == CONTROL_REQUEST_STOP)
    {
        state.mode = MODE_STOP;
        state.target_n = 0.0f;
        Control_ResetPid();
    }
    else if (request.type == CONTROL_REQUEST_PROFILE)
    {
        if ((request.mode == MODE_DIRECT1) || (request.mode == MODE_DIRECT2))
        {
            if ((request.value < 0.0f) || (request.value > CONTROL_DIRECT_OUTPUT_LIMIT))
                Control_LatchFault(CONTROL_FAULT_DIRECT_REQUEST, adc_raw, raw_pull,
                                   request.mode, request.value);
            else
            {
                state.mode = request.mode;
                direct_torque_output = (int16_t)request.value;
                Control_ResetPid();
            }
        }
        else if ((request.value < 0.0f) || (request.value >= CONTROL_TARGET_LIMIT_N))
        {
            Control_LatchFault(CONTROL_FAULT_TARGET_REQUEST, adc_raw, raw_pull,
                               request.mode, request.value);
        }
        else
        {
            uint8_t pid_to_pid = (Control_IsPidMode(state.mode) != 0U) &&
                                 (Control_IsPidMode(request.mode) != 0U);
            state.mode = request.mode;
            state.target_n = request.value;
            if (pid_to_pid != 0U)
                Control_RebasePidForTarget(request.value);
            else
                Control_ResetPid();
        }
    }
    else if (request.type == CONTROL_REQUEST_TARGET)
    {
        if ((request.value < 0.0f) || (request.value >= CONTROL_TARGET_LIMIT_N))
            Control_LatchFault(CONTROL_FAULT_TARGET_REQUEST, adc_raw, raw_pull,
                               state.mode, request.value);
        else
        {
            state.target_n = request.value;
            if (Control_IsPidMode(state.mode) != 0U)
                Control_RebasePidForTarget(request.value);
        }
    }
    else if (request.type == CONTROL_REQUEST_GAIN)
    {
        if ((request.value < 0.0f) || (request.value > 20.0f)) return;
        if (request.gain == CONTROL_GAIN_KP) pid.Kp = request.value;
        if (request.gain == CONTROL_GAIN_KI) pid.Ki = request.value;
        if (request.gain == CONTROL_GAIN_PT) pid.Pt = request.value;
    }
}

void Control_Init(void)
{
    state.mode = MODE_STOP;
    state.target_n = 0.0f;
    state.actual_n = 0.0f;
    state.output = 0;
    state.fault_latched = 0U;
    state.fault_reason = CONTROL_FAULT_NONE;
    state.fault_adc_raw = 0U;
    state.fault_raw_n = 0.0f;
    state.fault_mode = MODE_STOP;
    state.fault_target_n = 0.0f;
    previous_output = 0.0f;
    filter_initialized = 0U;
    request_ready = 0U;
    control_mode = MODE_STOP;
    target_pull = 0.0f;
    send_value = 0;
    direct_torque_output = 0;
    Control_ResetPid();
}

void Control_RequestProfile(WorkMode mode, float target_n)
{
    ControlRequest request = { CONTROL_REQUEST_PROFILE, mode, CONTROL_GAIN_KP, target_n };
    Control_Queue(request);
}

void Control_RequestMode(WorkMode mode)
{
    float value = state.target_n;
    if ((mode == MODE_DIRECT1) || (mode == MODE_DIRECT2))
        value = (float)direct_torque_output;
    Control_RequestProfile(mode, value);
}

void Control_RequestTarget(float target_n)
{
    ControlRequest request = { CONTROL_REQUEST_TARGET, MODE_STOP, CONTROL_GAIN_KP, target_n };
    Control_Queue(request);
}

void Control_RequestStop(void)
{
    /* The legacy handle adapter sets control_mode before calling this seam. */
    if ((control_mode == MODE_DIRECT1) || (control_mode == MODE_DIRECT2))
    {
        Control_RequestProfile(control_mode, (float)direct_torque_output);
        return;
    }
    Control_RequestEmergencyStop();
}

void Control_RequestEmergencyStop(void)
{
    ControlRequest request = { CONTROL_REQUEST_STOP, MODE_STOP, CONTROL_GAIN_KP, 0.0f };
    Control_Queue(request);
}

void Control_RequestGain(ControlGain gain, float value)
{
    ControlRequest request = { CONTROL_REQUEST_GAIN, MODE_STOP, gain, value };
    Control_Queue(request);
}

int16_t Control_Tick(uint16_t adc_raw, uint32_t time_ms)
{
    float adc_vol = (float)adc_raw * 3.3f / 65536.0f;
    float raw_pull = (adc_vol - 0.01f) * (300.0f / 3.0f);
    float command;

    state.time_ms = time_ms;
    state.adc_raw = adc_raw;
    state.actual_n = Control_FilterPull(raw_pull);
    Control_ApplyRequest(adc_raw, raw_pull);

    if (raw_pull >= CONTROL_TENSION_TRIP_N)
    {
        Control_LatchFault(CONTROL_FAULT_RAW_TENSION, adc_raw, raw_pull,
                           state.mode, state.target_n);
    }
    else if ((state.target_n < 0.0f) || (state.target_n >= CONTROL_TARGET_LIMIT_N))
    {
        Control_LatchFault(CONTROL_FAULT_TARGET_STATE, adc_raw, raw_pull,
                           state.mode, state.target_n);
    }

    if (state.fault_latched != 0U)
    {
        state.mode = MODE_STOP;
        state.target_n = 0.0f;
        direct_torque_output = 0;
        command = 0.0f;
        previous_output = 0.0f;
        Control_ResetPid();
    }
    else if ((state.mode == MODE_PID1) || (state.mode == MODE_PID2))
    {
        command = PID_realize(state.target_n, state.actual_n);
        if (command > CONTROL_OUTPUT_LIMIT) command = CONTROL_OUTPUT_LIMIT;
        if (command < 0.0f) command = 0.0f;
        command = Control_LimitRate(previous_output, command);
        previous_output = command;
    }
    else if ((state.mode == MODE_DIRECT1) || (state.mode == MODE_DIRECT2))
    {
        float direct_command = (float)direct_torque_output;
        Control_ResetPid();
        if (direct_command > CONTROL_DIRECT_OUTPUT_LIMIT)
            direct_command = CONTROL_DIRECT_OUTPUT_LIMIT;
        if (direct_command < 0.0f)
            direct_command = 0.0f;
        command = Control_LimitRate(previous_output, direct_command);
        previous_output = command;
    }
    else
    {
        /* STOP is the only non-output mode; all direct commands are bounded above. */
        state.mode = MODE_STOP;
        /* Keep an admitted target while stopped so TARGET followed by MODE is deterministic.
           STOP itself still clears the target in Control_ApplyRequest(). */
        command = 0.0f;
        previous_output = 0.0f;
        direct_torque_output = 0;
        Control_ResetPid();
    }

    state.output = (int16_t)command;
    state.pid_error = pid.err;
    state.pid_integral = pid.integral_term;
    state.pid_feedback = pid.PI_term;
    control_mode = state.mode;
    target_pull = state.target_n;
    actual_pull = state.actual_n;
    actual_pull_std = state.actual_n;
    send_value = state.output;
    return state.output;
}

void Control_GetSnapshot(ControlSnapshot *snapshot)
{
    /* Telemetry may observe one mixed sample; it must never delay control. */
    *snapshot = state;
}
