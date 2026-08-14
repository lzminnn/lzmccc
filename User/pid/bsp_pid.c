#include "./pid/bsp_pid.h"
#include <math.h>

_pid pid;

/* TIM6 calls the controller every 20 ms. */
#define PID_SAMPLE_TIME_S              (0.02f)

/* Valid physical scheduling range.  These are force values in N, not model values. */
#define PID_TARGET_MAX_N               (25.0f)
#define PID_RBF_NODE_COUNT             (4U)
#define PID_BASE_RBF_NODE_COUNT        (3U)
#define PID_FUZZY_SET_COUNT            (7U)

/* Fallback before a valid target has been received. */
#define PID_BASE_KP                    (1.10f)
#define PID_BASE_KI                    (4.0f)
#define PID_BASE_KD                    (2.10f)
#define PID_REFERENCE_PT               (5.0f)

/*
 * Bench diagnostic build: hold the recovered original PID at its fixed
 * baseline while retaining the complete control-safety path outside this
 * module.  Set to 0 only after fixed-PID A/B data has been reviewed.
 */
#define PID_DIAGNOSTIC_FIXED_BASELINE   (0U)

/*
 * Feedforward-removal diagnostic. Keep the same total PID-mode command
 * headroom that the reference Pt=5 path had, but require feedback to provide
 * it. PT gain requests are overridden while this diagnostic is active.
 */
#define PID_DIAGNOSTIC_ZERO_PT          (1U)

#if (PID_DIAGNOSTIC_ZERO_PT != 0U)
#define PID_BASE_PT                    (0.0f)
#else
#define PID_BASE_PT                    PID_REFERENCE_PT
#endif

/* Absolute adaptive envelope. Final motor-command safeguards stay external. */
#define PID_KP_MIN                     (0.80f)
#define PID_KP_MAX                     (1.40f)
#define PID_KI_MIN                     (3.60f)
#define PID_KI_MAX                     (4.40f)
#define PID_KD_MIN                     (1.60f)
#define PID_KD_MAX                     (2.60f)

/* Expand only the transient fuzzy authority; keep the settled loop conservative. */
#define PID_STEADY_ERROR_N             (0.50f)
#define PID_TRANSIENT_ERROR_N          (1.00f)
#define PID_TRANSIENT_KP_UP_SCALE      (2.50f) /* RBF span: up to about +25%. */
#define PID_TRANSIENT_KP_DOWN_SCALE    (1.50f) /* RBF span: up to about -15%. */
#define PID_TRANSIENT_KI_SCALE         (1.60f) /* RBF span: up to about +/-8%. */
#define PID_TRANSIENT_KD_UP_SCALE      (1.67f) /* RBF span: up to about +20%. */
#define PID_TRANSIENT_KD_DOWN_SCALE    (1.25f) /* RBF span: up to about -15%. */

/* Smooth parameter transitions so sensor noise cannot jump a gain in one tick. */
#define PID_KP_CHANGE_PER_TICK         (0.010f)
#define PID_KI_CHANGE_PER_TICK         (0.040f)
#define PID_KD_CHANGE_PER_TICK         (0.020f)

static uint8_t rbf_initialized;
static uint8_t base_rbf_initialized;
static uint8_t fuzzy_initialized;
/* Volatile keeps the production adaptive implementation compiled for a
 * warning-free diagnostic build; it is never writable through a command path. */
static volatile uint8_t pid_diagnostic_fixed_baseline = PID_DIAGNOSTIC_FIXED_BASELINE;
static float rbf_weights[5][PID_RBF_NODE_COUNT];
static float base_rbf_weights[3][PID_BASE_RBF_NODE_COUNT];
static float fuzzy_error_last;
static float fuzzy_error_peak;
static float fuzzy_kp;
static float fuzzy_ki;
static float fuzzy_kd;

static float PID_Sat(float value, float minimum, float maximum)
{
    if (value > maximum) return maximum;
    if (value < minimum) return minimum;
    return value;
}

static float PID_Max(float a, float b)
{
    return (a > b) ? a : b;
}

static float PID_Min(float a, float b)
{
    return (a < b) ? a : b;
}

static uint8_t PID_IsFinite(float value)
{
    return ((value == value) && (value < 3.4e38f) && (value > -3.4e38f)) ? 1U : 0U;
}

static float PID_LimitChange(float current, float target, float maximum_change)
{
    if (target > current + maximum_change) return current + maximum_change;
    if (target < current - maximum_change) return current - maximum_change;
    return target;
}

static float PID_FeedbackLimit(float target_n)
{
    float limit = 10.0f * target_n;

    if (limit < 30.0f) limit = 30.0f;
#if (PID_DIAGNOSTIC_ZERO_PT != 0U)
    /* Preserve the reference Pt=5 total command headroom without feedforward. */
    limit += PID_REFERENCE_PT * target_n;
#endif
    return limit;
}

/*
 * The RBF interpolation machinery comes from the simulation method, but its
 * centres and outputs are expressed entirely in physical N-domain quantities.
 */
static void PID_RbfSolve(const float output_at_nodes[PID_RBF_NODE_COUNT],
                         float weights[PID_RBF_NODE_COUNT])
{
    static const float centres[PID_RBF_NODE_COUNT] = {2.5f, 8.0f, 15.0f, 22.0f};
    const float sigma = 4.5f;
    float augmented[PID_RBF_NODE_COUNT][PID_RBF_NODE_COUNT + 1U];
    float pivot_value;
    float factor;
    float temp;
    uint8_t i;
    uint8_t j;
    uint8_t k;
    uint8_t pivot;

    for (i = 0U; i < PID_RBF_NODE_COUNT; ++i)
    {
        for (j = 0U; j < PID_RBF_NODE_COUNT; ++j)
        {
            temp = centres[i] - centres[j];
            augmented[i][j] = expf(-(temp * temp) / (2.0f * sigma * sigma));
        }
        augmented[i][PID_RBF_NODE_COUNT] = output_at_nodes[i];
    }

    for (k = 0U; k < PID_RBF_NODE_COUNT; ++k)
    {
        pivot = k;
        pivot_value = fabsf(augmented[k][k]);
        for (i = (uint8_t)(k + 1U); i < PID_RBF_NODE_COUNT; ++i)
        {
            if (fabsf(augmented[i][k]) > pivot_value)
            {
                pivot = i;
                pivot_value = fabsf(augmented[i][k]);
            }
        }
        if (pivot_value < 1.0e-6f)
        {
            for (i = 0U; i < PID_RBF_NODE_COUNT; ++i) weights[i] = 0.0f;
            return;
        }
        if (pivot != k)
        {
            for (j = k; j <= PID_RBF_NODE_COUNT; ++j)
            {
                temp = augmented[k][j];
                augmented[k][j] = augmented[pivot][j];
                augmented[pivot][j] = temp;
            }
        }
        temp = augmented[k][k];
        for (j = k; j <= PID_RBF_NODE_COUNT; ++j) augmented[k][j] /= temp;
        for (i = 0U; i < PID_RBF_NODE_COUNT; ++i)
        {
            if (i == k) continue;
            factor = augmented[i][k];
            for (j = k; j <= PID_RBF_NODE_COUNT; ++j)
                augmented[i][j] -= factor * augmented[k][j];
        }
    }
    for (i = 0U; i < PID_RBF_NODE_COUNT; ++i) weights[i] = augmented[i][PID_RBF_NODE_COUNT];
}

static void PID_RbfInit(void)
{
    /* e-domain, de-domain, Kp/Ki/Kd correction spans at 2.5/8/15/22 N. */
    static const float node_outputs[5][PID_RBF_NODE_COUNT] =
    {
        {1.2f, 1.8f, 2.5f, 3.2f},
        {0.20f, 0.30f, 0.40f, 0.50f},
        {0.10f, 0.10f, 0.08f, 0.08f},
        {0.05f, 0.05f, 0.04f, 0.04f},
        {0.12f, 0.12f, 0.10f, 0.10f}
    };
    uint8_t i;

    if (rbf_initialized != 0U) return;
    for (i = 0U; i < 5U; ++i) PID_RbfSolve(node_outputs[i], rbf_weights[i]);
    rbf_initialized = 1U;
}

/*
 * Calibrated physical-force base gains.  The base RBF is deliberately held at
 * its nearest validated endpoint outside 10...20 N; it must never extrapolate
 * a higher or lower gain from an untested operating point.
 */
static void PID_BaseRbfSolve(const float output_at_nodes[PID_BASE_RBF_NODE_COUNT],
                             float weights[PID_BASE_RBF_NODE_COUNT])
{
    static const float centres[PID_BASE_RBF_NODE_COUNT] = {10.0f, 15.0f, 20.0f};
    const float sigma = 4.5f;
    float augmented[PID_BASE_RBF_NODE_COUNT][PID_BASE_RBF_NODE_COUNT + 1U];
    float pivot_value;
    float factor;
    float temp;
    uint8_t i;
    uint8_t j;
    uint8_t k;
    uint8_t pivot;

    for (i = 0U; i < PID_BASE_RBF_NODE_COUNT; ++i)
    {
        for (j = 0U; j < PID_BASE_RBF_NODE_COUNT; ++j)
        {
            temp = centres[i] - centres[j];
            augmented[i][j] = expf(-(temp * temp) / (2.0f * sigma * sigma));
        }
        augmented[i][PID_BASE_RBF_NODE_COUNT] = output_at_nodes[i];
    }

    for (k = 0U; k < PID_BASE_RBF_NODE_COUNT; ++k)
    {
        pivot = k;
        pivot_value = fabsf(augmented[k][k]);
        for (i = (uint8_t)(k + 1U); i < PID_BASE_RBF_NODE_COUNT; ++i)
        {
            if (fabsf(augmented[i][k]) > pivot_value)
            {
                pivot = i;
                pivot_value = fabsf(augmented[i][k]);
            }
        }
        if (pivot_value < 1.0e-6f)
        {
            for (i = 0U; i < PID_BASE_RBF_NODE_COUNT; ++i) weights[i] = 0.0f;
            return;
        }
        if (pivot != k)
        {
            for (j = k; j <= PID_BASE_RBF_NODE_COUNT; ++j)
            {
                temp = augmented[k][j];
                augmented[k][j] = augmented[pivot][j];
                augmented[pivot][j] = temp;
            }
        }
        temp = augmented[k][k];
        for (j = k; j <= PID_BASE_RBF_NODE_COUNT; ++j) augmented[k][j] /= temp;
        for (i = 0U; i < PID_BASE_RBF_NODE_COUNT; ++i)
        {
            if (i == k) continue;
            factor = augmented[i][k];
            for (j = k; j <= PID_BASE_RBF_NODE_COUNT; ++j)
                augmented[i][j] -= factor * augmented[k][j];
        }
    }
    for (i = 0U; i < PID_BASE_RBF_NODE_COUNT; ++i)
        weights[i] = augmented[i][PID_BASE_RBF_NODE_COUNT];
}

static void PID_BaseRbfInit(void)
{
    /* 10 N: recovered original calibration; 15/20 N: verified bench calibration. */
    static const float node_outputs[3][PID_BASE_RBF_NODE_COUNT] =
    {
        {1.00f, 1.10f, 1.10f},
        {4.00f, 4.00f, 4.00f},
        {2.00f, 2.10f, 2.10f}
    };
    uint8_t i;

    if (base_rbf_initialized != 0U) return;
    for (i = 0U; i < 3U; ++i) PID_BaseRbfSolve(node_outputs[i], base_rbf_weights[i]);
    base_rbf_initialized = 1U;
}

static void PID_BaseRbfSchedule(float target_n, float *kp0, float *ki0, float *kd0)
{
    static const float centres[PID_BASE_RBF_NODE_COUNT] = {10.0f, 15.0f, 20.0f};
    const float sigma = 4.5f;
    float basis[PID_BASE_RBF_NODE_COUNT];
    float delta;
    uint8_t i;
    uint8_t j;

    PID_BaseRbfInit();
    target_n = PID_Sat(target_n, 10.0f, 20.0f);
    for (j = 0U; j < PID_BASE_RBF_NODE_COUNT; ++j)
    {
        delta = target_n - centres[j];
        basis[j] = expf(-(delta * delta) / (2.0f * sigma * sigma));
    }

    *kp0 = 0.0f;
    *ki0 = 0.0f;
    *kd0 = 0.0f;
    for (i = 0U; i < PID_BASE_RBF_NODE_COUNT; ++i)
    {
        *kp0 += basis[i] * base_rbf_weights[0][i];
        *ki0 += basis[i] * base_rbf_weights[1][i];
        *kd0 += basis[i] * base_rbf_weights[2][i];
    }

    /* Bound interpolation to measured node values as well as the global envelope. */
    *kp0 = PID_Sat(*kp0, 1.00f, 1.10f);
    *ki0 = PID_Sat(*ki0, 4.00f, 4.00f);
    *kd0 = PID_Sat(*kd0, 2.00f, 2.10f);
}

static void PID_RbfSchedule(float target_n, float *e0, float *ec0,
                            float *kp_span, float *ki_span, float *kd_span)
{
    static const float centres[PID_RBF_NODE_COUNT] = {2.5f, 8.0f, 15.0f, 22.0f};
    const float sigma = 4.5f;
    float basis[PID_RBF_NODE_COUNT];
    float delta;
    uint8_t i;
    uint8_t j;

    PID_RbfInit();
    target_n = PID_Sat(target_n, 0.0f, PID_TARGET_MAX_N);
    for (j = 0U; j < PID_RBF_NODE_COUNT; ++j)
    {
        delta = target_n - centres[j];
        basis[j] = expf(-(delta * delta) / (2.0f * sigma * sigma));
    }

    *e0 = 0.0f;
    *ec0 = 0.0f;
    *kp_span = 0.0f;
    *ki_span = 0.0f;
    *kd_span = 0.0f;
    for (i = 0U; i < PID_RBF_NODE_COUNT; ++i)
    {
        *e0 += basis[i] * rbf_weights[0][i];
        *ec0 += basis[i] * rbf_weights[1][i];
        *kp_span += basis[i] * rbf_weights[2][i];
        *ki_span += basis[i] * rbf_weights[3][i];
        *kd_span += basis[i] * rbf_weights[4][i];
    }

    *e0 = PID_Sat(*e0, 0.8f, 4.0f);
    *ec0 = PID_Sat(*ec0, 0.12f, 0.70f);
    *kp_span = PID_Sat(*kp_span, 0.04f, 0.12f);
    *ki_span = PID_Sat(*ki_span, 0.02f, 0.06f);
    *kd_span = PID_Sat(*kd_span, 0.06f, 0.14f);
}

static float PID_TriangularMembership(float value, float centre)
{
    const float width = 1.0f / 3.0f;
    float distance = fabsf(value - centre);
    if (distance >= width) return 0.0f;
    return 1.0f - distance / width;
}

static void PID_FuzzyRules(float en, float ecn, float *qp, float *qi, float *qd)
{
    static const float rule_p[PID_FUZZY_SET_COUNT][PID_FUZZY_SET_COUNT] =
    {
        {3, 3, 2, 1, 0, -1, -2}, {3, 2, 2, 1, 0, -1, -2},
        {2, 2, 1, 1, 0, -1, -1}, {1, 1, 1, 0, -1, -1, -1},
        {1, 1, 0, -1, -1, -2, -2}, {2, 1, 0, -1, -2, -2, -3},
        {2, 1, 0, -1, -2, -3, -3}
    };
    static const float rule_i[PID_FUZZY_SET_COUNT][PID_FUZZY_SET_COUNT] =
    {
        {-2, -2, -1, -1, 0, 0, 0}, {-2, -1, -1, 0, 0, 0, 1},
        {-1, -1, 0, 0, 1, 1, 1}, {-1, 0, 0, 1, 1, 0, 0},
        {1, 1, 1, 0, 0, -1, -1}, {1, 1, 0, 0, -1, -1, -2},
        {0, 0, 0, -1, -1, -2, -2}
    };
    static const float rule_d[PID_FUZZY_SET_COUNT][PID_FUZZY_SET_COUNT] =
    {
        {3, 3, 2, 2, 1, 0, 0}, {3, 2, 2, 1, 1, 0, 0},
        {2, 2, 1, 1, 0, 0, 1}, {2, 1, 1, 0, 1, 1, 2},
        {1, 0, 0, 1, 1, 2, 2}, {0, 0, 1, 1, 2, 2, 3},
        {0, 0, 1, 2, 2, 3, 3}
    };
    static const float centres[PID_FUZZY_SET_COUNT] =
        {-1.0f, -2.0f / 3.0f, -1.0f / 3.0f, 0.0f,
          1.0f / 3.0f, 2.0f / 3.0f, 1.0f};
    float mu_e[PID_FUZZY_SET_COUNT];
    float mu_ec[PID_FUZZY_SET_COUNT];
    float sum_w = 0.0f;
    float sum_p = 0.0f;
    float sum_i = 0.0f;
    float sum_d = 0.0f;
    float weight;
    uint8_t i;
    uint8_t j;

    for (i = 0U; i < PID_FUZZY_SET_COUNT; ++i)
    {
        mu_e[i] = PID_TriangularMembership(en, centres[i]);
        mu_ec[i] = PID_TriangularMembership(ecn, centres[i]);
    }
    for (i = 0U; i < PID_FUZZY_SET_COUNT; ++i)
    {
        for (j = 0U; j < PID_FUZZY_SET_COUNT; ++j)
        {
            weight = mu_e[i] * mu_ec[j];
            sum_w += weight;
            sum_p += weight * rule_p[i][j];
            sum_i += weight * rule_i[i][j];
            sum_d += weight * rule_d[i][j];
        }
    }
    if (sum_w < 1.0e-9f)
    {
        *qp = 0.0f;
        *qi = 0.0f;
        *qd = 0.0f;
    }
    else
    {
        *qp = (sum_p / sum_w) / 3.0f;
        *qi = (sum_i / sum_w) / 3.0f;
        *qd = (sum_d / sum_w) / 3.0f;
    }
    *qp = PID_Sat(*qp, -1.0f, 1.0f);
    *qi = PID_Sat(*qi, -1.0f, 1.0f);
    *qd = PID_Sat(*qd, -1.0f, 1.0f);
}

static void PID_FuzzyReset(void)
{
    fuzzy_initialized = 0U;
    fuzzy_error_last = 0.0f;
    fuzzy_error_peak = 0.0f;
    fuzzy_kp = PID_BASE_KP;
    fuzzy_ki = PID_BASE_KI;
    fuzzy_kd = PID_BASE_KD;
}

static void PID_AdaptiveGains(float target_n, float error_n,
                              float *kp, float *ki, float *kd)
{
    float e0;
    float ec0;
    float kp_span;
    float ki_span;
    float kd_span;
    float error_change;
    float e_base;
    float universe_scale;
    float en;
    float ecn;
    float qp;
    float qi;
    float qd;
    float requested_kp;
    float requested_ki;
    float requested_kd;
    float base_kp;
    float base_ki;
    float base_kd;

    if (PID_IsFinite(target_n) != 0U)
        PID_BaseRbfSchedule(target_n, &base_kp, &base_ki, &base_kd);
    else
    {
        base_kp = PID_BASE_KP;
        base_ki = PID_BASE_KI;
        base_kd = PID_BASE_KD;
    }

    if (pid_diagnostic_fixed_baseline != 0U)
    {
        /*
         * Diagnostic baseline: retain only the calibrated base RBF and bypass
         * all fuzzy corrections. PID_realize(), its anti-windup, output
         * saturation, and the control-module safety protections are unchanged.
         */
        *kp = base_kp;
        *ki = base_ki;
        *kd = base_kd;
        return;
    }

    if ((PID_IsFinite(target_n) == 0U) || (PID_IsFinite(error_n) == 0U))
    {
        PID_FuzzyReset();
        *kp = base_kp;
        *ki = base_ki;
        *kd = base_kd;
        return;
    }

    PID_RbfSchedule(target_n, &e0, &ec0, &kp_span, &ki_span, &kd_span);
    if (fuzzy_initialized == 0U)
    {
        fuzzy_error_last = error_n;
        fuzzy_error_peak = PID_Max(e0, fabsf(error_n));
        fuzzy_kp = base_kp;
        fuzzy_ki = base_ki;
        fuzzy_kd = base_kd;
        fuzzy_initialized = 1U;
    }

    error_change = error_n - fuzzy_error_last; /* Original discrete-D units: N/tick. */
    fuzzy_error_peak = PID_Max(0.996f * fuzzy_error_peak, fabsf(error_n));
    fuzzy_error_peak = PID_Max(fuzzy_error_peak, e0);
    e_base = fuzzy_error_peak;
    universe_scale = 0.45f + 0.55f * PID_Min(fabsf(error_n) / (e_base + 1.0e-6f), 1.0f);

    en = PID_Sat(error_n / PID_Sat(e_base * universe_scale, 0.5f, 5.0f), -1.0f, 1.0f);
    ecn = PID_Sat(error_change / PID_Sat(ec0 * universe_scale, 0.08f, 0.80f), -1.0f, 1.0f);
    PID_FuzzyRules(en, ecn, &qp, &qi, &qd);

    if (fabsf(error_n) >= PID_TRANSIENT_ERROR_N)
    {
        /* Keep the target-dependent RBF shape while increasing transient authority. */
        kp_span *= (qp >= 0.0f) ? PID_TRANSIENT_KP_UP_SCALE
                                : PID_TRANSIENT_KP_DOWN_SCALE;
        ki_span *= PID_TRANSIENT_KI_SCALE;
        kd_span *= (qd >= 0.0f) ? PID_TRANSIENT_KD_UP_SCALE
                                : PID_TRANSIENT_KD_DOWN_SCALE;
    }

    /* At steady state, measurement spikes may never boost Kp or Kd. */
    if (fabsf(error_n) < PID_STEADY_ERROR_N)
    {
        if (qp > 0.0f) qp = 0.0f;
        if (qd > 0.0f) qd = 0.0f;
    }

    requested_kp = base_kp * (1.0f + kp_span * qp);
    requested_ki = base_ki * (1.0f + ki_span * qi);
    requested_kd = base_kd * (1.0f + kd_span * qd);
    requested_kp = PID_Sat(requested_kp, PID_KP_MIN, PID_KP_MAX);
    requested_ki = PID_Sat(requested_ki, PID_KI_MIN, PID_KI_MAX);
    requested_kd = PID_Sat(requested_kd, PID_KD_MIN, PID_KD_MAX);

    fuzzy_kp = PID_LimitChange(fuzzy_kp, requested_kp, PID_KP_CHANGE_PER_TICK);
    fuzzy_ki = PID_LimitChange(fuzzy_ki, requested_ki, PID_KI_CHANGE_PER_TICK);
    fuzzy_kd = PID_LimitChange(fuzzy_kd, requested_kd, PID_KD_CHANGE_PER_TICK);
    *kp = fuzzy_kp;
    *ki = fuzzy_ki;
    *kd = fuzzy_kd;
    fuzzy_error_last = error_n;
}

void PID_ResetAdaptiveState(void)
{
    PID_FuzzyReset();
}

void PID_param_init(void)
{
    pid.target_val = 0.0f;
    pid.actual_val = 0.0f;
    pid.err = 0.0f;
    pid.sum_03e = 0.0f;
    pid.Kp = PID_BASE_KP;
    pid.Ki = PID_BASE_KI;
    pid.Kd = PID_BASE_KD;
    pid.Pt = PID_BASE_PT;
    pid.err_max = 50.0f;
    pid.err_min = -20.0f;
    pid.prev_err = 0.0f;
    pid.err_change = 0.0f;
    pid.filter_coeff = 0.30f;
    pid.integral_limit_coeff = 10.0f;
    pid.kd_limit = 70.0f;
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
    rbf_initialized = 0U;
    base_rbf_initialized = 0U;
    PID_RbfInit();
    PID_BaseRbfInit();
    PID_FuzzyReset();
}

float PID_realize(float target_val, float actual_val)
{
    float feedback_limit;
    float integral_state_limit;
    float raw_diff;
    float p_term;
    float i_term;
    float pid_term;
    float feedforward_term;
    float output;
    uint8_t allow_integral = 1U;

    pid.target_val = target_val;
    pid.actual_val = actual_val;
    if (target_val <= 0.0f)
    {
        pid.err = 0.0f;
        pid.sum_03e = 0.0f;
        pid.prev_err = 0.0f;
        pid.err_change = 0.0f;
        pid.Kd_term = 0.0f;
        pid.PID_term = 0.0f;
        PID_FuzzyReset();
        pid.Kp = PID_BASE_KP;
        pid.Ki = PID_BASE_KI;
        pid.Kd = PID_BASE_KD;
        return 0.0f;
    }

    pid.err = target_val - actual_val;
    if (pid.err > pid.err_max) pid.err = pid.err_max;
    if (pid.err < pid.err_min) pid.err = pid.err_min;
    if (pid_step == 0U)
    {
        pid.prev_err = pid.err;
        pid_step = 1U;
    }

#if (PID_DIAGNOSTIC_ZERO_PT != 0U)
    /* A queued PT command must not invalidate the Pt=0 comparison run. */
    pid.Pt = PID_BASE_PT;
#endif
    PID_AdaptiveGains(target_val, pid.err, &pid.Kp, &pid.Ki, &pid.Kd);
    feedback_limit = PID_FeedbackLimit(target_val);
    if ((pid.PID_term >= feedback_limit) && (pid.err > 0.0f)) allow_integral = 0U;
    if ((pid.PID_term <= -feedback_limit) && (pid.err < 0.0f)) allow_integral = 0U;
    if (allow_integral != 0U) pid.sum_03e += PID_SAMPLE_TIME_S * pid.err;

    integral_state_limit = pid.integral_limit_coeff * target_val;
    pid.sum_03e = PID_Sat(pid.sum_03e, -integral_state_limit, integral_state_limit);

    pid.err_change = pid.err - pid.prev_err; /* Preserve original Kd=2 discrete units. */
    raw_diff = pid.Kd * pid.err_change;
    pid.Kd_term = pid.filter_coeff * raw_diff + (1.0f - pid.filter_coeff) * pid.Kd_term;
    pid.Kd_term = PID_Sat(pid.Kd_term, -pid.kd_limit, pid.kd_limit);

    p_term = PID_Sat(pid.Kp * pid.err, -5.0f * target_val, 5.0f * target_val);
    i_term = PID_Sat(pid.Ki * pid.sum_03e,
                     -target_val * pid.ki_limit_coeff,
                     target_val * pid.ki_limit_coeff);
    pid.PI_term = PID_Sat(p_term + i_term, -feedback_limit, feedback_limit);
    pid_term = PID_Sat(pid.PI_term + pid.Kd_term, -feedback_limit, feedback_limit);

    feedforward_term = pid.Pt * target_val;
    if (feedforward_term < 0.0f) feedforward_term = 0.0f;
    output = feedforward_term + pid_term;
    output = PID_Sat(output, 0.0f, target_val * pid.output_limit_coeff);

    pid.PT_term = feedforward_term;
    pid.KP_term = p_term;
    pid.Ki_term = i_term;
    pid.integral_term = pid.sum_03e;
    pid.PID_term = pid_term;
    pid.prev_err = pid.err;
    return output;
}
