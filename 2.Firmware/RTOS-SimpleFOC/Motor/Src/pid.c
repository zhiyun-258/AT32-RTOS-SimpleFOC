#include "at32f422_426_wk_config.h"
#include "pid.h"
#include <math.h>
#include <stddef.h>

static float PID_Limit(float value, float min_value, float max_value)
{
    if (value > max_value)
    {
        return max_value;
    }

    if (value < min_value)
    {
        return min_value;
    }

    return value;
}

static float PID_Deadband(float error, float deadband)
{
    if (deadband <= 0.0f)
    {
        return error;
    }

    if (fabsf(error) <= deadband)
    {
        return 0.0f;
    }

    /*
     * 消除死区边界处的跳变。
     * 例如误差为正，则减去deadband。
     */
    if (error > 0.0f)
    {
        return error - deadband;
    }

    return error + deadband;
}

void PID_Init(PID_t *pid, PID_Mode_t mode, float kp, float ki, float kd, float Ts,
              float output_min, float output_max, float integral_min, float integral_max)
{
    if (pid == NULL)
    {
        return;
    }

    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;

    pid->Ts = Ts;

    pid->output_min = output_min;
    pid->output_max = output_max;

    pid->integral_min = integral_min;
    pid->integral_max = integral_max;

    pid->deadband = 0.0f;

    pid->derivative_filter_coeff = 1.0f;

    pid->mode = mode;

    PID_Reset(pid);
}

void PID_SetDerivativeFilter(PID_t *pid, float coeff)
{
    if (pid == NULL)
    {
        return;
    }
    pid->derivative_filter_coeff = PID_Limit(coeff, 0.0f, 1.0f);
}

void PID_SetDeadband(PID_t *pid, float deadband)
{
    if (pid == NULL)
    {
        return;
    }
    if (deadband < 0.0f)
    {
        deadband = -deadband;
    }
    pid->deadband = deadband;
}

void PID_Reset(PID_t *pid)
{
    if (pid == NULL)
    {
        return;
    }
    pid->ref = 0.0f;
    pid->feedback = 0.0f;

    pid->error = 0.0f;
    pid->error_last = 0.0f;
    pid->error_prev = 0.0f;

    pid->proportional = 0.0f;
    pid->integral = 0.0f;
    pid->derivative = 0.0f;

    pid->derivative_filter = 0.0f;

    pid->delta_output = 0.0f;
    pid->output = 0.0f;
}

float PID_PositionCalculate(PID_t *pid, float ref, float feedback)
{
    if ((pid == NULL) || (pid->Ts <= 0.0f))
    {
        return 0.0f;
    }

    pid->ref = ref;
    pid->feedback = feedback;

    /* 当前误差 */
    pid->error = PID_Deadband(ref - feedback, pid->deadband);

    /* 比例项 */
    pid->proportional = pid->kp * pid->error;

    /*
     * 微分项。
     * 对误差进行微分：
     * D = Kd * (e[k] - e[k-1]) / Ts
     */
    float derivative_raw =
        pid->kd *
        (pid->error - pid->error_last) /
        pid->Ts;

    /*
     * 一阶低通滤波：
     * Df = Df + alpha * (D - Df)
     */
    pid->derivative_filter += pid->derivative_filter_coeff * (derivative_raw - pid->derivative_filter);

    pid->derivative = pid->derivative_filter;

    /*
     * 先计算未积分时的输出，用于抗积分饱和判断。
     */
    float output_without_new_integral = pid->proportional + pid->integral + pid->derivative;

    /*
     * 条件积分抗饱和：
     *
     * 1. 输出未达到上、下限时，允许积分；
     * 2. 输出达到上限，但误差为负，允许积分回退；
     * 3. 输出达到下限，但误差为正，允许积分回退。
     */
    uint8_t integral_enable = 0U;

    if ((output_without_new_integral < pid->output_max) && (output_without_new_integral > pid->output_min))
    {
        integral_enable = 1U;
    }
    else if ((output_without_new_integral >= pid->output_max) && (pid->error < 0.0f))
    {
        integral_enable = 1U;
    }
    else if ((output_without_new_integral <= pid->output_min) && (pid->error > 0.0f))
    {
        integral_enable = 1U;
    }
    else
    {
        integral_enable = 0U;
    }
    if (integral_enable != 0U)
    {
        /*
         * 梯形积分：
         * I[k] = I[k-1] +
         *         Ki * Ts * (e[k] + e[k-1]) / 2
         */
        pid->integral += 0.5f * pid->ki * pid->Ts * (pid->error + pid->error_last);
        pid->integral = PID_Limit(pid->integral, pid->integral_min, pid->integral_max);
    }
    /* 位置式PID输出 */
    pid->output = pid->proportional + pid->integral + pid->derivative;
    pid->output = PID_Limit(pid->output, pid->output_min, pid->output_max);
    /* 更新历史误差 */
    pid->error_prev = pid->error_last;
    pid->error_last = pid->error;
    return pid->output;
}

float PID_IncrementCalculate(PID_t *pid, float ref, float feedback)
{
    if ((pid == NULL) || (pid->Ts <= 0.0f))
    {
        return 0.0f;
    }
    pid->ref = ref;
    pid->feedback = feedback;
    pid->error = PID_Deadband(ref - feedback, pid->deadband);
    /*
     * 增量式PID：
     *
     * Δu[k] =
     * Kp(e[k] - e[k-1])
     * + Ki*Ts*e[k]
     * + Kd/Ts*(e[k] - 2e[k-1] + e[k-2])
     */

    float delta_p = pid->kp * (pid->error - pid->error_last);
    float delta_i = pid->ki * pid->Ts * pid->error;
    float delta_d_raw = pid->kd / pid->Ts * (pid->error - 2.0f * pid->error_last + pid->error_prev);
    /*
     * 对增量微分项滤波。
     */
    pid->derivative_filter += pid->derivative_filter_coeff * (delta_d_raw - pid->derivative_filter);
    float delta_d = pid->derivative_filter;
    pid->delta_output = delta_p + delta_i + delta_d;
    float output_new = pid->output + pid->delta_output;
    /*
     * 增量式抗饱和：
     *
     * 输出到达上限后，不继续接受正向增量；
     * 输出到达下限后，不继续接受负向增量。
     */
    if ((pid->output >= pid->output_max) && (pid->delta_output > 0.0f))
    {
        output_new = pid->output_max;
    }
    else if ((pid->output <= pid->output_min) && (pid->delta_output < 0.0f))
    {
        output_new = pid->output_min;
    }
    pid->output = PID_Limit(output_new, pid->output_min, pid->output_max);
    pid->proportional = delta_p;
    pid->integral = delta_i;
    pid->derivative = delta_d;
    /* 更新误差历史 */
    pid->error_prev = pid->error_last;
    pid->error_last = pid->error;

    return pid->output;
}

float PID_Calculate(PID_t *pid, float ref, float feedback)
{
    if (pid == NULL)
    {
        return 0.0f;
    }
    if (pid->mode == PID_INCREMENT)
    {
        return PID_IncrementCalculate(pid, ref, feedback);
    }
    return PID_PositionCalculate(pid, ref, feedback);
}
