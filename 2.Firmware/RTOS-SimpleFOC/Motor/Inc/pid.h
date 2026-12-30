#ifndef __PID_H
#define __PID_H

#include <stdint.h>

typedef enum
{
    PID_POSITION = 0, // 位置式PID
    PID_INCREMENT = 1 // 增量式PID
} PID_Mode_t;

typedef struct
{
    /* PID参数 */
    float kp;
    float ki;
    float kd;

    /* 控制周期，单位：s */
    float Ts;

    /* 目标值与反馈值 */
    float ref;
    float feedback;

    /* 当前误差及历史误差 */
    float error;
    float error_last;
    float error_prev;

    /* 位置式PID中间变量 */
    float proportional;
    float integral;
    float derivative;

    /* 微分滤波状态 */
    float derivative_filter;
    float derivative_filter_coeff;

    /* 增量式PID输出增量 */
    float delta_output;

    /* PID最终输出 */
    float output;

    /* 输出限幅 */
    float output_min;
    float output_max;

    /* 积分限幅 */
    float integral_min;
    float integral_max;

    /* 死区 */
    float deadband;

    /* PID模式 */
    PID_Mode_t mode;

} PID_t;

/**
 * @brief 初始化PID
 *
 * @param pid              PID结构体
 * @param mode             位置式或增量式
 * @param kp               比例系数
 * @param ki               积分系数，连续域参数
 * @param kd               微分系数，连续域参数
 * @param Ts               控制周期，单位s
 * @param output_min       输出最小值
 * @param output_max       输出最大值
 * @param integral_min     积分项最小值
 * @param integral_max     积分项最大值
 */
void PID_Init(PID_t *pid,
              PID_Mode_t mode,
              float kp,
              float ki,
              float kd,
              float Ts,
              float output_min,
              float output_max,
              float integral_min,
              float integral_max);

/**
 * @brief 设置微分低通滤波系数
 *
 * 系数范围建议 0~1：
 * 0表示不更新微分项；
 * 1表示不滤波；
 * 越小滤波越强。
 */
void PID_SetDerivativeFilter(PID_t *pid, float coeff);

/**
 * @brief 设置误差死区
 */
void PID_SetDeadband(PID_t *pid, float deadband);

/**
 * @brief PID计算
 */
float PID_Calculate(PID_t *pid, float ref, float feedback);

/**
 * @brief 单独执行位置式PID
 */
float PID_PositionCalculate(PID_t *pid, float ref, float feedback);

/**
 * @brief 单独执行增量式PID
 */
float PID_IncrementCalculate(PID_t *pid, float ref, float feedback);

/**
 * @brief 清除PID运行状态，不修改PID参数
 */
void PID_Reset(PID_t *pid);
#endif // !__PID_H
