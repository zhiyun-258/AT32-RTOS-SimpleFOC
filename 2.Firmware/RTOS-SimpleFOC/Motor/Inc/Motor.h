#ifndef __MOTOR_H_
#define __MOTOR_H_

#include <stdint.h>
#include "pid.h"
typedef enum
{
    MOTOR_MODE_NULL = 0, // 为使能
    MOTOR_MODE_TORQUE,   // 力矩模式
    MOTOR_MODE_VELOCITY, // 速度模式
    MOTOR_MODE_POSITION, // 位置模式
    MOTOR_MODE_OPEN,     // 开环模式（I/F 开环电流）
} Motor_Mode_t;

typedef enum
{
    MOTOR_STATE_IDLE = 0, // 上电，未校准
    MOTOR_STATE_ALIGN,    // 编码器对齐中
    MOTOR_STATE_READY,    // 已对齐，等使能
    MOTOR_STATE_RUN,      // 运行，跑控制环
    MOTOR_STATE_FAULT,    // 故障锁存
} Motor_State_t;

/* FOC控制器结构体 */
typedef struct
{
    /* 控制模式和状态 */
    Motor_Mode_t mode;
    // Motor_State_t state;
    uint8_t enabled;

    /* 目标值 */
    float target_torque;   // 目标力矩 (A)
    float target_velocity; // 目标速度 (rad/s)
    float target_position; // 目标位置 (rad)

    /* 反馈值 */
    float current_velocity; // 当前速度 (rad/s)
    float current_position; // 当前位置 (rad)
    float current_iq;       // 当前Q轴电流
    float current_id;       // 当前D轴电流

    /* 角度信息 */
    float rotor_physics_angle;    // 机械角度
    float rotor_electrical_angle; // 电角度
    float sin_value;              // 电角度正弦值
    float cos_value;              // 电角度余弦值
    float motor_total_position;   // 多圈累计位置
    float position_offset;

    /* 电流采样 */
    float ia,
        ib, ic;

    /* 中间变量 */
    float Valpha, Vbeta;
    float Ialpha, Ibeta;
    float Vd, Vq;
    float Id, Iq;
    float Id_ref, Iq_ref;

    /* SVPWM 输出（三相PWM比较值） */
    float Tcmp1, Tcmp2, Tcmp3;

    // /* PID控制器 */
    PID_t id_pid;
    PID_t iq_pid;
    PID_t speed_pid;
    PID_t position_pid;

    /* 硬件参数 */
    float Vdc;          // 母线电压
    float Tpwm;         // PWM周期 (单位：计数值)
    uint8_t pole_pairs; // 极对数

    /* 开环模式状态 */
    float open_angle;   // 开环斜坡电角度
    float open_freq;    // 开环斜坡电频率 (Hz)
    float open_iq_ref;  // 开环 q 轴电流给定 (A)

    /* 执行计数器 */
    uint16_t speed_loop_counter;
    uint16_t position_loop_counter;

} FOC_Controller_t;

extern FOC_Controller_t foc1;
void motor_open_loop(FOC_Controller_t *ctrl);
void motor_angle_offest(FOC_Controller_t *ctrl);
void motor_init(FOC_Controller_t *ctrl);
void motor_ia_ib_ic(FOC_Controller_t *ctrl, float ia, float ib, float ic);
void motor_get_speed(FOC_Controller_t *ctrl);
void motor_update_position(FOC_Controller_t *ctrl);
float motor_position_ref_generate(void);
// 电机使能
void set_motor_enable(FOC_Controller_t *ctrl);
// 电机失能
void set_motor_disable(FOC_Controller_t *ctrl);
// 设置电机运行模式
void set_motor_mode(FOC_Controller_t *ctrl, Motor_Mode_t mode);
// 设置电机位置目标值
void set_motor_posion(FOC_Controller_t *ctrl, float posion);
// 获取计算电机角度
void motor_get_angle(FOC_Controller_t *ctrl);
// 设置DQ轴的电流目标值
void set_motor_torque(FOC_Controller_t *ctrl, float torque);
// 设置电机转速目标值
void set_motor_speed(FOC_Controller_t *ctrl, float speed);
// 电流（力矩）控制
void lib_torque_control(FOC_Controller_t *ctrl);
// 速度-电流控制
void lib_speed_torque_control(FOC_Controller_t *ctrl);
// 电机控制函数
void motor_foc_control(FOC_Controller_t *ctrl);
#endif // !__MOTOR_H_
