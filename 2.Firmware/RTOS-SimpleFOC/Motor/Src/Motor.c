#include "at32f422_426_wk_config.h"
#include "wk_system.h"
#include <string.h>
#include "Motor.h"
#include "my_tim.h"
#include "my_mt6701.h"
#include "FOC.h"
#include "vofa.h"
#include "filer.h"
#include "servo_pll.h"

#define SPEED_LOOP_DIV 20      /* 速度环分频：20 * 50us = 1ms */
#define POSITION_LOOP_DIV 200  /* 位置环分频：200 * 50us = 10ms */
#define POSITION_LOOP_TS 0.01f /* 位置环周期(s)，需与 POSITION_LOOP_DIV 匹配 */
#define MAX_PHASE_CURRENT 1.0f /* 相电流限幅(A)，按实际硬件调整 */
#define MAX_SPEED 30.0f        /* 速度指令限幅(rad/s)，按实际调整 */
#define POS_REF_AMP _PI_2      /* 位置参考正弦幅值 = π/2，正弦总摆幅 = π（半圈） */
#define POS_REF_FREQ 2.0f      /* 位置参考正弦频率 (Hz)，越大摆动越快 */

#define motor_ld_h 0.0016f     /* d 轴电感（辨识实测） */
#define motor_lq_h 0.0017f     /* q 轴电感（辨识实测） */
#define motor_psi_f_wb 0.0053f /* 永磁体磁链（辨识实测） */
#define ff_gain 1.0f           /* 前馈补偿系数 */
#define OPEN_ELEC_FREQ_HZ 10.0f /* 开环电频率 (Hz) */
#define OPEN_RAMP_TIME_S  1.0f  /* 开环频率斜坡时间 (s)，0 -> 目标 */
#define OPEN_IQ_REF       0.3f  /* 开环 q 轴电流给定 (A) */

// PLL 锁相环
static ServoPLL motor_pll;
// 电机foc结构体
FOC_Controller_t foc1;
// 获取ADC电流
void motor_ia_ib_ic(FOC_Controller_t *ctrl, float ia, float ib, float ic)
{
    ctrl->ia = ia;
    ctrl->ib = ib;
    ctrl->ic = ic;
}
// 电机参数初始化
void motor_init(FOC_Controller_t *ctrl)
{
    memset(ctrl, 0, sizeof(*ctrl));
    ctrl->Tpwm = 9000.0f;
    ctrl->Vdc = 12;
    ctrl->pole_pairs = 7;
    ctrl->open_iq_ref = OPEN_IQ_REF; /* 开环 Iq 默认值 */

    // Id
    PID_Init(&ctrl->id_pid, PID_POSITION,
             5.0f, 7600.0f, 0.0f,                  /* kp, ki, kd */
             0.00005f,                             /* Ts (s) */
             -0.5f * ctrl->Vdc, 0.5f * ctrl->Vdc,  /* 输出限幅 ±Vdc */
             -0.5f * ctrl->Vdc, 0.5f * ctrl->Vdc); /* 积分限幅 ±Vdc */
    // Iq
    PID_Init(&ctrl->iq_pid, PID_POSITION,
             5.0f, 7600.0f, 0.0f,
             0.00005f,
             -0.5f * ctrl->Vdc, 0.5f * ctrl->Vdc,
             -0.5f * ctrl->Vdc, 0.5f * ctrl->Vdc);
    // 速度
    PID_Init(&ctrl->speed_pid, PID_POSITION,
             0.020f, 0.1f, 0.0f,                     /* kp, ki, kd */
             0.001f,                                 /* Ts (s) */
             -MAX_PHASE_CURRENT, MAX_PHASE_CURRENT,  /* 输出限幅 ±Imax */
             -MAX_PHASE_CURRENT, MAX_PHASE_CURRENT); /* 积分限幅 ±Imax */
    // 位置环
    PID_Init(&ctrl->position_pid, PID_POSITION,
             12.0f, 0.0f, 0.0f,      /* kp, ki, kd，按实际调整 */
             POSITION_LOOP_TS,       /* Ts (s)，与 POSITION_LOOP_DIV 对应 */
             -MAX_SPEED, MAX_SPEED,  /* 输出限幅 ±最大速度 */
             -MAX_SPEED, MAX_SPEED); /* 积分限幅 */
    // PLL锁相环
    float angle_mech;
    angle_mech = get_encoder_angle();
    ServoPLL_Init(&motor_pll,
                  1000.0f,     /* PLL调用频率 Hz */
                  80.0f,       /* PLL自然频率 Hz */
                  0.707f,      /* 阻尼 */
                  angle_mech); /* 当前绝对位置 */
}
// 角度对齐
void motor_angle_offest(FOC_Controller_t *ctrl)
{
    wk_delay_ms(1000);
    Set_PWM_CCR(4500, 3250, 4500);
    wk_delay_ms(500);
    Set_PWM_CCR(3250, 4500, 4500);
    wk_delay_ms(500);
    get_encoder_offest();
    /* TMR4 starts after alignment; seed the observer once the rotor has moved
       to the aligned position so the first speed estimate has no stale error. */
    ServoPLL_Reset(&motor_pll, get_encoder_angle());
    Set_PWM_CCR(4500, 4500, 4500);
    wk_delay_ms(500);
    ctrl->enabled = 1;
}

void motor_get_speed(FOC_Controller_t *ctrl)
{
    /* 编码器返回 RPM，转为机械角速度 rad/s，与 target_velocity 单位一致 */
    // ctrl->current_velocity = encoder_get_speed_rpm() * (2.0f * PI / 60.0f);
    ctrl->current_velocity = ServoPLL_Update(&motor_pll, get_encoder_angle());
}

/* 多圈累计位置：累加相邻两次机械角度的最短差值，作为位置环反馈 */
static float last_physics_angle = 0.0f;
void motor_update_position(FOC_Controller_t *ctrl)
{
    static uint8_t position_inited = 0;
    if (position_inited == 0)
    {
        last_physics_angle = ctrl->rotor_physics_angle;
        position_inited = 1;
    }
    ctrl->motor_total_position += cycle_diff(ctrl->rotor_physics_angle - last_physics_angle, _2PI);
    last_physics_angle = ctrl->rotor_physics_angle;
    ctrl->current_position = ctrl->motor_total_position;
}

/* 角度目标：正弦阶梯波（按位置环周期采样正弦） */
float motor_position_ref_generate(void)
{
    static float pos_ref_time = 0.0f;
    float ref_sin, ref_cos;
    _sincos(_2PI * POS_REF_FREQ * pos_ref_time, &ref_sin, &ref_cos);
    pos_ref_time += POSITION_LOOP_TS; /* 位置环周期 */
    return POS_REF_AMP * ref_sin;
}

/* I/F 开环：电角度斜坡（不读编码器）+ 固定 Iq + 电流环闭环。
 * 频率从 0 斜坡升到 OPEN_ELEC_FREQ_HZ，让转子能加速跟上而不失步。 */
void motor_open_loop(FOC_Controller_t *ctrl)
{
    /* 电频率从 0 斜坡升到目标 */
    ctrl->open_freq += (OPEN_ELEC_FREQ_HZ / OPEN_RAMP_TIME_S) * 0.00005f;
    if (ctrl->open_freq > OPEN_ELEC_FREQ_HZ)
    {
        ctrl->open_freq = OPEN_ELEC_FREQ_HZ;
    }

    /* 每个电流环周期(50us)累加电角度：增量 = 2π*f*Ts */
    ctrl->open_angle += _2PI * ctrl->open_freq * 0.00005f;
    if (ctrl->open_angle >= _2PI)
    {
        ctrl->open_angle -= _2PI;
    }

    ctrl->rotor_electrical_angle = ctrl->open_angle;
    _sincos(ctrl->open_angle, &ctrl->sin_value, &ctrl->cos_value);

    ctrl->Iq_ref = ctrl->open_iq_ref;
    ctrl->Id_ref = 0.0f;

    clark(ctrl); /* ia,ib,ic -> Ialpha,Ibeta */
    park(ctrl);  /* Ialpha,Ibeta -> Id,Iq */
    ctrl->Vd = PID_Calculate(&ctrl->id_pid, ctrl->Id_ref, ctrl->Id);
    ctrl->Vq = PID_Calculate(&ctrl->iq_pid, ctrl->Iq_ref, ctrl->Iq);
    inv_park(ctrl); /* Vd,Vq -> Valpha,Vbeta */
    svpwm(ctrl);    /* -> Tcmp1,Tcmp2,Tcmp3 */

    Set_PWM_CCR((uint32_t)ctrl->Tcmp1, (uint32_t)ctrl->Tcmp2, (uint32_t)ctrl->Tcmp3);
}

void motor_get_angle(FOC_Controller_t *ctrl)
{
    // 机械角度
    ctrl->rotor_physics_angle = wrap_2pi(get_encoder_angle());
    // 电角度 用于park变换计算 DQ轴电流
    ctrl->rotor_electrical_angle = wrap_2pi(ctrl->rotor_physics_angle * ctrl->pole_pairs);
    // 多圈累计位置，作为位置环反馈
    motor_update_position(ctrl);
    // 计算角度值
    _sincos(ctrl->rotor_electrical_angle, &ctrl->sin_value, &ctrl->cos_value);
}
// 电机使能
void set_motor_enable(FOC_Controller_t *ctrl)
{
    ctrl->enabled = 1;
}
// 电机失能
void set_motor_disable(FOC_Controller_t *ctrl)
{
    ctrl->enabled = 0;
    PID_Reset(&ctrl->id_pid);
    PID_Reset(&ctrl->iq_pid);
    PID_Reset(&ctrl->speed_pid);
    PID_Reset(&ctrl->position_pid);
    ctrl->motor_total_position = 0;
    ctrl->current_position = 0;
    last_physics_angle = 0;
    ctrl->target_position = 0;
    ctrl->target_torque = 0;
    ctrl->target_velocity = 0;
    ctrl->Id_ref = 0;
    ctrl->Iq_ref = 0;
    ctrl->open_angle = 0.0f;
    ctrl->open_freq = 0.0f;
    // 关闭输出
    Set_PWM_CCR(4500, 4500, 4500);
}
// 设置电机模式
void set_motor_mode(FOC_Controller_t *ctrl, Motor_Mode_t mode)
{
    ctrl->mode = mode;
}
// 设置DQ轴的电流目标值
void set_motor_torque(FOC_Controller_t *ctrl, float torque)
{
    ctrl->target_torque = torque;
}
// 设置电机转速目标值
void set_motor_speed(FOC_Controller_t *ctrl, float speed)
{
    ctrl->target_velocity = speed;
}
// 设置电机位置目标值
void set_motor_posion(FOC_Controller_t *ctrl, float posion)
{
    ctrl->target_position = posion;
}
// 电流（力矩）控制
void lib_torque_control(FOC_Controller_t *ctrl)
{
    clark(ctrl); /* ia,ib,ic -> Ialpha,Ibeta */
    park(ctrl);  /* Ialpha,Ibeta -> Id,Iq */
    float vd_pi = PID_Calculate(&ctrl->id_pid, ctrl->Id_ref, ctrl->Id);
    float vq_pi = PID_Calculate(&ctrl->iq_pid, ctrl->Iq_ref, ctrl->Iq);
    // 前馈解耦
    DQVoltage cmd = dq_feedforward_limit(vd_pi, vq_pi, ctrl->Id, ctrl->Iq, ctrl->current_velocity,
                                         ctrl->pole_pairs,
                                         motor_ld_h,
                                         motor_lq_h,
                                         motor_psi_f_wb,
                                         ctrl->Vdc,
                                         ff_gain);
    ctrl->Vd = cmd.vd;
    ctrl->Vq = cmd.vq;
    inv_park(ctrl);
    svpwm(ctrl);
    Set_PWM_CCR((uint32_t)ctrl->Tcmp1, (uint32_t)ctrl->Tcmp2, (uint32_t)ctrl->Tcmp3);
}
// 速度控制
void lib_speed_torque_control(FOC_Controller_t *ctrl)
{
    /* 速度环：每 SPEED_LOOP_DIV 个电流环周期执行一次（20 * 50us = 1ms） */
    if (++ctrl->speed_loop_counter >= SPEED_LOOP_DIV)
    {
        ctrl->speed_loop_counter = 0;
        ctrl->Iq_ref = PID_Calculate(&ctrl->speed_pid, ctrl->target_velocity, ctrl->current_velocity);
    }
}
// 位置-速度控制
void lib_position_speed_torque_control(FOC_Controller_t *ctrl)
{
    /* 位置环*/
    if (++ctrl->position_loop_counter >= POSITION_LOOP_DIV)
    {
        ctrl->position_loop_counter = 0;
        // 模拟目标角度值
        // ctrl->target_position = motor_position_ref_generate();
        ctrl->target_velocity = PID_Calculate(&ctrl->position_pid, ctrl->target_position, ctrl->current_position);
    }
    /* 速度环*/
    lib_speed_torque_control(ctrl);
}
// 电机控制函数
void motor_foc_control(FOC_Controller_t *ctrl)
{
    if (ctrl->enabled == 0)
    {
        // Set_PWM_CCR(4500, 4500, 4500); // 安全占空比
        return;
    }

    /* 开环模式：角度斜坡（不读编码器），跳过 motor_get_angle */
    if (ctrl->mode == MOTOR_MODE_OPEN)
    {
        motor_open_loop(ctrl);
        return;
    }

    motor_get_angle(ctrl); // 角度+电角度+位置+_sincos

    switch (ctrl->mode)
    {
    case MOTOR_MODE_TORQUE:
        ctrl->Iq_ref = ctrl->target_torque;
        break;
    case MOTOR_MODE_VELOCITY:
        lib_speed_torque_control(ctrl);
        break;
    case MOTOR_MODE_POSITION:
        lib_position_speed_torque_control(ctrl);
        break;
    default:
        ctrl->Iq_ref = 0.0f;
        break;
    }
    ctrl->Id_ref = 0.0f;
    lib_torque_control(ctrl); // 电流环：clark→park→id/iq PID→inv_park→svpwm→CCR
}
