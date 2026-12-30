/**
 * @file    motor_identify.c
 * @brief   电机参数辨识实现：相电阻 Rs、d/q 轴电感 Ld/Lq、永磁体磁链 flux。
 *
 * 测量原理：
 *  1) Rs   ：转子对齐后，用现有 id 电流环闭环注入两档直流电流，
 *            读回稳态的 Vd 与 Id，Rs = (Vd2 - Vd1) / (Id2 - Id1)。
 *            两点差分可消除死区时间、开关管压降等恒定偏差。
 *  2) Ld/Lq：在 d 轴（或 q 轴）注入高频方波电压，此时 ωL >> R，电阻可忽略。
 *            测量电流峰峰值 ΔI_pp，L = V * T / (2 * ΔI_pp)（T 为方波周期）。
 *  3) flux ：复用现有速度环让电机空转到恒定转速，稳态、Id≈0 时
 *            反电动势 Vq ≈ Rs*Iq + ωe*ψf，故 ψf = (Vq - Rs*Iq) / ωe。
 *
 * 所有静止步骤都强制电角度 θe = 0（sin=0, cos=1），此时：
 *    inv_park 退化为 Vα=Vd、Vβ=Vq；park 退化为 Id=Iα、Iq=Iβ。
 */

#include "at32f422_426_wk_config.h" /* ADC 寄存器与外设宏定义 */
#include "at32f422_426_wdt.h"       /* wdt_counter_reload() 喂独立看门狗 */
#include "wk_system.h"              /* wk_delay_ms / wk_delay_us */
#include "my_tim.h"                 /* Set_PWM_CCR() */
#include "Motor.h"                  /* FOC_Controller_t、set_motor_* 等 */
#include "FOC.h"                    /* clark/park/inv_park/svpwm */
#include "motor_identify.h"
#include "my_usart.h"               /* usart1_send_data() 用于失败诊断打印 */
#include <math.h> /* fabsf */

/* ==================== 可调参数（请按实际电机微调） ==================== */

#define I_ALIGN           0.4f    /* 转子对齐电流 (A)，需能克服摩擦并锁住转子 */
#define ALIGN_TIME_MS     300     /* 对齐持续时间 (ms) */

#define RS_I1             0.3f    /* Rs 测量第一档电流 (A) */
#define RS_I2             0.6f    /* Rs 测量第二档电流 (A)，须小于电机相电流限幅 */
#define RS_SETTLE_MS      100     /* 每档电流稳定时间 (ms) */
#define RS_SAMPLE_MS      50      /* 每档电流采样平均时间 (ms) */

#define L_INJECT_V        2.0f    /* 电感方波注入电压幅值 (V) */
#define L_INJECT_FREQ_HZ  500     /* 电感方波注入频率 (Hz)；越低峰峰采样越准 */
#define L_CYCLES          20      /* 电感测量的方波周期数（另会跳过前 2 个周期） */
#define L_HOLD_V          0.1f    /* 测 Lq 时 d 轴直流保持电压 (V)，防止转子漂移 */

#define FLUX_TARGET_SPEED 20.0f   /* 磁链测量目标机械角速度 (rad/s) */
#define FLUX_ACCEL_MS     1500    /* 磁链测量电机加速时间 (ms)，空载应足够到目标转速 */

/* ==================== 内部常量 ==================== */

#define CURRENT_LOOP_US   50      /* 本地电流环周期 (us)，与 PID 的 Ts=50us 匹配 */
#define OFFSET_SAMPLES    500     /* 电流零点校准采样次数 */

/* ADC 电流换算，与 my_adc.c 保持一致：
 * 12 位 ADC、3.3V 参考、采样电阻 0.01Ω、运放增益 25，并带负号约定。
 * 结果 I[A] = -(ADC差值/4096 * 3.3) / (0.01 * 25) */
#define ADC_TO_AMP(raw, off) (-((((float)(raw) - (off)) / 4096.0f) * 3.3f) / (0.01f * 25.0f))

/* ==================== 内部辅助函数 ==================== */

/* 阻塞延时：分小步延时并每步喂一次独立看门狗，防止长延时期间看门狗复位 */
static void _delay_ms(uint32_t ms)
{
    while (ms > 0)
    {
        uint32_t step = (ms > 50) ? 50 : ms;
        wk_delay_ms(step);
        wdt_counter_reload();
        ms -= step;
    }
}

/* 读两相 ADC 并换算成安培，写入 ctrl->ia/ib/ic（ic = -ia - ib） */
static void _sample_adc(FOC_Controller_t *ctrl, float ia_off, float ib_off)
{
    uint16_t ia_adc = adc_preempt_conversion_data_get(ADC1, ADC_PREEMPT_CHANNEL_1);
    uint16_t ib_adc = adc_preempt_conversion_data_get(ADC1, ADC_PREEMPT_CHANNEL_2);
    ctrl->ia = ADC_TO_AMP(ia_adc, ia_off);
    ctrl->ib = ADC_TO_AMP(ib_adc, ib_off);
    ctrl->ic = -ctrl->ia - ctrl->ib;
}

/* 固定电角度 0，跑一次电流环：clark/park -> id/iq PID -> inv_park/svpwm -> 写 CCR */
static void _current_loop_once(FOC_Controller_t *ctrl, float id_ref, float iq_ref)
{
    ctrl->sin_value = 0.0f;
    ctrl->cos_value = 1.0f;
    ctrl->rotor_electrical_angle = 0.0f;

    clark(ctrl); /* ia,ib,ic -> Ialpha,Ibeta */
    park(ctrl);  /* Ialpha,Ibeta -> Id,Iq */
    ctrl->Vd = PID_Calculate(&ctrl->id_pid, id_ref, ctrl->Id);
    ctrl->Vq = PID_Calculate(&ctrl->iq_pid, iq_ref, ctrl->Iq);
    inv_park(ctrl); /* Vd,Vq -> Valpha,Vbeta */
    svpwm(ctrl);    /* -> Tcmp1/Tcmp2/Tcmp3 */
    Set_PWM_CCR((uint32_t)ctrl->Tcmp1, (uint32_t)ctrl->Tcmp2, (uint32_t)ctrl->Tcmp3);
}

/* 直流电流环运行一段时长（用于对齐与稳定），期间周期性喂狗 */
static void _dc_current_run(FOC_Controller_t *ctrl, float ia_off, float ib_off,
                            float id_ref, float iq_ref, uint32_t duration_ms)
{
    uint32_t steps = (uint32_t)((uint64_t)duration_ms * 1000u / CURRENT_LOOP_US);
    for (uint32_t i = 0; i < steps; i++)
    {
        _sample_adc(ctrl, ia_off, ib_off);
        _current_loop_once(ctrl, id_ref, iq_ref);
        wk_delay_us(CURRENT_LOOP_US);
        if ((i % 20) == 0) /* 约每 1ms 喂一次独立看门狗 */
        {
            wdt_counter_reload();
        }
    }
}

/* 在指定 id_ref 下稳定后，采样 Vd、Id 的平均值（用于 Rs 两点法） */
static void _rs_sample(FOC_Controller_t *ctrl, float ia_off, float ib_off,
                       float id_ref, float *vd_out, float *id_out)
{
    PID_Reset(&ctrl->id_pid);
    PID_Reset(&ctrl->iq_pid);

    /* 先稳定 */
    _dc_current_run(ctrl, ia_off, ib_off, id_ref, 0.0f, RS_SETTLE_MS);

    /* 再采样平均 */
    uint32_t steps = (uint32_t)((uint64_t)RS_SAMPLE_MS * 1000u / CURRENT_LOOP_US);
    float vd_sum = 0.0f;
    float id_sum = 0.0f;
    for (uint32_t i = 0; i < steps; i++)
    {
        _sample_adc(ctrl, ia_off, ib_off);
        _current_loop_once(ctrl, id_ref, 0.0f);
        vd_sum += ctrl->Vd;
        id_sum += ctrl->Id;
        wk_delay_us(CURRENT_LOOP_US);
        if ((i % 20) == 0)
        {
            wdt_counter_reload();
        }
    }
    *vd_out = vd_sum / (float)steps;
    *id_out = id_sum / (float)steps;
}

/* 施加一个开环 dq 电压矢量（电角度固定 0），直接走 inv_park/svpwm/写 CCR */
static void _set_injection_voltage(FOC_Controller_t *ctrl, float vd, float vq)
{
    ctrl->sin_value = 0.0f;
    ctrl->cos_value = 1.0f;
    ctrl->Vd = vd;
    ctrl->Vq = vq;
    inv_park(ctrl);
    svpwm(ctrl);
    Set_PWM_CCR((uint32_t)ctrl->Tcmp1, (uint32_t)ctrl->Tcmp2, (uint32_t)ctrl->Tcmp3);
}

/* 方波电压注入测电感：q_axis = 0 测 Ld，q_axis = 1 测 Lq。
 * 每个半周期施加恒定电压，等待半个周期后在峰值处采样电流，统计峰峰值。
 * 方波周期由 wk_delay_us 精确计时，避免采样循环累加误差。 */
static float _measure_L(FOC_Controller_t *ctrl, float ia_off, float ib_off, uint8_t q_axis)
{
    float half_us = 1000000.0f / (2.0f * (float)L_INJECT_FREQ_HZ);
    float period = 1.0f / (float)L_INJECT_FREQ_HZ;

    /* 前 2 个周期让电流建立稳态，不参与统计 */
    uint32_t total_halfs = (uint32_t)((L_CYCLES + 2) * 2);
    float sign = 1.0f;
    float i_min = 1e9f;
    float i_max = -1e9f;

    for (uint32_t h = 0; h < total_halfs; h++)
    {
        /* 施加本半周期的方波电压 */
        if (q_axis)
        {
            _set_injection_voltage(ctrl, L_HOLD_V, sign * L_INJECT_V); /* d 轴保持 + q 轴方波 */
        }
        else
        {
            _set_injection_voltage(ctrl, sign * L_INJECT_V, 0.0f);     /* d 轴方波 */
        }

        /* 等待半个周期，让电流线性上升到峰值 */
        wk_delay_us((uint32_t)half_us);
        wdt_counter_reload();

        /* 在峰值处采样电流（更新 ia/ib/ic -> clark/park -> Id/Iq） */
        _sample_adc(ctrl, ia_off, ib_off);
        ctrl->sin_value = 0.0f;
        ctrl->cos_value = 1.0f;
        clark(ctrl);
        park(ctrl);
        float cur = q_axis ? ctrl->Iq : ctrl->Id;

        /* 跳过前 2 个周期 */
        if (h >= 4)
        {
            if (cur < i_min) i_min = cur;
            if (cur > i_max) i_max = cur;
        }

        sign = -sign; /* 半周期翻转一次极性 */
    }

    float dI_pp = i_max - i_min;
    if (dI_pp < 1e-6f)
    {
        return 0.0f;
    }
    return L_INJECT_V * period / (2.0f * dI_pp); /* L = V*T/(2*ΔI_pp) */
}

/* ==================== 主辨识函数 ==================== */

void motor_identify_run(FOC_Controller_t *ctrl, MotorIdentify_Result_t *result)
{
    if (ctrl == NULL || result == NULL)
    {
        return;
    }

    result->Rs = 0.0f;
    result->Ld = 0.0f;
    result->Lq = 0.0f;
    result->flux = 0.0f;
    result->ok = 0;

    /* ---- Step 0：保存现场，安全关闭 FOC 输出 ---- */
    uint8_t saved_enabled = ctrl->enabled;
    Motor_Mode_t saved_mode = ctrl->mode;
    float saved_target_velocity = ctrl->target_velocity;

    set_motor_disable(ctrl); /* enabled=0 + PID 复位 + PWM 全关 4500 */

    /* 电流零点校准：PWM 全关状态下读 ADC 求平均，得到零电流偏移 */
    int32_t ia_sum = 0;
    int32_t ib_sum = 0;
    for (int i = 0; i < OFFSET_SAMPLES; i++)
    {
        ia_sum += (int32_t)adc_preempt_conversion_data_get(ADC1, ADC_PREEMPT_CHANNEL_1);
        ib_sum += (int32_t)adc_preempt_conversion_data_get(ADC1, ADC_PREEMPT_CHANNEL_2);
        wk_delay_us(100); /* 等待下一次硬件转换，确保采样到新值 */
    }
    float ia_off = (float)ia_sum / (float)OFFSET_SAMPLES;
    float ib_off = (float)ib_sum / (float)OFFSET_SAMPLES;

    /* ---- Step 1：转子对齐到电角度 0 ---- */
    PID_Reset(&ctrl->id_pid);
    PID_Reset(&ctrl->iq_pid);
    _dc_current_run(ctrl, ia_off, ib_off, I_ALIGN, 0.0f, ALIGN_TIME_MS);

    /* ---- Step 2：测 Rs（两电平闭环直流法） ---- */
    float vd1, id1, vd2, id2;
    _rs_sample(ctrl, ia_off, ib_off, RS_I1, &vd1, &id1);
    _rs_sample(ctrl, ia_off, ib_off, RS_I2, &vd2, &id2);
    if (fabsf(id2 - id1) < 1e-6f)
    {
        goto restore; /* 电流没拉开，测量失败 */
    }
    result->Rs = (vd2 - vd1) / (id2 - id1);

    /* 让电流回到 0，避免电感方波注入从较大初始电流开始 */
    _dc_current_run(ctrl, ia_off, ib_off, 0.0f, 0.0f, 50);

    /* ---- Step 3：测 Ld / Lq（高频方波电压注入） ---- */
    result->Ld = _measure_L(ctrl, ia_off, ib_off, 0);
    result->Lq = _measure_L(ctrl, ia_off, ib_off, 1);
    if (result->Ld <= 0.0f || result->Lq <= 0.0f)
    {
        goto restore;
    }

    /* ---- Step 4：测磁链（空转反电动势，复用现有速度环） ---- */
    /* 先关断 PWM 并等电流归零：否则重新使能后 adc_task 的电流零点校准
     * 会在有电流的情况下进行，导致磁链步电流测量带直流偏置、电机转不稳 */
    Set_PWM_CCR(4500, 4500, 4500);
    _delay_ms(50);

    /* 复位各 PID，清除前面直流/方波步骤遗留的积分，保证速度环平滑启动 */
    PID_Reset(&ctrl->id_pid);
    PID_Reset(&ctrl->iq_pid);
    PID_Reset(&ctrl->speed_pid);
    set_motor_enable(ctrl);
    set_motor_mode(ctrl, MOTOR_MODE_VELOCITY);
    set_motor_speed(ctrl, FLUX_TARGET_SPEED);

    /* 固定给一段时间让电机加速到目标转速附近 */
    _delay_ms(FLUX_ACCEL_MS);

    /* 采样 Vq / Iq / 速度 求平均 */
    {
        float vq_sum = 0.0f;
        float iq_sum = 0.0f;
        float vel_sum = 0.0f;
        const int flux_samples = 200;
        for (int i = 0; i < flux_samples; i++)
        {
            vq_sum += ctrl->Vq;
            iq_sum += ctrl->Iq;
            vel_sum += ctrl->current_velocity;
            _delay_ms(1);
        }
        float vq_avg = vq_sum / (float)flux_samples;
        float iq_avg = iq_sum / (float)flux_samples;
        float vel_avg = vel_sum / (float)flux_samples;

        /* 停止电机 */
        set_motor_speed(ctrl, 0.0f);
        set_motor_disable(ctrl);

        float omega_e = (float)ctrl->pole_pairs * vel_avg; /* 电角速度 rad/s */
        if (fabsf(omega_e) < 5.0f)
        {
            /* 没转起来/转速太低：打印实际转速，便于定位 */
            char dbg[64];
            int dn = sprintf(dbg, "flux fail: vel=%.2f omega=%.2f\r\n", vel_avg, omega_e);
            usart1_send_data((uint8_t *)dbg, (uint16_t)dn);
            goto restore;
        }
        /* 稳态、Id≈0：Vq ≈ Rs*Iq + ωe*ψf  =>  ψf = (Vq - Rs*Iq)/ωe */
        result->flux = (vq_avg - result->Rs * iq_avg) / omega_e;
    }

    result->ok = 1; /* 全部测量完成 */

restore:
    /* ---- Step 5：恢复现场 ---- */
    set_motor_disable(ctrl); /* 确保 PWM 全关 + PID 复位 */
    set_motor_mode(ctrl, saved_mode);
    set_motor_speed(ctrl, saved_target_velocity);
    if (saved_enabled)
    {
        set_motor_enable(ctrl);
    }
}
