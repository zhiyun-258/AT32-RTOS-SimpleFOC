#include "FOC.h"
#include "filer.h"
#include <math.h>
#include <stdbool.h>

#define sqrt_3 1.7320508f
#define sqrt_3_to_2 0.866025f
#define num2_to_3 0.66666f

// 逆park变换：d-q 轴电压 -> alpha-beta 轴电压
void inv_park(FOC_Controller_t *ctrl)
{
    ctrl->Valpha = ctrl->Vd * ctrl->cos_value - ctrl->Vq * ctrl->sin_value;
    ctrl->Vbeta = ctrl->Vd * ctrl->sin_value + ctrl->Vq * ctrl->cos_value;
}

// 逆clark变换：alpha-beta -> 三相电压/电流
void inv_clark(FOC_Controller_t *ctrl)
{
    ctrl->ia = ctrl->Valpha;
    ctrl->ib = -0.5f * ctrl->Valpha + sqrt_3_to_2 * ctrl->Vbeta;
    ctrl->ic = -0.5f * ctrl->Valpha - sqrt_3_to_2 * ctrl->Vbeta;
}

// clark变换：三相电流 -> alpha-beta
void clark(FOC_Controller_t *ctrl)
{
    ctrl->Ialpha = num2_to_3 * (ctrl->ia - 0.5f * (ctrl->ib + ctrl->ic));
    ctrl->Ibeta = sqrt_3_to_2 * (ctrl->ib - ctrl->ic) * num2_to_3;
}

// park变换：alpha-beta -> d-q 轴电流
void park(FOC_Controller_t *ctrl)
{
    ctrl->Id = ctrl->Ialpha * ctrl->cos_value + ctrl->Ibeta * ctrl->sin_value;
    ctrl->Iq = -ctrl->Ialpha * ctrl->sin_value + ctrl->Ibeta * ctrl->cos_value;
}

void svpwm(FOC_Controller_t *ctrl)
{
    /**********************扇区判断**************************/
    uint8_t N = 0;
    float Vref1 = ctrl->Vbeta;
    float K = 0;
    float X = 0;
    float Y = 0;
    float Z = 0;
    float T1 = 0, T2 = 0;
    float Vref2 = sqrt_3 * ctrl->Valpha - ctrl->Vbeta;
    float Vref3 = -sqrt_3 * ctrl->Valpha - ctrl->Vbeta;
    if (Vref1 > 0.0f)
    {
        N = N + 1;
    }
    if (Vref2 > 0.0f)
    {
        N = N + 2;
    }
    if (Vref3 > 0.0f)
    {
        N = N + 4;
    }
    /**********************作用时间计算**************************/
    K = sqrt_3 * ctrl->Tpwm / ctrl->Vdc;
    X = K * ctrl->Vbeta;
    Y = K * (sqrt_3 * 0.5f * ctrl->Valpha + 0.5f * ctrl->Vbeta);
    Z = K * (-sqrt_3 * 0.5f * ctrl->Valpha + 0.5f * ctrl->Vbeta);
    T1 = 0.0f, T2 = 0.0f;
    switch (N)
    {
    case 1:
        T1 = Z;
        T2 = Y;
        break;
    case 2:
        T1 = Y;
        T2 = -X;
        break;
    case 3:
        T1 = -Z;
        T2 = X;
        break;
    case 4:
        T1 = -X;
        T2 = Z;
        break;
    case 5:
        T1 = X;
        T2 = -Y;
        break;
    case 6:
        T1 = -Y;
        T2 = -Z;
        break;
    default:
        T1 = -Y;
        T2 = -Z;
        break;
    }
    float sum = T1 + T2;
    if (sum > ctrl->Tpwm)
    {
        T1 = ctrl->Tpwm * (T1 / sum);
        T2 = ctrl->Tpwm * (T2 / sum);
    }
    if (T1 < 0.0f)
    {
        T1 = 0.0f;
    }
    if (T2 < 0.0f)
    {
        T2 = 0.0f;
    }
    /**********************扇区矢量切换点确认**************************/
    float ta = (ctrl->Tpwm - (T1 + T2)) * 0.25f;
    float tb = ta + T1 * 0.5f;
    float tc = tb + T2 * 0.5f;
    switch (N)
    {
    case 1:
        ctrl->Tcmp1 = tb;
        ctrl->Tcmp2 = ta;
        ctrl->Tcmp3 = tc;
        break;
    case 2:
        ctrl->Tcmp1 = ta;
        ctrl->Tcmp2 = tc;
        ctrl->Tcmp3 = tb;
        break;
    case 3:
        ctrl->Tcmp1 = ta;
        ctrl->Tcmp2 = tb;
        ctrl->Tcmp3 = tc;
        break;
    case 4:
        ctrl->Tcmp1 = tc;
        ctrl->Tcmp2 = tb;
        ctrl->Tcmp3 = ta;
        break;
    case 5:
        ctrl->Tcmp1 = tc;
        ctrl->Tcmp2 = ta;
        ctrl->Tcmp3 = tb;
        break;
    case 6:
        ctrl->Tcmp1 = tb;
        ctrl->Tcmp2 = tc;
        ctrl->Tcmp3 = ta;
        break;
    default:
        ctrl->Tcmp1 = ctrl->Tpwm * 0.5f;
        ctrl->Tcmp2 = ctrl->Tpwm * 0.5f;
        ctrl->Tcmp3 = ctrl->Tpwm * 0.5f;
        break;
    }
    ctrl->Tcmp1 = float_limit(ctrl->Tcmp1, 0, ctrl->Tpwm * 0.5f);
    ctrl->Tcmp2 = float_limit(ctrl->Tcmp2, 0, ctrl->Tpwm * 0.5f);
    ctrl->Tcmp3 = float_limit(ctrl->Tcmp3, 0, ctrl->Tpwm * 0.5f);
}

// 输入电压单位 V，电流单位 A，机械角速度单位 rad/s
// 电感单位 H，磁链单位 Wb，母线电压单位 V
DQVoltage dq_feedforward_limit(
    float vd_pi, float vq_pi,
    float id, float iq,
    float omega_mech, int pole_pairs,
    float ld, float lq, float psi_f,
    float vdc, float ff_gain)
{
    DQVoltage out = {0.0f, 0.0f, false};

    if (vdc <= 0.0f || pole_pairs <= 0 ||
        ld < 0.0f || lq < 0.0f || psi_f < 0.0f)
    {
        return out;
    }

    // 前馈增益限制在 0~1
    if (ff_gain < 0.0f)
        ff_gain = 0.0f;
    if (ff_gain > 1.0f)
        ff_gain = 1.0f;

    // 机械角速度转换为电角速度
    const float omega_e =
        omega_mech * (float)pole_pairs;

    // 交叉耦合与反电动势前馈
    out.vd = vd_pi - ff_gain * omega_e * lq * iq;

    out.vq = vq_pi + ff_gain * omega_e *
                         (ld * id + psi_f);

    // SVPWM 线性调制区，预留 5% 电压裕量
    const float vmax =
        0.95f * 0.57735026919f * vdc;

    // dq 电压矢量统一限幅
    const float mag2 =
        out.vd * out.vd + out.vq * out.vq;

    if (mag2 > vmax * vmax)
    {
        const float scale = vmax / sqrtf(mag2);
        out.vd *= scale;
        out.vq *= scale;
        out.saturated = true;
    }

    return out;
}
