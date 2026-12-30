#ifndef _FOC_H
#define _FOC_H

#include <stdint.h>
#include "Motor.h"
#include "foc_lut.h"
#include "sin_cos.h"

#ifndef PI
#define PI 3.14159265358979f
#endif
#define deg2rad(a) (PI * (a) / 180.0f)
#define rad2deg(a) (180.0f * (a) / PI)

typedef struct
{
    float vd;
    float vq;
    uint8_t saturated;
} DQVoltage;

void inv_park(FOC_Controller_t *ctrl);
void inv_clark(FOC_Controller_t *ctrl);
void clark(FOC_Controller_t *ctrl);
void park(FOC_Controller_t *ctrl);
void svpwm(FOC_Controller_t *ctrl);

// 输入电压单位 V，电流单位 A，机械角速度单位 rad/s
// 电感单位 H，磁链单位 Wb，母线电压单位 V
DQVoltage dq_feedforward_limit(
    float vd_pi, float vq_pi,
    float id, float iq,
    float omega_mech, int pole_pairs,
    float ld, float lq, float psi_f,
    float vdc, float ff_gain);

#endif //  _FOC_H
