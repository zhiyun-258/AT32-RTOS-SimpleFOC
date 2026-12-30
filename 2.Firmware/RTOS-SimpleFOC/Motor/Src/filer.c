#include "filer.h"

// float 类型参数限幅
float float_limit(float value, float min_value, float max_value)
{
    if (value < min_value)
    {
        return min_value;
    }
    if (value > max_value)
    {
        return max_value;
    }
    return value;
}

// 修正最短差值
float cycle_diff(float diff, float cycle)
{
    if (diff > (cycle / 2))
        diff -= cycle;
    else if (diff < (-cycle / 2))
        diff += cycle;
    return diff;
}

float wrap_2pi(float angle)
{
    while (angle >= _2PI)
    {
        angle -= _2PI;
    }
    while (angle < 0.0f)
    {
        angle += _2PI;
    }
    return angle;
}

// 速度低通滤波
float speed_filter(float rpm_raw)
{
    static float rpm_filt = 0.0f;

    const float alpha = 0.15f;

    rpm_filt += alpha * (rpm_raw - rpm_filt);

    return rpm_filt;
}
#define FILTER_TIMES 5
uint8_t filter_index = 0;
float ia_filter_buf[FILTER_TIMES];
float ib_filter_buf[FILTER_TIMES];
float ic_filter_buf[FILTER_TIMES];
float ia_filt = 0.0f, ib_filt = 0.0f, ic_filt = 0.0f;
// 滑动均值：每次新增一个采样值，剔除最旧的，计算平均值（兼顾实时性和滤波效果）
void Current_Slide_Filter(float ia, float ib, float ic)
{
    // 循环覆盖滤波缓冲区
    ia_filter_buf[filter_index] = ia;
    ib_filter_buf[filter_index] = ib;
    ic_filter_buf[filter_index] = ic;
    // 索引自增，超过次数则清零（循环）
    filter_index = (filter_index + 1) % FILTER_TIMES;

    // 计算滑动平均值
    float sum_u = 0, sum_v = 0, sum_bus = 0;
    for (uint8_t i = 0; i < FILTER_TIMES; i++)
    {
        sum_u += ia_filter_buf[i];
        sum_v += ib_filter_buf[i];
        sum_bus += ic_filter_buf[i];
    }
    // 存储滤波后的电流值
    ia_filt = sum_u / FILTER_TIMES;
    ib_filt = sum_v / FILTER_TIMES;
    ic_filt = sum_bus / FILTER_TIMES;
}
