#include "sin_cos.h"

static const uint16_t sine_array[65] = {
    0, 804, 1608, 2411, 3212, 4011, 4808, 5602,
    6393, 7180, 7962, 8740, 9512, 10279, 11039, 11793,
    12540, 13279, 14010, 14733, 15447, 16151, 16846, 17531,
    18205, 18868, 19520, 20160, 20788, 21403, 22006, 22595,
    23170, 23732, 24279, 24812, 25330, 25833, 26320, 26791,
    27246, 27684, 28106, 28511, 28899, 29269, 29622, 29957,
    30274, 30572, 30853, 31114, 31357, 31581, 31786, 31972,
    32138, 32286, 32413, 32522, 32610, 32679, 32729, 32758,
    32768};

static inline float normalize_angle(float a)
{
    while (a >= _2PI)
        a -= _2PI;

    while (a < 0.0f)
        a += _2PI;

    return a;
}

float _sin(float a)
{
    int32_t t1;
    int32_t t2;

    a = normalize_angle(a);

    uint32_t phase =
        (uint32_t)(a * (256.0f * 256.0f / _2PI));

    uint32_t frac = phase & 0xffu;
    uint32_t index = (phase >> 8) & 0xffu;

    if (index < 64u)
    {
        t1 = sine_array[index];
        t2 = sine_array[index + 1u];
    }
    else if (index < 128u)
    {
        t1 = sine_array[128u - index];
        t2 = sine_array[127u - index];
    }
    else if (index < 192u)
    {
        t1 = -(int32_t)sine_array[index - 128u];
        t2 = -(int32_t)sine_array[index - 127u];
    }
    else
    {
        t1 = -(int32_t)sine_array[256u - index];
        t2 = -(int32_t)sine_array[255u - index];
    }

    int32_t interpolated =
        t1 + (((t2 - t1) * (int32_t)frac) >> 8);

    return (float)interpolated / 32768.0f;
}

float _cos(float a)
{
    a += _PI_2;

    if (a >= _2PI)
        a -= _2PI;

    return _sin(a);
}

void _sincos(float a, float *s, float *c)
{
    a = normalize_angle(a);

    *s = _sin(a);

    a += _PI_2;
    if (a >= _2PI)
        a -= _2PI;

    *c = _sin(a);
}
