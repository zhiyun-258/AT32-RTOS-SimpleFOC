#ifndef __FILER_H
#define __FILER_H

#include "FOC.h"
#include "sin_cos.h"

float float_limit(float value, float min_value, float max_value);
float cycle_diff(float diff, float cycle);
float wrap_2pi(float angle);
float speed_filter(float rpm_raw);
void Current_Slide_Filter(float ia, float ib, float ic);

#endif //  __FILER_H
