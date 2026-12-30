#include "at32f422_426_wk_config.h"
#include "my_adc.h"
#include "FOC.h"
#include "Motor.h"
#include "FreeRTOS.h"
#include "task.h"
#include "filer.h"

extern TaskHandle_t Motor_vofa_task_handle;
extern float ia_filt, ib_filt, ic_filt;

volatile int16_t ia_adc;
volatile int16_t ib_adc;
volatile int32_t ia_adc_sum;
volatile int32_t ib_adc_sum;
volatile int32_t adc_count = 0;
volatile uint8_t adc_flag = 0;
volatile float ia = 0.0f;
volatile float ib = 0.0f;
volatile float ic = 0.0f;

#define VOFA_UPLOAD_DIV 20U

static volatile uint32_t vofa_div_counter = 0U;

void adc_task(void)
{
    BaseType_t hpw = pdFALSE;

    if (foc1.enabled == 0)
    {
        return;
    }

    ia_adc = adc_preempt_conversion_data_get(ADC1, ADC_PREEMPT_CHANNEL_1);
    ib_adc = adc_preempt_conversion_data_get(ADC1, ADC_PREEMPT_CHANNEL_2);

    if (adc_count < 1000)
    {
        ia_adc_sum += ia_adc;
        ib_adc_sum += ib_adc;
        adc_count++;
        if (adc_count == 1000)
        {
            ia_adc_sum = ia_adc_sum / 1000;
            ib_adc_sum = ib_adc_sum / 1000;
        }
        return;
    }
    ia = -((((float)(ia_adc - ia_adc_sum) / (float)(1 << 12))) * 3.3f) / 0.01f / 25.0f;
    ib = -((((float)(ib_adc - ib_adc_sum) / (float)(1 << 12))) * 3.3f) / 0.01f / 25.0f;
    ic = -ia - ib;
    // 滑动滤波
    Current_Slide_Filter(ia, ib, ic);
    // 更新电流数据
    motor_ia_ib_ic(&foc1, ia_filt, ib_filt, ic_filt);
    motor_foc_control(&foc1);
    // motor_foc(&foc1);
    // vTaskNotifyGiveFromISR(Motor_vofa_task_handle, &hpw);
    // portYIELD_FROM_ISR(hpw);
    if (++vofa_div_counter >= VOFA_UPLOAD_DIV)
    {
        vofa_div_counter = 0U;
        if (Motor_vofa_task_handle != NULL)
        {
            vTaskNotifyGiveFromISR(Motor_vofa_task_handle, &hpw);
            portYIELD_FROM_ISR(hpw);
        }
    }
}
