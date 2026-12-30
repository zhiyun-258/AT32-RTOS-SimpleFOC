#include "at32f422_426_wk_config.h"
#include "wk_tmr.h"
#include "my_tim.h"

void Set_PWM_CCR(uint32_t Tcmp1, uint32_t Tcmp2, uint32_t Tcmp3)
{
    tmr_channel_value_set(TMR1, TMR_SELECT_CHANNEL_1, Tcmp1);
    tmr_channel_value_set(TMR1, TMR_SELECT_CHANNEL_2, Tcmp2);
    tmr_channel_value_set(TMR1, TMR_SELECT_CHANNEL_3, Tcmp3);
}

void get_encoder_value(uint16_t *value)
{
    /* Deprecated TMR3/ABZ read path. The MT6701 on this hardware is in SSI mode
       and is read by my_mt6701.c over SPI1; main.c no longer initializes TMR3. */
    *value = tmr_counter_value_get(TMR3);
}
