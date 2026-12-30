#include "at32f422_426_wk_config.h"
#include "vofa.h"
#include "FOC.h"
#include "string.h"
#include "my_usart.h"
#include "my_tim.h"
#include "my_mt6701.h"
#include "Motor.h"
#define VOFA_FRAME_TAIL 0x7F800000u
extern FOC_Controller_t foc1;
extern float ia_filt, ib_filt, ic_filt;
void Vofa_Send_PWM_Compare(void)
{
    float Frame[9];
    const uint32_t tail = VOFA_FRAME_TAIL;
    // Frame[0] = foc1.ia;
    // Frame[1] = foc1.ib;
    Frame[0] = ia_filt;
    Frame[1] = ib_filt;
    Frame[2] = foc1.Iq_ref;
    Frame[3] = foc1.Iq;
    Frame[4] = foc1.target_velocity;
    Frame[5] = foc1.current_velocity;
    Frame[6] = foc1.target_position;
    Frame[7] = foc1.current_position;
    memcpy(&Frame[8], &tail, sizeof(tail));

    usart1_send_data((uint8_t *)Frame, sizeof(Frame));
}
