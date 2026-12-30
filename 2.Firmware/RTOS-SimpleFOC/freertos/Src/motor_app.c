#include "motor_app.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "at32f422_426_wk_config.h"
#include "Motor.h"
#include "vofa.h"
#include "my_usart.h"
#include "my_key.h"
#include "my_led.h"
#include "motor_identify.h"
#include "stdio.h"

extern void Vofa_Send_PWM_Compare(void);
extern uint32_t led_test_flag;

static uint32_t g_motor_cmd_drop_count = 0; // 电机控制消息队列失败次数

// 接收队列句柄
static QueueHandle_t s_motor_queue = NULL;

// 发送消息队列
void send_mesage_motor(motor_cmd_msg_t *data)
{
    if (s_motor_queue != NULL)
    {
        if (xQueueSend(s_motor_queue, data, 0) != pdPASS)
        {
            ++g_motor_cmd_drop_count;
        }
    }
}

// 消息队列初始化
void Motor_OS_init(void)
{
    s_motor_queue = xQueueCreate(MOTOR_QUEUE_LEN, sizeof(motor_cmd_msg_t));
}

// 电机控制任务
void Motor_control_task(void *argument)
{
    motor_cmd_msg_t frame;
    // set_motor_mode(&foc1, MOTOR_MODE_VELOCITY);
    // set_motor_torque(&foc1, 0.5);
    // set_motor_speed(&foc1, 15);

    while (1)
    {
        // 消息队列消费者
        if (s_motor_queue != NULL && xQueueReceive(s_motor_queue, &frame, portMAX_DELAY) == pdPASS)
        {
            switch (frame.type)
            {
            case MOTOR_CMD_SET_MODE: // 切换电机运行状态
                /* code */
                if (frame.mode <= MOTOR_MODE_OPEN && foc1.mode != frame.mode)
                {
                    // 失能电机
                    set_motor_disable(&foc1);
                    // 切换模式
                    set_motor_mode(&foc1, frame.mode);
                    // 使能电机
                    set_motor_enable(&foc1);
                }
                break;
            case MOTOR_CMD_SET_SPEED: // 电机速度模式切换速度
                if (foc1.mode == MOTOR_MODE_VELOCITY)
                {
                    // 设置电机速度
                    set_motor_speed(&foc1, frame.value);
                }
                else
                {
                    usart1_send_data("SPEED MODE ERROR !!!\r\n", sizeof("SPEED MODE ERROR !!!\r\n"));
                }
                /* code */
                break;
            case MOTOR_CMD_SET_POSITION: // 电机位置模式设置角度
                if (foc1.mode == MOTOR_MODE_POSITION)
                {
                    // 设置电机速度
                    set_motor_posion(&foc1, frame.value);
                }
                else
                {
                    usart1_send_data("POSITION MODE ERROR !!!\r\n", sizeof("POSITION MODE ERROR !!!\r\n"));
                }
                /* code */
                break;
            case MOTOR_CMD_STOP: // 电机停止
                set_motor_disable(&foc1);
                /* code */
                break;
            case MOTOR_CMD_IDENTIFY: // 电机参数辨识（阻塞 2~4 秒）
            {
                MotorIdentify_Result_t id_result;
                motor_identify_run(&foc1, &id_result);

                char id_buf[96];
                int id_len = sprintf(id_buf, "Rs=%.4f Ld=%.6f Lq=%.6f flux=%.6f ok=%d\r\n",
                                     id_result.Rs, id_result.Ld, id_result.Lq,
                                     id_result.flux, id_result.ok);
                usart1_send_data((uint8_t *)id_buf, (uint16_t)id_len);
                break;
            }
            case MOTOR_CMD_SET_TORQUE: // 设置力矩模式目标电流 (A)
                if (foc1.mode == MOTOR_MODE_TORQUE)
                {
                    set_motor_torque(&foc1, frame.value);
                }
                else
                {
                    usart1_send_data("TORQUE MODE ERROR !!!\r\n", sizeof("TORQUE MODE ERROR !!!\r\n"));
                }
                break;
            case MOTOR_CMD_SET_OPEN_IQ: // 设置开环 Iq (A)
                foc1.open_iq_ref = frame.value;
                break;
            default:
                break;
            }
        }
    }
}

// 上传数据任务
void Motor_vofa_task(void *argument)
{
    while (1)
    {
        // ADC完成数据处理 使用任务同时触发发送数据的任务
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        // 数据发送
        Vofa_Send_PWM_Compare();
    }
}
