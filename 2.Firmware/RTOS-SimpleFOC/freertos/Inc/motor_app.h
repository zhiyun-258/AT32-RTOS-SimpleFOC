#ifndef __MOTOR_APP_H_
#define __MOTOR_APP_H_

#include <stdint.h>
#include "Motor.h"
#define MOTOR_QUEUE_LEN 5

// 电机命令
typedef enum
{
    MOTOR_CMD_SET_MODE = 1,
    MOTOR_CMD_SET_SPEED,
    MOTOR_CMD_SET_POSITION,
    MOTOR_CMD_STOP,
    MOTOR_CMD_IDENTIFY,      /* 电机参数辨识 */
    MOTOR_CMD_SET_TORQUE,    /* 设置力矩模式目标电流 (A) */
    MOTOR_CMD_SET_OPEN_IQ    /* 设置开环 Iq (A) */
} MOTOR_CMD_TYPR_T;
// 电机消息队列结构体
typedef struct
{
    MOTOR_CMD_TYPR_T type; // 命令类型
    Motor_Mode_t mode;     // 目标控制模式
    float value;           // 转速或角度
} motor_cmd_msg_t;

void Motor_OS_init(void);

#endif // __MOTOR_APP_H_
