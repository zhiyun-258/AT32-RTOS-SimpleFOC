/**
 * @file    motor_identify.h
 * @brief   电机参数辨识接口：测量相电阻 Rs、d/q 轴电感 Ld/Lq、永磁体磁链 flux。
 *
 * 说明：
 *  - 提供阻塞式单函数 motor_identify_run()，调用一次即可完成全部辨识。
 *  - 结果仅返回，不自动写回 FOC 前馈参数，由调用者自行使用（打印或回填）。
 *  - 磁链测量需要电机空转（轴端无负载/无制动），调用前请确保安全。
 */

#ifndef __MOTOR_IDENTIFY_H
#define __MOTOR_IDENTIFY_H

#include <stdint.h>
#include "Motor.h" /* FOC_Controller_t */

/* 电机参数辨识结果 */
typedef struct
{
    float Rs;    /* 相电阻 (Ω) */
    float Ld;    /* d 轴电感 (H) */
    float Lq;    /* q 轴电感 (H) */
    float flux;  /* 永磁体磁链 (Wb) */
    uint8_t ok;  /* 1 = 辨识成功；0 = 失败（如磁链步超时或转速过低） */
} MotorIdentify_Result_t;

/**
 * @brief  阻塞式电机参数辨识。
 *
 * 依次完成：
 *   1) 转子对齐 + 相电阻 Rs 测量（两电平闭环直流法）
 *   2) d/q 轴电感 Ld/Lq 测量（高频方波电压注入法）
 *   3) 永磁体磁链 flux 测量（空转反电动势法，复用现有速度环）
 *
 * 特性：
 *  - 全程约 2~4 秒，期间自行读取 ADC、写入 PWM，并自行喂独立看门狗。
 *  - 辨识结束后恢复调用前的电机使能/模式/目标速度。
 *
 * @param ctrl    电机 FOC 控制器指针，一般传入 &foc1。
 * @param result  结果输出指针，函数返回后写入各参数及 ok 标志。
 *
 * @note 磁链测量会让电机空转，调用前确保轴端无负载/无制动、运行时周围无人手。
 */
void motor_identify_run(FOC_Controller_t *ctrl, MotorIdentify_Result_t *result);

#endif /* __MOTOR_IDENTIFY_H */
