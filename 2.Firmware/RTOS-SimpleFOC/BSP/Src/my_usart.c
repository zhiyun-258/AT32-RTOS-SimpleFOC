#include "at32f422_426_wk_config.h"
#include "wk_usart.h"
#include "wk_dma.h"
#include "my_usart.h"
#include "stdio.h"
#include "string.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"
#include "Motor.h"
#include "motor_app.h"

extern void send_mesage_motor(motor_cmd_msg_t *data);

static uint8_t s_usart1_dma_buffer[USART1_RX_BUF_SIZE]; // DMA缓存数组
static QueueHandle_t s_usart1_rx_queue = NULL;          // 接收队列句柄
volatile uint32_t usart1_queue_full_count = 0;          // 队列满计数
volatile uint32_t usart1_dma_error_count = 0;           // 错误计数

static QueueHandle_t s_usart1_tx_queue = NULL;      // 发送队列句柄
static SemaphoreHandle_t s_usart1_tx_done = NULL;   // 发送信号量
static uint8_t s_usart1_tx_buf[USART1_TX_BUF_SIZE]; // 建议 128/256

/* 协议解析器 */
static struct
{
    parse_state_t state;
    uint8_t len;
    uint8_t cmd;
    uint8_t count;
    uint8_t data[MAX_PAYLOAD_LEN];
} parser;

/* 复位解析器 */
static void parser_reset(void)
{
    parser.state = WAIT_HEAD1;
    parser.len = 0;
    parser.count = 0;
}

// 初始化队列和二至信号量
void usart_queue_semaphero_init(void)
{
    // 创建接收消息队列
    s_usart1_rx_queue = xQueueCreate(USART1_RX_QUEUE_LEN, sizeof(usart1_rx_frame_t));
    // 创建发送消息队列
    s_usart1_tx_queue = xQueueCreate(USART1_TX_BUF_SIZE, sizeof(char));
    // 创建信号量
    s_usart1_tx_done = xSemaphoreCreateBinary();
}

// 消息队列写数据 生产者
int usart1_send_data(uint8_t *buf, uint16_t len)
{
    if (s_usart1_tx_queue != NULL)
    {
        for (int i = 0; i < len; i++)
        {
            if (xQueueSend(s_usart1_tx_queue, &buf[i], 0) != pdPASS)
            {
                return -1;
            }
        }
    }
    return 0;
}

// 启动一次 DMA 发送
static void usart1_tx_start(uint16_t len)
{
    dma_channel_enable(DMA1_CHANNEL2, FALSE);
    wk_dma_channel_config(DMA1_CHANNEL2, (uint32_t)&USART1->dt, (uint32_t)s_usart1_tx_buf, len);
    dma_channel_enable(DMA1_CHANNEL2, TRUE);
}

// 启动DMA接收数据
void usart1_start_dma(void)
{
    dma_channel_enable(DMA1_CHANNEL3, FALSE);
    wk_dma_channel_config(DMA1_CHANNEL3, (uint32_t)&USART1->dt, (uint32_t)s_usart1_dma_buffer, USART1_RX_BUF_SIZE);
    dma_channel_enable(DMA1_CHANNEL3, TRUE);
}

// 串口空闲中断中执行这个函数 生产者
void usart1_copy_buffer(void)
{
    BaseType_t higher_priority_task_woken = pdFALSE;
    usart1_rx_frame_t frame = {0};

    // 关闭DMA 处理数据
    dma_channel_enable(DMA1_CHANNEL3, FALSE);
    uint16_t remain_data_num = dma_data_number_get(DMA1_CHANNEL3);
    if (remain_data_num < USART1_RX_BUF_SIZE && s_usart1_rx_queue != NULL)
    {
        frame.len = USART1_RX_BUF_SIZE - remain_data_num;
        if (frame.len > 0)
        {
            // 拷贝数据
            memcpy(frame.data, s_usart1_dma_buffer, frame.len);
            // 发送数据到消息队列
            if (xQueueSendFromISR(s_usart1_rx_queue, &frame, &higher_priority_task_woken) != pdPASS)
            {
                usart1_queue_full_count++;
            }
        }
    }
    else
    {
        usart1_dma_error_count++;
    }
    // 清除buffer
    memset(s_usart1_dma_buffer, 0, USART1_RX_BUF_SIZE);
    // 重启DMA
    dma_data_number_set(DMA1_CHANNEL3, USART1_RX_BUF_SIZE);
    dma_channel_enable(DMA1_CHANNEL3, TRUE);
    // 切换任务
    portYIELD_FROM_ISR(higher_priority_task_woken);
}

// 串口回显测试
void usart1_test(void)
{
}

// dma重启
void usart1_dma_reset(void)
{
    dma_channel_enable(DMA1_CHANNEL3, FALSE);
    dma_data_number_set(DMA1_CHANNEL3, USART1_RX_BUF_SIZE);
    dma_channel_enable(DMA1_CHANNEL3, TRUE);
}

uint32_t led_test_flag = 0;
/* 命令执行函数 */
static void usart1_execute_cmd(uint8_t cmd, const uint8_t *data, uint8_t len)
{
    float value = 0.0f;
    motor_cmd_msg_t frame = {(MOTOR_CMD_TYPR_T)0}; /* type==0 表示无效命令 */
    switch (cmd)
    {
    case 0x10: // LED
        if (len == 1U)
        {
            if (data[0] == 0x01)
            {
                usart1_send_data("LED ON!/r/n", sizeof("LED ON!/r/n"));
                led_test_flag = 1;
            }
            else if (data[0] == 0x00)
            {
                usart1_send_data("LED OFF!/r/n", sizeof("LED OFF!/r/n"));
                led_test_flag = 0;
            }
        }
        break;
    case 0x32: /* 切换控制模式 */
        if (len != 1U || data == NULL || data[0] > MOTOR_MODE_OPEN)
            return;
        frame.type = MOTOR_CMD_SET_MODE;
        frame.mode = (Motor_Mode_t)data[0];
        break;
    case 0x30: /* 设置速度 */
        if (data == NULL || data[0] > MOTOR_MODE_POSITION)
        {
            return;
        }
        frame.mode = MOTOR_MODE_VELOCITY; /// ！！！
        frame.type = MOTOR_CMD_SET_SPEED; /// ！！！
        memcpy(&value, data, sizeof(value));
        frame.value = value;
        break;
    case 0x31: /* 普通停止 */
        if (len != 0U)
            return;
        frame.type = MOTOR_CMD_STOP;
        break;
    case 0x33: /* 设置角度 */
        if (len != 4U || data == NULL ||
            sizeof(float) != 4U)
            return;
        frame.mode = MOTOR_MODE_POSITION;    /// ！！！
        frame.type = MOTOR_CMD_SET_POSITION; /// ！！！
        memcpy(&value, data, sizeof(value));
        frame.value = value * (3.14159265358979f / 180.0f); /* 度 -> 弧度 */
        break;
    case 0x34: /* 电机参数辨识（无参数） */
        if (len != 0U)
            return;
        frame.type = MOTOR_CMD_IDENTIFY;
        break;
    case 0x35: /* 设置力矩模式目标电流 (A) */
        if (len != 4U || data == NULL || sizeof(float) != 4U)
            return;
        frame.type = MOTOR_CMD_SET_TORQUE;
        memcpy(&value, data, sizeof(value));
        frame.value = value;
        break;
    case 0x36: /* 设置开环 Iq (A) */
        if (len != 4U || data == NULL || sizeof(float) != 4U)
            return;
        frame.type = MOTOR_CMD_SET_OPEN_IQ;
        memcpy(&value, data, sizeof(value));
        frame.value = value;
        break;
    default:
        break;
    }
    /* 只发送有效命令（type != 0），避免塞垃圾帧 */
    if (frame.type != (MOTOR_CMD_TYPR_T)0)
    {
        send_mesage_motor(&frame);
    }
}
// 数据解析
static void parser_input(uint8_t byte)
{
    // 寻找帧头 协议数据长度作为接收结束协议的条件
    switch (parser.state)
    {
    case WAIT_HEAD1: // 第一个帧头
        if (byte == 0xAA)
        {
            parser.state = WAIT_HEAD2;
        }
        break;
    case WAIT_HEAD2: // 第二个帧头
        if (byte == 0x55)
        {
            parser.state = WAIT_LEN;
        }
        break;
    case WAIT_LEN: // 数据长度
        if (byte > MAX_PAYLOAD_LEN)
        {
            // 数据错误复位
            parser_reset();

            // 数据错误恰好时帧头
            if (byte == 0xAA)
                parser.state = WAIT_HEAD2;
        }
        else
        {
            parser.len = byte;
            parser.count = 0;
            parser.state = WAIT_CMD;
        }
        break;
    case WAIT_CMD: // 命令
        parser.cmd = byte;
        if (parser.len == 0)
        {
            /* 无参数指令，直接执行 */
            usart1_execute_cmd(parser.cmd, parser.data, 0);
            parser_reset();
        }
        else
        {
            parser.state = WAIT_DATA;
        }
        break;
    case WAIT_DATA: // 接收数据
        parser.data[parser.count++] = byte;
        if (parser.count == parser.len)
        {
            /* 收齐所有参数，执行命令 */
            usart1_execute_cmd(parser.cmd, parser.data, parser.len);
            parser_reset();
        }
        break;
    default:
        parser_reset();
        break;
    }
}
// 处理接收到的数据帧
static void usart1_process_frame(const usart1_rx_frame_t *frame)
{
    if (frame == NULL || frame->len > USART1_RX_BUF_SIZE)
    {
        return;
    }
    for (int i = 0; i < frame->len; i++)
    {
        parser_input(frame->data[i]);
    }
}
// 传口处理任务
void usart1_rx_task(void *argument)
{
    usart1_rx_frame_t frame = {0};
    // 开启第一次DMA搬运数据
    usart1_start_dma();
    while (1)
    {
        // 消息队列消费者
        if (s_usart1_rx_queue != NULL && xQueueReceive(s_usart1_rx_queue, &frame, portMAX_DELAY) == pdPASS)
        {
            usart1_process_frame(&frame);
        }
    }
}
// 串口发送任务
void usart1_tx_task(void *argument)
{
    uint8_t byte;
    while (1)
    {
        // 接收其他任务写入的数据
        if (s_usart1_tx_queue == NULL || xQueueReceive(s_usart1_tx_queue, &byte, portMAX_DELAY) != pdPASS)
        {
            continue;
        }
        uint16_t n = 1;
        s_usart1_tx_buf[0] = byte;
        // 读取数据到DMA发送缓存区
        while (s_usart1_tx_queue != NULL && n < USART1_TX_BUF_SIZE && xQueueReceive(s_usart1_tx_queue, &byte, 0) == pdPASS)
        {
            s_usart1_tx_buf[n++] = byte;
        }
        // 启动DMA串口发送
        usart1_tx_start(n);
        if (s_usart1_tx_done != NULL)
        {
            // 获取信号量
            xSemaphoreTake(s_usart1_tx_done, portMAX_DELAY);
        }
    }
}
// DMA中断释放信号量
void tx_dma_irq(void)
{
    BaseType_t hpw = pdFALSE;
    if (s_usart1_tx_done != NULL)
    {
        // 释放信号量
        xSemaphoreGiveFromISR(s_usart1_tx_done, &hpw);
    }
    portYIELD_FROM_ISR(hpw);
}
