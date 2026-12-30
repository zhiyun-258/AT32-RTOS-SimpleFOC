#include "at32f422_426_wk_config.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "my_key.h"
#include "timers.h"

#define KEY_SCAN_PERIOD_MS 10U
#define KEY_DEBOUNCE_SCANS 2U
#define KEY_QUEUE_LENGTH (KEY_ID_COUNT * 4U)

typedef enum
{
    KEY_IDLE = 0,
    KEY_PRESS_FILTER,
    KEY_PRESSED,
    KEY_RELEASE_FILTER
} KeyState_t;

typedef struct
{
    gpio_type *port;
    uint16_t pin;
    KeyState_t state;
    uint8_t count;
} Key_t;

// 每个按键拥有独立状态和计数器
static Key_t keys[KEY_ID_COUNT] = {
    {GPIOB, GPIO_PINS_1, KEY_IDLE, 0},
    {GPIOB, GPIO_PINS_2, KEY_IDLE, 0}};

QueueHandle_t key_event_queue = NULL;
static TimerHandle_t key_scan_timer = NULL;

static void Key_SendEvent(KeyId_t id, KeyEventType_t type)
{
    KeyEvent_t event = {id, type};

    // 软件定时器回调不可阻塞
    (void)xQueueSend(key_event_queue, &event, 0);
}

// 按键逻辑判断
void key_update(Key_t *key, KeyId_t id)
{
    // 读取按键
    uint8_t down = gpio_input_data_bit_read(key->port, key->pin);
    // 状态机
    switch (key->state)
    {
        // 空闲状态判断按键是否按下
    case KEY_IDLE:
        if (down == 0)
        {
            key->count = 0;
            key->state = KEY_PRESS_FILTER;
        }
        /* code */
        break;
        // 按键按下消抖
    case KEY_PRESS_FILTER:
        if (down == 1) // 如果抖动
        {
            key->state = KEY_IDLE; // 重新返回状态1
            key->count = 0;
        }
        else if (++key->count > KEY_DEBOUNCE_SCANS) // 计算按下事件
        {
            // 确定按键按下
            key->state = KEY_PRESSED;
            key->count = 0;
            Key_SendEvent(id, KEY_EVENT_PRESS);
        }
        /* code */
        break;
        // 按键按下进行松手检测
    case KEY_PRESSED:
        if (down == 1)
        {
            key->state = KEY_RELEASE_FILTER;
            key->count = 0;
        }
        /* code */
        break;
    case KEY_RELEASE_FILTER:
        if (down == 0) // 持续按下
        {
            key->state = KEY_PRESSED;
            key->count = 0;
        }
        else if (++key->count > KEY_DEBOUNCE_SCANS) // 松手时机累计
        {
            key->state = KEY_IDLE; // 确认松手
            key->count = 0;
            Key_SendEvent(id, KEY_EVENT_RELEASE);
        }
        /* code */
        break;
    default:
        break;
    }
}

// FreeRTOS 软件定时器回调
static void Key_TimerCallback(TimerHandle_t timer)
{
    (void)timer;

    for (uint32_t i = 0; i < (uint32_t)KEY_ID_COUNT; ++i)
    {

        key_update(&keys[i], (KeyId_t)i);
    }
}

// 创建按键队列，软件定时器任务，启动软件定时器
void key_start(void)
{
    const TickType_t period_ticks = pdMS_TO_TICKS(KEY_SCAN_PERIOD_MS);
    key_event_queue = xQueueCreate((UBaseType_t)KEY_QUEUE_LENGTH, sizeof(KeyEvent_t));
    key_scan_timer = xTimerCreate("KeyScan", period_ticks, pdTRUE, NULL, Key_TimerCallback);
    xTimerStart(key_scan_timer, 0);
}
