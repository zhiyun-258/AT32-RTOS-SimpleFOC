#include "at32f422_426_wk_config.h"
#include "my_led.h"

/*
 * LED 硬件配置
 *
 * 引脚已在 wk_gpio.c 中初始化为推挽输出：GPIOA PIN7
 */
#define LED_GPIO GPIOA
#define LED_PIN GPIO_PINS_7
#define LED_ACTIVE_LEVEL 1 /* 1 = 高电平点亮, 0 = 低电平点亮 */

/* 闪烁周期 */
#define LED_BLINK_PERIOD_MS 500UL

/*
 * SysTick 自由运行计数器参数（与 wk_system.c 保持一致）：
 *   - 时钟源 AHB/8 = 22.5MHz
 *   - 向下计数，溢出后从 0 跳回 TICK_COUNT_MAX
 */
#define TICK_COUNT_MAX 0xFFFFFFUL
extern volatile uint32_t ticks_count_us; /* 每微秒的 SysTick 计数, 在 wk_timebase_init() 里设置 */

/* 闪烁状态（非阻塞） */
static uint32_t led_last_tick = 0; /* 上次翻转时的 SysTick->VAL 快照 */
static uint8_t led_blink_inited = 0;

void led_on(void)
{
    if (LED_ACTIVE_LEVEL)
        gpio_bits_set(LED_GPIO, LED_PIN);
    else
        gpio_bits_reset(LED_GPIO, LED_PIN);
}

void led_off(void)
{
    if (LED_ACTIVE_LEVEL)
        gpio_bits_reset(LED_GPIO, LED_PIN);
    else
        gpio_bits_set(LED_GPIO, LED_PIN);
}

void led_toggle(void)
{
    gpio_bits_toggle(LED_GPIO, LED_PIN);
}

void led_set(uint8_t state)
{
    if (state)
        led_on();
    else
        led_off();
}

/*
 * 非阻塞 500ms 闪烁。
 *
 * 每次进主循环调用一次即可，函数本身不等待、不阻塞：
 * 读一次 SysTick->VAL，算出距上次翻转过了多久，
 * 到 500ms 就翻转 LED 并更新快照。
 */
void led_blink(void)
{
    uint32_t now, elapsed;

    /* 第一次调用只记录当前计数值，避免一上来就翻转 */
    if (led_blink_inited == 0)
    {
        led_last_tick = SysTick->VAL;
        led_blink_inited = 1;
        return;
    }

    now = SysTick->VAL;

    /* SysTick 向下计数：正常时 now <= last，溢出后 now > last */
    if (now <= led_last_tick)
        elapsed = led_last_tick - now;
    else
        elapsed = (TICK_COUNT_MAX - now) + led_last_tick + 1;

    /* 达到 500ms 对应的计数个数就翻转一次 */
    if (elapsed >= (LED_BLINK_PERIOD_MS * 1000UL * ticks_count_us))
    {
        led_toggle();
        led_last_tick = now;
    }
}
