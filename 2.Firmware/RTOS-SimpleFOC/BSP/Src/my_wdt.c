#include "FreeRTOS.h"
#include "task.h"
#include "at32f422_426_wdt.h"
#include "my_wdt.h"

void Watchdog_start(void)
{
    // 开启看门狗
    wdt_enable();
}

void Watchdog_Task(void *argument)
{
    (void)argument;

    while (1)
    {
        // 刷新独立看门狗计数器
        wdt_counter_reload();

        // 延时 100ms
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}
