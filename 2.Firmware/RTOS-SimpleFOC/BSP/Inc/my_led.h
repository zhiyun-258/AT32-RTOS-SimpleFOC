#ifndef __MY_LED_H_
#define __MY_LED_H_

#include <stdint.h>

void led_on(void);
void led_off(void);
void led_toggle(void);
void led_set(uint8_t state); /* 0 = off, 1 = on */
void led_blink(void);        /* 非阻塞 500ms 闪烁, 在主循环里周期性调用 */

#endif // !__MY_LED_H_
