#ifndef __MY_KEY_H__
#define __MY_KEY_H__

#include <stdint.h>

typedef enum
{
    KEY_ID_1 = 0,
    KEY_ID_2,
    KEY_ID_COUNT
} KeyId_t;

typedef enum
{
    KEY_EVENT_PRESS = 1,
    KEY_EVENT_RELEASE
} KeyEventType_t;

typedef struct
{
    KeyId_t id;
    KeyEventType_t type;
} KeyEvent_t;

void key_start(void);

#endif // !__MY_KEY_H__
