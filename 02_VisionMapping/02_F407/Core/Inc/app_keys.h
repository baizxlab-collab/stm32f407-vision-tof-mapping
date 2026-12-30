#ifndef APP_KEYS_H
#define APP_KEYS_H
#include <stdint.h>
/* 事件由主循环消费，不在GPIO中断里操作电机或I2C。 */
typedef enum
{
    APP_KEY_NONE,
    APP_KEY_PREVIOUS,
    APP_KEY_NEXT,
    APP_KEY_CONFIRM,
    APP_KEY_BACK
} AppKeyEvent;
void AppKeys_Init(void);
AppKeyEvent AppKeys_Process(void);
#endif
