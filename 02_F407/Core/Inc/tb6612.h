#ifndef TB6612_H
#define TB6612_H
#include <stdint.h>
void TB6612_EarlySafeInit(void);
uint8_t TB6612_Init(void);
void TB6612_Apply(int16_t left, int16_t right);
/* 中断内只关STBY和清CCR，不发送串口、不等待。 */
void TB6612_CutoffISR(void);
#endif
