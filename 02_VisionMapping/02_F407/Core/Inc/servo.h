#ifndef __SERVO_H__
#define __SERVO_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "tim.h"

#define SERVO_MIN_PULSE_US 1000U
#define SERVO_MAX_PULSE_US 2000U
#define SERVO_CENTER_PULSE_US 1500U
/* This installation uses a servo with approximately 90 degrees total travel. */
#define SERVO_MAX_ANGLE_DEG 90U
#define SERVO_CENTER_ANGLE_DEG 45U

HAL_StatusTypeDef Servo_Init(TIM_HandleTypeDef *timer, uint32_t channel);
void Servo_SetAngle(uint8_t angle_degrees);
void Servo_SetPulseUs(uint16_t pulse_us);
uint8_t Servo_GetAngle(void);
uint16_t Servo_GetPulseUs(void);

#ifdef __cplusplus
}
#endif

#endif
