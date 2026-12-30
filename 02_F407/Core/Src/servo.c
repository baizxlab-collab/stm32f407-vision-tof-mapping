#include "servo.h"

static TIM_HandleTypeDef *s_timer = NULL;
static uint32_t s_channel = TIM_CHANNEL_1;
static uint16_t s_pulse_us = SERVO_CENTER_PULSE_US;
static uint8_t s_angle_degrees = SERVO_CENTER_ANGLE_DEG;

HAL_StatusTypeDef Servo_Init(TIM_HandleTypeDef *timer, uint32_t channel)
{
  if ((timer == NULL) ||
      ((channel != TIM_CHANNEL_1) && (channel != TIM_CHANNEL_2) &&
       (channel != TIM_CHANNEL_3) && (channel != TIM_CHANNEL_4)))
  {
    return HAL_ERROR;
  }

  s_timer = timer;
  s_channel = channel;
  Servo_SetAngle(SERVO_CENTER_ANGLE_DEG);
  return HAL_TIM_PWM_Start(s_timer, s_channel);
}

void Servo_SetAngle(uint8_t angle_degrees)
{
  uint32_t pulse;

  if (angle_degrees > SERVO_MAX_ANGLE_DEG)
  {
    angle_degrees = SERVO_MAX_ANGLE_DEG;
  }

  pulse = SERVO_MIN_PULSE_US +
          (((uint32_t)angle_degrees *
            (SERVO_MAX_PULSE_US - SERVO_MIN_PULSE_US)) / SERVO_MAX_ANGLE_DEG);
  Servo_SetPulseUs((uint16_t)pulse);
  s_angle_degrees = angle_degrees;
}

void Servo_SetPulseUs(uint16_t pulse_us)
{
  if (pulse_us < SERVO_MIN_PULSE_US)
  {
    pulse_us = SERVO_MIN_PULSE_US;
  }
  else if (pulse_us > SERVO_MAX_PULSE_US)
  {
    pulse_us = SERVO_MAX_PULSE_US;
  }

  s_pulse_us = pulse_us;
  s_angle_degrees = (uint8_t)(((uint32_t)(pulse_us - SERVO_MIN_PULSE_US) *
                               SERVO_MAX_ANGLE_DEG) /
                              (SERVO_MAX_PULSE_US - SERVO_MIN_PULSE_US));
  if (s_timer != NULL)
  {
    __HAL_TIM_SET_COMPARE(s_timer, s_channel, pulse_us);
  }
}

uint8_t Servo_GetAngle(void)
{
  return s_angle_degrees;
}

uint16_t Servo_GetPulseUs(void)
{
  return s_pulse_us;
}
