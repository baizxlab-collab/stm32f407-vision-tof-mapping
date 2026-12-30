#ifndef PAN_MOTOR_H
#define PAN_MOTOR_H

#include "main.h"

void PanMotor_RxByte(uint8_t byte);
uint8_t PanMotor_SetMoveSpeedRpm(uint16_t rpm);
uint16_t PanMotor_GetMoveSpeedRpm(void);
void PanMotor_RxError(void);
HAL_StatusTypeDef PanMotor_Enable(void);
HAL_StatusTypeDef PanMotor_MoveRelativePulses(int32_t pulses);
HAL_StatusTypeDef PanMotor_Stop(void);
HAL_StatusTypeDef PanMotor_QueryPosition(void);
HAL_StatusTypeDef PanMotor_QueryStatus(void);
uint32_t PanMotor_PulsesForAngle(int16_t angle_deg);
uint32_t PanMotor_EstimatedMoveMs(uint32_t pulse_count);
uint32_t PanMotor_PositionSequence(void);
uint32_t PanMotor_StatusSequence(void);
uint8_t PanMotor_GetPosition(uint32_t *raw, uint8_t *sign, uint32_t *sequence);
uint8_t PanMotor_GetStatus(uint8_t *status, uint32_t *sequence);
int16_t PanMotor_AngleDeltaCentiDeg(uint32_t base_raw, uint8_t base_sign,
                                   uint32_t current_raw, uint8_t current_sign);
/* 从实际位置反馈换算相对起点的电机脉冲，用于模式2逐步校正累计误差。 */
int32_t PanMotor_PositionDeltaPulses(uint32_t base_raw, uint8_t base_sign,
                                    uint32_t current_raw, uint8_t current_sign);

#endif
