#ifndef VL53L1_PORT_H
#define VL53L1_PORT_H

#include "main.h"

HAL_StatusTypeDef ToF_Init(void);
HAL_StatusTypeDef ToF_StopMeasurement(void);
HAL_StatusTypeDef ToF_StartFreshMeasurement(void);
/* 视觉跟踪时连续测距，避免每个结果重新写入整套配置。 */
HAL_StatusTypeDef ToF_StartContinuousMeasurement(void);
uint8_t ToF_ReadContinuousDistance(uint16_t *distance_mm);
uint8_t ToF_IsDataReady(void);
uint8_t ToF_ReadDistance(uint16_t *distance_mm);

#endif
