#ifndef MAPPING_APP_H
#define MAPPING_APP_H
#include "main.h"

typedef enum
{
    MAP_APP_TRACK = 0,
    MAP_APP_STOP_FOR_SCAN,
    MAP_APP_SCAN,
    MAP_APP_STOP_FOR_TRACK,
    MAP_APP_HOME,
    MAP_APP_STOP_FOR_HOME,
    MAP_APP_MANUAL,
    MAP_APP_STOP_FOR_MANUAL
} MappingAppMode;

typedef struct
{
    MappingAppMode mode;
    uint8_t oled_ready, tof_ready, range_valid;
    uint16_t range_mm;
} MappingAppStatus;

void MappingApp_Init(void);
uint8_t MappingApp_EmergencyStop(void);
void MappingApp_ClearEmergency(void);
uint8_t MappingApp_IsEmergency(void);
void MappingApp_Process(void);
MappingAppMode MappingApp_GetMode(void);
void MappingApp_GetStatus(MappingAppStatus *status);
/* 菜单只发出模式请求；电机停止、串口所有权及俯仰恢复由应用层处理。 */
uint8_t MappingApp_RequestMode(MappingAppMode requested);
uint8_t MappingApp_RequestRescan(void);
/* 新增调度桥接：原跟踪模块仍使用原算法和原协议。 */
void MappingApp_MotorTrackProcess(void);
void MappingApp_PitchTrackProcess(void);
uint8_t MappingApp_GetTrackingTarget(uint16_t *x, uint32_t *tick);
void MappingApp_MotorRxCplt(void);
void MappingApp_MotorRxError(void);
/* 保留兼容入口；菜单使用RequestMode而不是盲切换。 */
uint8_t MappingApp_RequestToggle(void);
#endif
