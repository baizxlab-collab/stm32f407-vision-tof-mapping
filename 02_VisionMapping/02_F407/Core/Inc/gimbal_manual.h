#ifndef GIMBAL_MANUAL_H
#define GIMBAL_MANUAL_H
#include <stdint.h>
typedef enum
{
    GIMBAL_OFF = 0,
    GIMBAL_ZEROING,
    GIMBAL_READY,
    GIMBAL_MOVING,
    GIMBAL_FAULT
} GimbalManualState;
typedef struct
{
    GimbalManualState state;
    uint8_t angle_valid, error;
    int16_t pan_cdeg, pan_target_cdeg, tilt_cmd_cdeg;
    uint32_t angle_tick;
} GimbalManualStatus;
void GimbalManual_Init(void);
void GimbalManual_Process(void);
void GimbalManual_Cancel(void);
uint8_t GimbalManual_SetPan(int16_t cdeg);
uint8_t GimbalManual_SetTilt(int16_t cdeg);
void GimbalManual_GetStatus(GimbalManualStatus *status);
#endif
