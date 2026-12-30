#ifndef MOTOR_TRACK_H
#define MOTOR_TRACK_H

#include <stdint.h>

/* For the first bench test, keep the motor mechanically free to rotate. */
void MotorTrack_Init(void);
void MotorTrack_Process(void);
void MotorTrack_UartRxCplt(void);
void MotorTrack_UartError(void);

#endif
