#ifndef ROBOT_CONTROL_H
#define ROBOT_CONTROL_H
#include <stdint.h>
#include "protocol.h"
typedef enum
{
    ROBOT_MODE_MANUAL = 0,
    ROBOT_MODE_MAPPING,
    ROBOT_MODE_AUTO,
    ROBOT_MODE_ESTOP,
    ROBOT_MODE_HOME,
    ROBOT_MODE_TRACK,
    ROBOT_MODE_SWITCHING
} RobotMode_t;
void RobotControl_Init(void);
/* 触摸界面复用同一套命令检查及急停锁定，不能越过模式管理器。 */
void RobotControl_LocalCommand(ProtocolKind kind, int32_t value);
int32_t RobotControl_GetSpeed(void);
void RobotControl_Process(void);
void RobotControl_EmergencyFastProcess(void);
RobotMode_t RobotControl_GetMode(void);
const char *RobotControl_ModeName(void);
#endif
