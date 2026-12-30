#ifndef PROTOCOL_H
#define PROTOCOL_H
#include <stdint.h>
typedef enum
{
    CMD_INVALID = 0,
    CMD_FORWARD,
    CMD_BACK,
    CMD_LEFT,
    CMD_RIGHT,
    CMD_STOP,
    CMD_PAN,
    CMD_TILT,
    CMD_SPEED,
    CMD_MANUAL,
    CMD_MAP,
    CMD_AUTO,
    CMD_SCAN_START,
    CMD_SCAN_STOP,
    CMD_STATUS,
    CMD_ESTOP,
    CMD_CLEAR,
    CMD_SCAN_CONFIG
} ProtocolKind;
typedef struct
{
    ProtocolKind kind;
    int32_t value[4];
} ProtocolCommand;
typedef struct
{
    uint32_t bad_lines, queue_drops;
} ProtocolStats;
void Protocol_Init(void);
void Protocol_Feed(uint8_t byte);
uint8_t Protocol_Pop(ProtocolCommand *command);
void Protocol_ResetInput(void);
void Protocol_GetStats(ProtocolStats *stats);
/* ISR只做固定5字符比较并置位，绝不调用HAL发电机命令。 */
void Protocol_UrgentByteISR(uint8_t byte);
void Protocol_UrgentResetISR(void);
uint8_t Protocol_EmergencyPending(void);
void Protocol_RequestEmergency(void);
void Protocol_AcknowledgeEmergency(void);
#endif
