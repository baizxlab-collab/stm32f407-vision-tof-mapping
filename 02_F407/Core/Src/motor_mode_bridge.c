/* 速度跟踪算法及协议逐字保留。
 * 切换期间用无目标通知原算法停止，确保内部moving状态也同步为停止。 */
#include "main.h"
#include "mapping_app.h"
#include "protocol.h"
static HAL_StatusTypeDef tracking_send(UART_HandleTypeDef *uart, uint8_t *data, uint16_t size,
                                       uint32_t timeout)
{
    if ((MappingApp_IsEmergency() || Protocol_EmergencyPending()) && size > 1U && data[1] != 0xFEU)
        return HAL_ERROR;
    return HAL_UART_Transmit(uart, data, size, timeout);
}
#define HAL_UART_Transmit tracking_send
#define OpenMV_Video_GetSpiTarget MappingApp_GetTrackingTarget
#include "motor_track.c"
