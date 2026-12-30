#include "pan_motor.h"

#include "mapping_config.h"
#include "usart.h"
#include "protocol.h"

#include <stdlib.h>

#define PAN_POSITION_RESPONSE_LENGTH  8U
#define PAN_STATUS_RESPONSE_LENGTH    4U

static uint16_t move_speed_rpm=PAN_SCAN_SPEED_RPM;
uint8_t PanMotor_SetMoveSpeedRpm(uint16_t rpm)
{if(rpm<1U||rpm>30U)return 0U;move_speed_rpm=rpm;return 1U;}
uint16_t PanMotor_GetMoveSpeedRpm(void){return move_speed_rpm;}
static uint8_t rx_frame[8];
static uint8_t rx_count;
static uint8_t rx_expected;
static uint32_t last_rx_tick;
static volatile uint32_t position_raw;
static volatile uint8_t position_sign;
static volatile uint32_t position_sequence;
static volatile uint8_t status_flags;
static volatile uint32_t status_sequence;

static HAL_StatusTypeDef pan_send(const uint8_t *packet, uint16_t length)
{
  /* 已收急停时只能发送停止帧，避免扫描/手动状态机继续下发运动。 */
  if(Protocol_EmergencyPending() && packet[1]!=0xFEU)return HAL_ERROR;
  return HAL_UART_Transmit(&huart1, (uint8_t *)packet, length,
                           PAN_UART_TIMEOUT_MS);
}

static HAL_StatusTypeDef pan_query(uint8_t command)
{
  uint8_t packet[3];
  packet[0] = PAN_MOTOR_ADDRESS;
  packet[1] = command;
  packet[2] = 0x6BU;
  return pan_send(packet, sizeof(packet));
}

/* USART1 字节中断回调调用此解析器，按地址/命令/校验尾字节拆帧。 */
void PanMotor_RxByte(uint8_t byte)
{
  uint8_t command;
  uint32_t now = HAL_GetTick();
  /* 分帧靠命令规定的长度；仅在字节间隔超时后丢弃残帧。 */
  if ((rx_count != 0U) && ((now - last_rx_tick) > 20U)) PanMotor_RxError();
  last_rx_tick = now;

  if (rx_count == 0U)
  {
    if (byte == PAN_MOTOR_ADDRESS)
    {
      rx_frame[0] = byte;
      rx_count = 1U;
      rx_expected = 0U;
    }
    return;
  }

  if (rx_count < sizeof(rx_frame)) rx_frame[rx_count++] = byte;
  if (rx_count == 2U)
  {
    command = rx_frame[1];
    switch (command)
    {
      case 0x36U: rx_expected = PAN_POSITION_RESPONSE_LENGTH; break;
      case 0x3AU: case 0xF3U: case 0xFDU: case 0xFEU:
        rx_expected = 4U; break; /* 查询/使能/移动/停止的反馈或 ACK。 */
      default:
        rx_count = (byte == PAN_MOTOR_ADDRESS) ? 1U : 0U;
        rx_expected = 0U;
        return;
    }
  }

  if ((rx_expected != 0U) && (rx_count >= rx_expected))
  {
    if (rx_frame[rx_expected - 1U] == 0x6BU)
    {
      if ((rx_frame[1] == 0x36U) && (rx_expected == PAN_POSITION_RESPONSE_LENGTH) &&
          (rx_frame[2] <= 1U))
      {
        position_sign = rx_frame[2];
        position_raw = ((uint32_t)rx_frame[3] << 24) |
                       ((uint32_t)rx_frame[4] << 16) |
                       ((uint32_t)rx_frame[5] << 8) |
                       (uint32_t)rx_frame[6];
        position_sequence++;
      }
      else if ((rx_frame[1] == 0x3AU) && (rx_expected == PAN_STATUS_RESPONSE_LENGTH))
      {
        status_flags = rx_frame[2];
        status_sequence++;
      }
    }
    rx_count = 0U;
    rx_expected = 0U;
  }
  else if (rx_count >= sizeof(rx_frame))
  {
    rx_count = 0U;
    rx_expected = 0U;
  }
}

void PanMotor_RxError(void)
{
  rx_count = 0U;
  rx_expected = 0U;
}

HAL_StatusTypeDef PanMotor_Enable(void)
{
  const uint8_t packet[6] = {PAN_MOTOR_ADDRESS, 0xF3U, 0xABU, 1U, 0U, 0x6BU};
  return pan_send(packet, sizeof(packet));
}

HAL_StatusTypeDef PanMotor_MoveRelativePulses(int32_t pulses)
{
  uint32_t magnitude;
  uint8_t direction;
  uint8_t packet[13];

  if (pulses == 0) return HAL_OK;
  direction = (pulses > 0) ? PAN_RIGHT_DIRECTION : (uint8_t)(PAN_RIGHT_DIRECTION ^ 1U);
  magnitude = (pulses > 0) ? (uint32_t)pulses : (uint32_t)(-pulses);

  packet[0] = PAN_MOTOR_ADDRESS;
  packet[1] = 0xFDU;
  packet[2] = direction;
  packet[3] = (uint8_t)(move_speed_rpm >> 8);
  packet[4] = (uint8_t)move_speed_rpm;
  packet[5] = PAN_SCAN_ACCELERATION;
  packet[6] = (uint8_t)(magnitude >> 24);
  packet[7] = (uint8_t)(magnitude >> 16);
  packet[8] = (uint8_t)(magnitude >> 8);
  packet[9] = (uint8_t)magnitude;
  packet[10] = 2U; /* 位置模式 2：相对电机当前位置移动。 */
  packet[11] = 0U;
  packet[12] = 0x6BU;
  return pan_send(packet, sizeof(packet));
}

HAL_StatusTypeDef PanMotor_Stop(void)
{
  const uint8_t packet[5] = {PAN_MOTOR_ADDRESS, 0xFEU, 0x98U, 0U, 0x6BU};
  return pan_send(packet, sizeof(packet));
}

HAL_StatusTypeDef PanMotor_QueryPosition(void)
{
  return pan_query(0x36U);
}

HAL_StatusTypeDef PanMotor_QueryStatus(void)
{
  return pan_query(0x3AU);
}

uint32_t PanMotor_PulsesForAngle(int16_t angle_deg)
{
  uint32_t magnitude = (angle_deg < 0) ? (uint32_t)(-angle_deg) : (uint32_t)angle_deg;
  uint64_t numerator = (uint64_t)magnitude * PAN_PULSES_PER_REV * PAN_GEAR_RATIO_NUM;
  uint32_t denominator = 360U * PAN_GEAR_RATIO_DEN;
  return (uint32_t)((numerator + denominator / 2U) / denominator);
}

uint32_t PanMotor_EstimatedMoveMs(uint32_t pulse_count)
{
  uint64_t denominator = (uint64_t)PAN_PULSES_PER_REV * move_speed_rpm;
  uint64_t travel_ms;
  if (denominator == 0U) return PAN_MOVE_SETTLE_MARGIN_MS;
  travel_ms = ((uint64_t)pulse_count * 60000U + denominator - 1U) / denominator;
  return (uint32_t)travel_ms + PAN_MOVE_SETTLE_MARGIN_MS;
}

uint32_t PanMotor_PositionSequence(void)
{
  return position_sequence;
}

uint32_t PanMotor_StatusSequence(void)
{
  return status_sequence;
}

uint8_t PanMotor_GetPosition(uint32_t *raw, uint8_t *sign, uint32_t *sequence)
{
  if ((raw == NULL) || (sign == NULL) || (sequence == NULL) ||
      (position_sequence == 0U)) return 0U;
  uint32_t irq_mask = __get_PRIMASK();
  __disable_irq();
  *raw = position_raw;
  *sign = position_sign;
  *sequence = position_sequence;
  __set_PRIMASK(irq_mask);
  return 1U;
}

uint8_t PanMotor_GetStatus(uint8_t *status, uint32_t *sequence)
{
  uint32_t irq_mask;
  if ((status == NULL) || (sequence == NULL) || (status_sequence == 0U)) return 0U;
  irq_mask = __get_PRIMASK();
  __disable_irq();
  *status = status_flags;
  *sequence = status_sequence;
  __set_PRIMASK(irq_mask);
  return 1U;
}

int16_t PanMotor_AngleDeltaCentiDeg(uint32_t base_raw, uint8_t base_sign,
                                    uint32_t current_raw, uint8_t current_sign)
{
  int64_t base = (base_sign != 0U) ? -(int64_t)base_raw : (int64_t)base_raw;
  int64_t current = (current_sign != 0U) ? -(int64_t)current_raw : (int64_t)current_raw;
  int64_t delta = ((current - base) * 36000 * PAN_GEAR_RATIO_DEN) /
                   ((int64_t)65536 * PAN_GEAR_RATIO_NUM);
  /* Emm sign=0 对应 CW；配置向右=CCW 时同步翻转地图角度正方向。 */
  if (PAN_RIGHT_DIRECTION != 0U) delta = -delta;
  if (delta > 32767) delta = 32767;
  if (delta < -32768) delta = -32768;
  return (int16_t)delta;
}

int32_t PanMotor_PositionDeltaPulses(uint32_t base_raw, uint8_t base_sign,
                                    uint32_t current_raw, uint8_t current_sign)
{
  int64_t base = base_sign ? -(int64_t)base_raw : (int64_t)base_raw;
  int64_t current = current_sign ? -(int64_t)current_raw : (int64_t)current_raw;
  int64_t pulses = (current - base) * PAN_PULSES_PER_REV;
  if (PAN_RIGHT_DIRECTION != 0U) pulses = -pulses;
  /* 编码器反馈65536单位/电机圈；用64位有符号运算，负数也四舍五入。 */
  pulses = (pulses >= 0) ? (pulses + 32768) / 65536 : (pulses - 32768) / 65536;
  if (pulses > 2147483647LL) pulses = 2147483647LL;
  if (pulses < -2147483647LL) pulses = -2147483647LL;
  return (int32_t)pulses;
}
