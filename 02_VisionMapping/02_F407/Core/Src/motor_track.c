#include "motor_track.h"

#include "openmv_video.h"
#include "usart.h"

/* ZDT X42S with Emm firmware, address 1, fixed 0x6B checksum, 115200 8N1.
 * Direction byte: 0=CW, 1=CCW. If the physical head goes the wrong way,
 * change RIGHT_DIR from 0 to 1 (the left direction flips automatically). */
#define MOTOR_ADDR            1U
#define RIGHT_DIR             0U
#define IMAGE_CENTER_X       80U
#define DEAD_BAND_PX          8U
#define MIN_RPM               3U
#define MAX_RPM              15U
#define ACCELERATION         20U
#define CONTROL_PERIOD_MS    40U
#define VIDEO_STALE_MS      200U
#define MOTOR_BOOT_MS       500U

static uint8_t motor_rx_byte;
static volatile uint32_t motor_rx_count;
static volatile uint32_t motor_rx_errors;
static uint32_t last_control_tick;
static uint8_t enabled;
static uint8_t moving;
static uint8_t last_dir;
static uint16_t last_rpm;

/* All UART transmissions happen in the main loop, never in an ISR. The
 * eight-byte velocity packet takes under 1 ms at 115200 baud. */
static HAL_StatusTypeDef send_packet(uint8_t *packet, uint16_t size)
{
  return HAL_UART_Transmit(&huart1, packet, size, 5U);
}

static HAL_StatusTypeDef stop_motor(void)
{
  uint8_t cmd[5] = {MOTOR_ADDR, 0xFEU, 0x98U, 0U, 0x6BU};
  return send_packet(cmd, sizeof(cmd));
}

static HAL_StatusTypeDef set_velocity(uint8_t dir, uint16_t rpm)
{
  uint8_t cmd[8] = {MOTOR_ADDR, 0xF6U, dir,
                    (uint8_t)(rpm >> 8), (uint8_t)rpm,
                    ACCELERATION, 0U, 0x6BU};
  return send_packet(cmd, sizeof(cmd));
}

void MotorTrack_Init(void)
{
  /* Drain driver ACK bytes so the USART RX register cannot overrun. */
  (void)HAL_UART_Receive_IT(&huart1, &motor_rx_byte, 1U);
}

void MotorTrack_Process(void)
{
  uint32_t now = HAL_GetTick();
  uint32_t frame_tick = 0U;
  uint16_t x = 567U;
  uint16_t error;
  uint16_t rpm;
  uint8_t dir;
  uint8_t target_valid;

  if (!enabled)
  {
    uint8_t enable_cmd[6] = {MOTOR_ADDR, 0xF3U, 0xABU, 1U, 0U, 0x6BU};
    if (now < MOTOR_BOOT_MS || send_packet(enable_cmd, sizeof(enable_cmd)) != HAL_OK)
      return;
    /* Start in a stopped state. A received target will start movement later. */
    if (stop_motor() != HAL_OK) return;
    enabled = 1U;
    last_control_tick = now;
    return;
  }

  if ((now - last_control_tick) < CONTROL_PERIOD_MS) return;
  last_control_tick = now;

  target_valid = OpenMV_Video_GetSpiTarget(&x, &frame_tick);
  if (!target_valid || (now - frame_tick) > VIDEO_STALE_MS || x >= 160U ||
      (x >= IMAGE_CENTER_X - DEAD_BAND_PX && x <= IMAGE_CENTER_X + DEAD_BAND_PX))
  {
    /* No ball, lost video, or centered: stop once. Retry on UART failure. */
    if (moving && stop_motor() == HAL_OK) moving = 0U;
    return;
  }

  /* Camera x grows to the right. Left-of-center -> turn right, and vice versa. */
  if (x < IMAGE_CENTER_X)
  {
    dir = RIGHT_DIR;
    error = IMAGE_CENTER_X - x - DEAD_BAND_PX;
  }
  else
  {
    dir = RIGHT_DIR ^ 1U;
    error = x - IMAGE_CENTER_X - DEAD_BAND_PX;
  }
  rpm = MIN_RPM + error / 2U;
  if (rpm > MAX_RPM) rpm = MAX_RPM;
  /* Do not resend identical commands every loop; the driver holds speed. */
  if (!moving || dir != last_dir || rpm != last_rpm)
  {
    if (set_velocity(dir, rpm) == HAL_OK)
    {
      moving = 1U;
      last_dir = dir;
      last_rpm = rpm;
    }
  }
}

void MotorTrack_UartRxCplt(void)
{
  motor_rx_count++;
  (void)HAL_UART_Receive_IT(&huart1, &motor_rx_byte, 1U);
}

void MotorTrack_UartError(void)
{
  motor_rx_errors++;
  (void)HAL_UART_Receive_IT(&huart1, &motor_rx_byte, 1U);
}
