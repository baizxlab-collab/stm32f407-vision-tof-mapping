#include "pitch_track.h"

#include "openmv_video.h"
#include "servo.h"

/* Image y grows downward. Set to 0 if a larger servo pulse aims the camera
 * upward on the actual mount. The PWM-to-angle mapping is in servo.c. */
#define PITCH_DOWN_INCREASES_PULSE  0U
#define IMAGE_CENTER_Y             60U
#define PITCH_START_DEADBAND_PX    12U
#define PITCH_STOP_DEADBAND_PX      8U
#define VIDEO_STALE_MS            200U
/* Full command range for this approximately 90-degree servo. */
#define PITCH_MIN_ANGLE_DEG         0U
#define PITCH_MAX_ANGLE_DEG        90U
#define MIN_ANGLE_STEP_DEG          1U
#define MAX_ANGLE_STEP_DEG          6U

static uint32_t last_frame_tick;
static int8_t pitch_direction;

void PitchTrack_Init(void)
{
  /* Servo_Init has already started continuous 50 Hz PWM at the center. */
  last_frame_tick = 0U;
  pitch_direction = 0;
}

void PitchTrack_Process(void)
{
  uint32_t frame_tick = 0U;
  uint16_t x = 567U;
  uint16_t y = 789U;
  uint16_t error;
  uint16_t step;
  int32_t next_angle;
  int8_t pulse_sign;

  if (!OpenMV_Video_GetSpiTargetXY(&x, &y, &frame_tick) ||
      (HAL_GetTick() - frame_tick) > VIDEO_STALE_MS || x >= 160U || y >= 120U)
  {
    /* No fresh target: hold the current PWM angle. */
    pitch_direction = 0;
    return;
  }

  /* Process a completed video frame only once; this adds no frame delay. */
  if (frame_tick == last_frame_tick) return;
  last_frame_tick = frame_tick;

  /* Start moving only when the target is more than 12 px off center. Once
   * moving, keep the direction until it returns within 8 px. This hysteresis
   * suppresses center chatter without averaging or buffering image frames. */
  if (pitch_direction == 0)
  {
    if (y > IMAGE_CENTER_Y + PITCH_START_DEADBAND_PX)
    {
      pitch_direction = 1;
    }
    else if (y < IMAGE_CENTER_Y - PITCH_START_DEADBAND_PX)
    {
      pitch_direction = -1;
    }
    else
    {
      return;
    }
  }

  if (pitch_direction > 0)
  {
    if (y <= IMAGE_CENTER_Y + PITCH_STOP_DEADBAND_PX)
    {
      pitch_direction = 0;
      return;
    }
    error = y - (IMAGE_CENTER_Y + PITCH_STOP_DEADBAND_PX);
    pulse_sign = PITCH_DOWN_INCREASES_PULSE ? 1 : -1;
  }
  else
  {
    if (y >= IMAGE_CENTER_Y - PITCH_STOP_DEADBAND_PX)
    {
      pitch_direction = 0;
      return;
    }
    error = (IMAGE_CENTER_Y - PITCH_STOP_DEADBAND_PX) - y;
    pulse_sign = PITCH_DOWN_INCREASES_PULSE ? -1 : 1;
  }

  /* Small error-dependent steps reduce camera shake but react every frame. */
  step = MIN_ANGLE_STEP_DEG + error / 6U;
  if (step > MAX_ANGLE_STEP_DEG) step = MAX_ANGLE_STEP_DEG;
  next_angle = (int32_t)Servo_GetAngle() + (int32_t)pulse_sign * step;
  if (next_angle < PITCH_MIN_ANGLE_DEG) next_angle = PITCH_MIN_ANGLE_DEG;
  if (next_angle > PITCH_MAX_ANGLE_DEG) next_angle = PITCH_MAX_ANGLE_DEG;
  Servo_SetAngle((uint8_t)next_angle);
}
