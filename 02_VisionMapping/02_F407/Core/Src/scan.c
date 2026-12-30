#include "scan.h"

#include "mapping.h"
#include "mapping_config.h"
#include "pan_motor.h"
#include "vl53l1_port.h"
#include <stdlib.h>

typedef enum
{
  SCAN_IDLE = 0,
  SCAN_BOOT_WAIT,
  SCAN_ENABLE_WAIT,
  SCAN_BASELINE_WAIT,
  SCAN_MOVE_WAIT,
  SCAN_STATUS_WAIT,
  SCAN_POSITION_WAIT,
  SCAN_RESTART_STOP_WAIT,
  SCAN_RESTART_POSITION_WAIT,
  SCAN_RANGE_WAIT,
  SCAN_COMPLETE,
  SCAN_ERROR
} ScanState;

#define EMM_POSITION_REACHED_MASK  0x02U
#define EMM_FRAME_TIMEOUT_MS       1000U
#define TOF_FRAME_TIMEOUT_MS        300U

static ScanState scan_state;
static uint8_t scan_active;
static ScanConfig config={PAN_SCAN_MIN_DEG,PAN_SCAN_MAX_DEG,PAN_SCAN_STEP_DEG,PAN_SCAN_SPEED_RPM};
uint8_t PanScan_SetConfig(const ScanConfig *c)
{
  /* 固定地图角槽仍为5度；运行参数仅使用其子集，不能越界或破坏点索引。 */
  if(!c||scan_active||c->min_deg<PAN_SCAN_MIN_DEG||c->max_deg>PAN_SCAN_MAX_DEG||c->min_deg>=c->max_deg||
     c->step_deg<PAN_SCAN_STEP_DEG||c->step_deg>30||c->step_deg%PAN_SCAN_STEP_DEG||
     (c->min_deg-PAN_SCAN_MIN_DEG)%PAN_SCAN_STEP_DEG||(c->max_deg-PAN_SCAN_MIN_DEG)%PAN_SCAN_STEP_DEG||
     (c->max_deg-c->min_deg)%c->step_deg||!PanMotor_SetMoveSpeedRpm(c->speed_rpm))return 0;
  config=*c;return 1;
}
void PanScan_GetConfig(ScanConfig *c){if(c)*c=config;}

static uint8_t scan_error;
static uint8_t scan_complete;
static uint8_t baseline_valid;
static uint32_t scan_elapsed_ms;
static ScanError error_code;
static uint8_t last_motor_status;
static uint8_t angle_mismatch;
static uint8_t query_retries;
static uint32_t query_retry_tick;
static int8_t scan_direction;
static int16_t target_angle_deg;
static int16_t measured_angle_cdeg;
static uint16_t measured_range_mm;
static uint8_t measured_valid;
static uint32_t base_position_raw;
static uint8_t base_position_sign;
static int32_t actual_position_pulses;
static uint32_t wait_sequence;
static uint32_t move_deadline;
static uint32_t state_deadline;
static uint32_t next_poll_tick;
static uint32_t boot_tick;

/* 任何驱动/传感器错误都先发送停止指令，再停留在错误状态。 */
static void scan_fail(ScanError reason)
{
  if (scan_active != 0U) (void)PanMotor_Stop();
  (void)ToF_StopMeasurement();
  scan_error = 1U;
  scan_elapsed_ms = HAL_GetTick() - boot_tick;
  error_code = reason;
  measured_valid = 0U;
  scan_state = SCAN_ERROR;
}

/* 查询可以安全重发；运动帧不得因漏ACK而重发，避免电机重复转动。 */
static void query_wait_start(uint32_t now)
{
  state_deadline = now + EMM_FRAME_TIMEOUT_MS;
  query_retry_tick = now + PAN_QUERY_RETRY_MS;
  query_retries = 0U;
}

static void query_retry(uint32_t now, uint8_t position, ScanError tx_error)
{
  HAL_StatusTypeDef result;
  if (query_retries >= PAN_QUERY_MAX_RETRIES ||
      (int32_t)(now - query_retry_tick) < 0) return;
  query_retries++;
  query_retry_tick = now + PAN_QUERY_RETRY_MS;
  result = position ? PanMotor_QueryPosition() : PanMotor_QueryStatus();
  if (result != HAL_OK) scan_fail(tx_error);
}

static uint8_t scan_issue_target_move(void)
{
  int32_t cumulative_pulses;
  int32_t delta_pulses;
  uint32_t travel_time;

  /* 以启动时姿态为 0°，把目标角度换成累计脉冲，再只发送相邻增量。 */
  cumulative_pulses = (target_angle_deg < 0) ?
      -(int32_t)PanMotor_PulsesForAngle(target_angle_deg) :
       (int32_t)PanMotor_PulsesForAngle(target_angle_deg);
  /* 模式2基于实际位置移动，所以用上一采样方位的实际反馈计算剩余量。
   * 不能减上一条指令值，否则每个方位的小到位误差会越扫越大。 */
  delta_pulses = cumulative_pulses - actual_position_pulses;
  if (PanMotor_MoveRelativePulses(delta_pulses) != HAL_OK) return 0U;
  angle_mismatch = 0U;
  travel_time = PanMotor_EstimatedMoveMs((delta_pulses < 0) ?
                (uint32_t)(-delta_pulses) : (uint32_t)delta_pulses);
  move_deadline = HAL_GetTick() + travel_time + PAN_MOVE_TIMEOUT_MARGIN_MS;
  next_poll_tick = HAL_GetTick() + travel_time;
  scan_state = SCAN_MOVE_WAIT;
  return 1U;
}

static void scan_advance_target(void)
{
  if (scan_direction > 0)
  {
    if (target_angle_deg >= config.max_deg)
    {
      scan_direction = -1;
      target_angle_deg = (int16_t)(config.max_deg - config.step_deg);
    }
    else target_angle_deg = (int16_t)(target_angle_deg + config.step_deg);
  }
  else
  {
    if (target_angle_deg <= config.min_deg)
    {
      scan_direction = 1;
      target_angle_deg = (int16_t)(config.min_deg + config.step_deg);
    }
    else target_angle_deg = (int16_t)(target_angle_deg - config.step_deg);
  }
}

static void scan_next_or_complete(void)
{
  if (!scan_active) { scan_state = SCAN_BOOT_WAIT; return; }
  if (PAN_SCAN_SINGLE_PASS && target_angle_deg >= config.max_deg)
  {
    /* 最后方位测量完成/无效跳过后，停止并保留点表与膨胀地图。 */
    if (PanMotor_Stop() != HAL_OK) { scan_fail(SCAN_ERR_STOP_TX); return; }
    if (ToF_StopMeasurement() != HAL_OK) { scan_fail(SCAN_ERR_TOF_STOP); return; }
    scan_elapsed_ms = HAL_GetTick() - boot_tick;
    scan_complete = 1U;
    scan_active = 0U;
    scan_state = SCAN_COMPLETE;
    return;
  }
  scan_advance_target();
  if (!scan_issue_target_move()) scan_fail(SCAN_ERR_MOVE_TX);
}

void PanScan_Init(void)
{
  scan_state = SCAN_BOOT_WAIT;
  scan_active = ACTIVE_SCAN_MAPPING_ENABLE;
  scan_error = 0U;
  scan_complete = 0U;
  baseline_valid = 0U;
  scan_elapsed_ms = 0U;
  error_code = SCAN_ERR_NONE;
  last_motor_status = query_retries = 0U;
  angle_mismatch = 0U;
  query_retry_tick = 0U;
  scan_direction = 1;
  target_angle_deg = config.min_deg;
  measured_angle_cdeg = 0;
  measured_range_mm = 0U;
  measured_valid = 0U;
  base_position_raw = 0U;
  base_position_sign = 0U;
  actual_position_pulses = 0;
  wait_sequence = 0U;
  move_deadline = 0U;
  state_deadline = 0U;
  next_poll_tick = 0U;
  boot_tick = HAL_GetTick();
}

void PanScan_Process(void)
{
  uint32_t now = HAL_GetTick();
  uint32_t raw;
  uint32_t sequence;
  uint8_t sign;
  uint8_t status;
  uint16_t distance;

  if (scan_state == SCAN_ERROR || scan_state == SCAN_IDLE || scan_state == SCAN_COMPLETE) return;
  if (scan_active == 0U && scan_state == SCAN_BOOT_WAIT)
  {
    /* 固定0°测距调试模式：无需电机反馈，不发使能/运动命令。 */
    target_angle_deg = 0;
    measured_angle_cdeg = 0;
    if (ToF_StartFreshMeasurement() != HAL_OK) { scan_fail(SCAN_ERR_TOF_START); return; }
    state_deadline = now + TOF_FRAME_TIMEOUT_MS;
    next_poll_tick = now + 5U;
    scan_state = SCAN_RANGE_WAIT;
  }

  switch (scan_state)
  {
    case SCAN_BOOT_WAIT:
      if ((now - boot_tick) >= PAN_BOOT_GUARD_MS)
      {
        if (PanMotor_Enable() != HAL_OK)
        {
          scan_fail(SCAN_ERR_ENABLE_TX);
          break;
        }
        state_deadline = now + 20U;
        scan_state = SCAN_ENABLE_WAIT;
      }
      break;

    case SCAN_ENABLE_WAIT:
      if ((int32_t)(now - state_deadline) >= 0)
      {
        wait_sequence = PanMotor_PositionSequence();
        if (PanMotor_QueryPosition() != HAL_OK)
        {
          scan_fail(SCAN_ERR_BASE_TX);
          break;
        }
        query_wait_start(now);
        scan_state = SCAN_BASELINE_WAIT;
      }
      break;

    case SCAN_BASELINE_WAIT:
      if ((PanMotor_GetPosition(&raw, &sign, &sequence) != 0U) &&
          (sequence != wait_sequence))
      {
        base_position_raw = raw;
        base_position_sign = sign;
        baseline_valid = 1U;
        target_angle_deg = config.min_deg;
        if (scan_issue_target_move() == 0U) scan_fail(SCAN_ERR_MOVE_TX);
      }
      else if ((int32_t)(now - state_deadline) >= 0)
      {
        scan_fail(SCAN_ERR_BASE_TIMEOUT);
      }
      else query_retry(now, 1U, SCAN_ERR_BASE_TX);
      break;

    case SCAN_MOVE_WAIT:
      if ((int32_t)(now - move_deadline) >= 0)
      {
        scan_fail(angle_mismatch ? SCAN_ERR_ANGLE : SCAN_ERR_MOVE_TIMEOUT);
        break;
      }
      if ((int32_t)(now - next_poll_tick) >= 0)
      {
        wait_sequence = PanMotor_StatusSequence();
        if (PanMotor_QueryStatus() != HAL_OK)
        {
          scan_fail(SCAN_ERR_STATUS_TX);
          break;
        }
        query_wait_start(now);
        scan_state = SCAN_STATUS_WAIT;
      }
      break;

    case SCAN_STATUS_WAIT:
      if ((PanMotor_GetStatus(&status, &sequence) != 0U) &&
          (sequence != wait_sequence))
      {
        last_motor_status = status;
        if ((status & EMM_POSITION_REACHED_MASK) != 0U)
        {
          wait_sequence = PanMotor_PositionSequence();
          if (PanMotor_QueryPosition() != HAL_OK)
          {
            scan_fail(SCAN_ERR_POSITION_TX);
            break;
          }
          query_wait_start(now);
          scan_state = SCAN_POSITION_WAIT;
        }
        else
        {
          next_poll_tick = now + PAN_STATUS_POLL_MS;
          scan_state = SCAN_MOVE_WAIT;
        }
      }
      else if ((int32_t)(now - state_deadline) >= 0)
      {
        scan_fail(SCAN_ERR_STATUS_TIMEOUT);
      }
      else query_retry(now, 0U, SCAN_ERR_STATUS_TX);
      break;

    case SCAN_RESTART_STOP_WAIT:
      if ((int32_t)(now - state_deadline) >= 0)
      {
        wait_sequence = PanMotor_PositionSequence();
        if (PanMotor_QueryPosition() != HAL_OK) { scan_fail(SCAN_ERR_POSITION_TX); break; }
        query_wait_start(now);
        scan_state = SCAN_RESTART_POSITION_WAIT;
      }
      break;

    case SCAN_RESTART_POSITION_WAIT:
      if (PanMotor_GetPosition(&raw, &sign, &sequence) && sequence != wait_sequence)
      {
        actual_position_pulses = PanMotor_PositionDeltaPulses(base_position_raw,
                                                             base_position_sign, raw, sign);
        target_angle_deg = config.min_deg;
        if (!scan_issue_target_move()) scan_fail(SCAN_ERR_MOVE_TX);
      }
      else if ((int32_t)(now - state_deadline) >= 0) scan_fail(SCAN_ERR_POSITION_TIMEOUT);
      else query_retry(now, 1U, SCAN_ERR_POSITION_TX);
      break;

    case SCAN_POSITION_WAIT:
      if ((PanMotor_GetPosition(&raw, &sign, &sequence) != 0U) &&
          (sequence != wait_sequence))
      {
        measured_angle_cdeg = PanMotor_AngleDeltaCentiDeg(base_position_raw,
                                                         base_position_sign,
                                                         raw, sign);
        actual_position_pulses = PanMotor_PositionDeltaPulses(base_position_raw,
                                                             base_position_sign,
                                                             raw, sign);
        /* 不能只相信到位标志；方向/细分/传动比不匹配时停止并提示错误。 */
        if (abs((int)measured_angle_cdeg - target_angle_deg * 100) >
            (int)PAN_POSITION_TOLERANCE_CDEG)
        {
          angle_mismatch = 1U;
          /* 到位标志可能先于机械完全稳定；在原运动期限内继续核对反馈。
           * 不放宽1.5度容差，也不在角度错误时继续写地图或发下一步。 */
          if ((int32_t)(now - move_deadline) >= 0)
            scan_fail(SCAN_ERR_ANGLE);
          else
          {
            next_poll_tick = now + PAN_STATUS_POLL_MS;
            scan_state = SCAN_MOVE_WAIT;
          }
          break;
        }
        measured_valid = 0U;
        if (ToF_StartFreshMeasurement() != HAL_OK)
        {
          scan_fail(SCAN_ERR_TOF_START);
          break;
        }
        state_deadline = now + TOF_FRAME_TIMEOUT_MS;
        next_poll_tick = now + 5U;
        scan_state = SCAN_RANGE_WAIT;
      }
      else if ((int32_t)(now - state_deadline) >= 0)
      {
        scan_fail(SCAN_ERR_POSITION_TIMEOUT);
      }
      else query_retry(now, 1U, SCAN_ERR_POSITION_TX);
      break;

    case SCAN_RANGE_WAIT:
      if ((int32_t)(now - next_poll_tick) < 0) break;
      next_poll_tick = now + 5U;
      if (ToF_IsDataReady() != 0U)
      {
        measured_valid = ToF_ReadDistance(&distance);
        if ((measured_valid != 0U) &&
            (distance >= MAP_MIN_VALID_RANGE_MM) &&
            (distance <= MAP_MAX_VALID_RANGE_MM))
        {
          measured_range_mm = distance;
          (void)Mapping_AddSample((int16_t)(target_angle_deg * 100),
                                  measured_angle_cdeg, distance);
        }
        else
        {
          measured_valid = 0U;
          Mapping_RemoveAngle((int16_t)(target_angle_deg * 100));
        }
        scan_next_or_complete();
      }
      else if ((int32_t)(now - state_deadline) >= 0)
      {
        measured_valid = 0U;
        Mapping_RemoveAngle((int16_t)(target_angle_deg * 100));
        if (ToF_StopMeasurement() != HAL_OK) { scan_fail(SCAN_ERR_TOF_STOP); break; }
        scan_next_or_complete();
      }
      break;

    case SCAN_ERROR:
    default:
      scan_fail(SCAN_ERR_INTERNAL);
      break;
  }
}

uint8_t PanScan_IsActive(void)
{
  return scan_active;
}

uint8_t PanScan_GetLatest(int16_t *angle_cdeg, uint16_t *range_mm,
                          uint8_t *range_valid)
{
  if ((angle_cdeg == NULL) || (range_mm == NULL) || (range_valid == NULL)) return 0U;
  *angle_cdeg = measured_angle_cdeg;
  *range_mm = measured_range_mm;
  *range_valid = measured_valid;
  return 1U;
}

uint8_t PanScan_HasError(void)
{
  return scan_error;
}

uint8_t PanScan_IsComplete(void) { return scan_complete; }

uint32_t PanScan_GetElapsedMs(void)
{
  if (scan_complete || scan_error || scan_state == SCAN_IDLE) return scan_elapsed_ms;
  return HAL_GetTick() - boot_tick;
}

uint8_t PanScan_Restart(void)
{
  if (scan_state == SCAN_IDLE || !ACTIVE_SCAN_MAPPING_ENABLE) return 0U;
  /* 扫描中、已完成或报错后都可重扫：先停止并等待，不能在运动中换目标。 */
  if (PanMotor_Stop() != HAL_OK) { scan_fail(SCAN_ERR_STOP_TX); return 0U; }
  if (ToF_StopMeasurement() != HAL_OK) { scan_fail(SCAN_ERR_TOF_STOP); return 0U; }
  if (!baseline_valid)
  {
    /* 起点查询就失败时尚未执行扫描运动，重新初始化并重试起点查询。 */
    Mapping_Init();
    PanScan_Init();
    return 1U;
  }
  scan_complete = 0U;
  scan_error = 0U;
  error_code = SCAN_ERR_NONE;
  scan_active = 1U;
  boot_tick = HAL_GetTick();
  scan_elapsed_ms = 0U;
  measured_valid = 0U;
  scan_direction = 1;
  /* 等待停稳、查询真实位置后再回起点，保持base_position不变。 */
  state_deadline = HAL_GetTick() + MAP_MODE_STOP_SETTLE_MS;
  scan_state = SCAN_RESTART_STOP_WAIT;
  Mapping_Init();
  return 1U;
}

void PanScan_GetDiagnostics(ScanDiagnostics *info)
{
  if (info == NULL) return;
  info->error = error_code;
  info->target_cdeg = (int16_t)(target_angle_deg * 100);
  info->measured_cdeg = measured_angle_cdeg;
  info->motor_status = last_motor_status;
}

/* 模式退出后只停止，不再推进状态机或发下一条运动指令。 */
void PanScan_Stop(void)
{
  /* 返回菜单也保留本次扫描耗时，查看地图时不随系统时间增长。 */
  if (!scan_complete && !scan_error && scan_state != SCAN_IDLE)
    scan_elapsed_ms = HAL_GetTick() - boot_tick;
  (void)PanMotor_Stop();
  (void)ToF_StopMeasurement();
  scan_active = 0U;
  scan_complete = 0U;
  scan_state = SCAN_IDLE;
}
