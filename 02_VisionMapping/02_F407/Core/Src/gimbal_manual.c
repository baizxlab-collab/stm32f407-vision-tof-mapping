#include "gimbal_manual.h"
#include "pan_motor.h"
#include "mapping_config.h"
#include "servo.h"
#include "protocol.h"
#include <string.h>
#include <stdlib.h>
/* 上层适配器复用原Emm驱动。零点来自本次进入手动模式后的新反馈。
 * 没有反馈就拒绝PAN，绝不把上一模式的命令角度当成真实姿态。 */
typedef enum
{
    GM_OFF = 0,
    GM_ENABLE_WAIT,
    GM_ZERO_WAIT,
    GM_IDLE,
    GM_CURRENT_WAIT,
    GM_MOVE_WAIT,
    GM_STATUS_WAIT,
    GM_FINAL_WAIT,
    GM_ERROR
} State;
static State state;
static GimbalManualStatus info;
static uint32_t base_raw, wait_seq, deadline, poll_tick, retry_tick, move_deadline;
static uint8_t base_sign, attempts;
static int16_t requested;
static void fail(uint8_t code)
{
    (void)PanMotor_Stop();
    state = GM_ERROR;
    info.state = GIMBAL_FAULT;
    info.error = code;
    info.angle_valid = 0;
}
static void query_wait(uint32_t now)
{
    deadline = now + 1000U;
    retry_tick = now + 200U;
    attempts = 0;
}
static void retry(uint32_t now, uint8_t position)
{
    if (attempts >= 3U || (int32_t)(now - retry_tick) < 0) return;
    attempts++;
    retry_tick = now + 200U;
    if ((position ? PanMotor_QueryPosition() : PanMotor_QueryStatus()) != HAL_OK) fail(1U);
}
static void update_angle(uint32_t raw, uint8_t sign, uint32_t now)
{
    info.pan_cdeg = PanMotor_AngleDeltaCentiDeg(base_raw, base_sign, raw, sign);
    info.angle_valid = 1;
    info.angle_tick = now;
}
void GimbalManual_Init(void)
{
    memset(&info, 0, sizeof(info));
    info.state = GIMBAL_ZEROING;
    state = GM_ENABLE_WAIT;
    if (PanMotor_Enable() != HAL_OK)
    {
        fail(1);
        return;
    }
    deadline = HAL_GetTick() + 20U;
}
void GimbalManual_Cancel(void)
{
    state = GM_OFF;
    info.state = GIMBAL_OFF;
    info.angle_valid = 0;
}
uint8_t GimbalManual_SetPan(int16_t cdeg)
{
    if (state != GM_IDLE || cdeg < -18000 || cdeg > 18000 || Protocol_EmergencyPending()) return 0;
    requested = cdeg;
    info.pan_target_cdeg = cdeg;
    info.state = GIMBAL_MOVING;
    wait_seq = PanMotor_PositionSequence();
    if (PanMotor_QueryPosition() != HAL_OK)
    {
        fail(1);
        return 0;
    }
    query_wait(HAL_GetTick());
    state = GM_CURRENT_WAIT;
    return 1;
}
uint8_t GimbalManual_SetTilt(int16_t cdeg)
{
    int32_t angle;
    if (state == GM_OFF || cdeg < -4500 || cdeg > 4500 || Protocol_EmergencyPending()) return 0;
    /* 原pitch_track.c定义向下时脉宽减小。因此+角对应向上、脉宽增大。
     * 舵机没有反馈；45为命令中位，不保证机械上已调水平。 */
    angle = 45 + (cdeg >= 0 ? (cdeg + 50) / 100 : (cdeg - 50) / 100);
    Servo_SetAngle((uint8_t)angle);
    return 1;
}
void GimbalManual_Process(void)
{
    uint32_t now = HAL_GetTick(), raw, seq;
    uint8_t sign, flags;
    int32_t current, target, delta;
    uint32_t mag, travel;
    if (state == GM_OFF || state == GM_ERROR || Protocol_EmergencyPending()) return;
    if (state == GM_ENABLE_WAIT)
    {
        if ((int32_t)(now - deadline) < 0) return;
        wait_seq = PanMotor_PositionSequence();
        if (PanMotor_QueryPosition() != HAL_OK)
        {
            fail(1);
            return;
        }
        query_wait(now);
        state = GM_ZERO_WAIT;
        return;
    }
    if (state == GM_ZERO_WAIT || state == GM_CURRENT_WAIT || state == GM_FINAL_WAIT)
    {
        if (PanMotor_GetPosition(&raw, &sign, &seq) && seq != wait_seq)
        {
            if (state == GM_ZERO_WAIT)
            {
                base_raw = raw;
                base_sign = sign;
                info.pan_target_cdeg = 0;
                update_angle(raw, sign, now);
                info.state = GIMBAL_READY;
                state = GM_IDLE;
                poll_tick = now + 200U;
                return;
            }
            update_angle(raw, sign, now);
            if (state == GM_FINAL_WAIT)
            {
                if (abs(info.pan_cdeg - requested) <= PAN_POSITION_TOLERANCE_CDEG)
                {
                    info.state = GIMBAL_READY;
                    state = GM_IDLE;
                    poll_tick = now + 200U;
                }
                else if ((int32_t)(now - move_deadline) >= 0)
                    fail(3);
                else
                {
                    state = GM_MOVE_WAIT;
                    poll_tick = now + PAN_STATUS_POLL_MS;
                }
                return;
            }
            current = PanMotor_PositionDeltaPulses(base_raw, base_sign, raw, sign);
            target = (int32_t)(((int64_t)abs(requested) * PAN_PULSES_PER_REV * PAN_GEAR_RATIO_NUM +
                                18000U * PAN_GEAR_RATIO_DEN) /
                               (36000U * PAN_GEAR_RATIO_DEN));
            if (requested < 0) target = -target;
            delta = target - current;
            mag = delta < 0 ? (uint32_t)-delta : (uint32_t)delta;
            if (!mag)
            {
                info.state = GIMBAL_READY;
                state = GM_IDLE;
                poll_tick = now + 200U;
                return;
            }
            if (PanMotor_MoveRelativePulses(delta) != HAL_OK)
            {
                fail(1);
                return;
            }
            travel = PanMotor_EstimatedMoveMs(mag);
            poll_tick = now + travel;
            move_deadline = poll_tick + PAN_MOVE_TIMEOUT_MARGIN_MS;
            state = GM_MOVE_WAIT;
            return;
        }
        if ((int32_t)(now - deadline) >= 0)
        {
            fail(2);
            return;
        }
        retry(now, 1);
        return;
    }
    if (state == GM_IDLE)
    {
        if (PanMotor_GetPosition(&raw, &sign, &seq) && seq != wait_seq)
        {
            wait_seq = seq;
            update_angle(raw, sign, now);
        }
        if ((int32_t)(now - poll_tick) >= 0)
        {
            poll_tick = now + 200U;
            (void)PanMotor_QueryPosition();
        }
        return;
    }
    if ((int32_t)(now - move_deadline) >= 0)
    {
        fail(3);
        return;
    }
    if (state == GM_MOVE_WAIT && (int32_t)(now - poll_tick) >= 0)
    {
        wait_seq = PanMotor_StatusSequence();
        if (PanMotor_QueryStatus() != HAL_OK)
        {
            fail(1);
            return;
        }
        query_wait(now);
        state = GM_STATUS_WAIT;
        return;
    }
    if (state == GM_STATUS_WAIT)
    {
        if (PanMotor_GetStatus(&flags, &seq) && seq != wait_seq)
        {
            if (flags & 2U)
            {
                wait_seq = PanMotor_PositionSequence();
                if (PanMotor_QueryPosition() != HAL_OK)
                {
                    fail(1);
                    return;
                }
                query_wait(now);
                state = GM_FINAL_WAIT;
            }
            else
            {
                state = GM_MOVE_WAIT;
                poll_tick = now + PAN_STATUS_POLL_MS;
            }
        }
        else if ((int32_t)(now - deadline) >= 0)
            fail(2);
        else
            retry(now, 0);
    }
}
void GimbalManual_GetStatus(GimbalManualStatus *s)
{
    if (s)
    {
        *s = info;
        s->tilt_cmd_cdeg = (int16_t)(((int16_t)Servo_GetAngle() - 45) * 100);
        if (HAL_GetTick() - info.angle_tick > 500U) s->angle_valid = 0;
    }
}
