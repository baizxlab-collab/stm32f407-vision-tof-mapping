#include "chassis.h"
#include "chassis_config.h"
#include "tb6612.h"
#include "main.h"
#include "protocol.h"
#include <string.h>
static ChassisStatus state;
static volatile uint8_t lease_active, timeout_pending, estop_latched;
static volatile uint32_t command_tick;
static uint32_t ramp_tick, left_zero_tick, right_zero_tick;
static int8_t left_sign, right_sign;
void Chassis_EarlySafeInit(void) { TB6612_EarlySafeInit(); }
void Chassis_Init(void)
{
    memset(&state, 0, sizeof(state));
    lease_active = timeout_pending = estop_latched = 0U;
    ramp_tick = left_zero_tick = right_zero_tick = HAL_GetTick();
    left_sign = right_sign = 0;
    state.hardware_ready = TB6612_Init();
}
static int16_t clamp_duty(float value)
{
    if (value > CHASSIS_MAX_DUTY_PERMILLE) return CHASSIS_MAX_DUTY_PERMILLE;
    if (value < -CHASSIS_MAX_DUTY_PERMILLE) return -CHASSIS_MAX_DUTY_PERMILLE;
    return (int16_t)(value >= 0 ? value + 0.5f : value - 0.5f);
}
uint8_t Chassis_SetVelocity(float vx, float vy, float wz)
{
    uint32_t mask;
    float translation, rotation;
    /* 同时拒绝NaN/无穷大、横移、越界和急停请求。 */
    if (!(vx >= -500.0f && vx <= 500.0f) || vy != 0.0f || !(wz >= -3.0f && wz <= 3.0f) ||
        !state.hardware_ready)
        return 0U;
    translation = vx * 1000.0f / CHASSIS_OPENLOOP_SPEED_SCALE;
    rotation = wz * 1000.0f / CHASSIS_OPENLOOP_YAW_SCALE;
    mask = __get_PRIMASK();
    __disable_irq();
    if (estop_latched || Protocol_EmergencyPending())
    {
        __set_PRIMASK(mask);
        return 0U;
    }
    if (timeout_pending) Chassis_Stop(); /* 新命令不能继承超时前实际占空比。 */
    state.vx = vx;
    state.vy = vy;
    state.wz = wz;
    state.left_target = clamp_duty(translation - rotation);
    state.right_target = clamp_duty(translation + rotation);
    state.timed_out = timeout_pending = 0U;
    command_tick = HAL_GetTick();
    lease_active = (state.left_target || state.right_target) ? 1U : 0U;
    __set_PRIMASK(mask);
    if (!lease_active) Chassis_Stop();
    return 1U;
}
void Chassis_SafetyTickISR(void)
{
    /* 主循环绘图时仍能关闭STBY；这是停止驱动，轮子仍可能惯性滑行。 */
    if (lease_active && (uint32_t)(HAL_GetTick() - command_tick) >= CHASSIS_COMMAND_TIMEOUT_MS)
    {
        TB6612_CutoffISR();
        lease_active = 0U;
        timeout_pending = 1U;
    }
}
void Chassis_EmergencyCutoffISR(void)
{
    estop_latched = 1U;
    lease_active = 0U;
    TB6612_CutoffISR();
}
void Chassis_Stop(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    TB6612_CutoffISR();
    lease_active = 0U;
    state.vx = state.vy = state.wz = 0.0f;
    state.left_target = state.right_target = state.left_duty = state.right_duty = 0;
    left_zero_tick = right_zero_tick = HAL_GetTick();
    __set_PRIMASK(mask);
}
void Chassis_EmergencyStop(void)
{
    Chassis_EmergencyCutoffISR();
    Chassis_Stop();
    state.estop = 1U;
}
void Chassis_ClearEmergency(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    Chassis_Stop();
    estop_latched = state.estop = 0U;
    timeout_pending = state.timed_out = 0U;
    __set_PRIMASK(mask);
}
static int16_t ramp_wheel(int16_t actual, int16_t target, int8_t *last_sign, uint32_t *zero_tick,
                          uint32_t now)
{
    int16_t desired = target, previous = actual;
    int8_t sign = target > 0 ? 1 : (target < 0 ? -1 : 0);
    if (actual && ((actual > 0 && target < 0) || (actual < 0 && target > 0))) desired = 0;
    if (!actual && sign && *last_sign && sign != *last_sign &&
        (uint32_t)(now - *zero_tick) < CHASSIS_REVERSE_PAUSE_MS)
        return 0;
    if (actual < desired)
    {
        actual += CHASSIS_RAMP_STEP_PERMILLE;
        if (actual > desired) actual = desired;
    }
    else if (actual > desired)
    {
        actual -= CHASSIS_RAMP_STEP_PERMILLE;
        if (actual < desired) actual = desired;
    }
    if (actual)
        *last_sign = actual > 0 ? 1 : -1;
    else if (previous)
        *zero_tick = now;
    return actual;
}
void Chassis_Process(void)
{
    uint32_t now = HAL_GetTick(), mask = __get_PRIMASK();
    __disable_irq();
    if (timeout_pending)
    {
        timeout_pending = 0U;
        Chassis_Stop();
        state.timed_out = 1U;
    }
    if (estop_latched || Protocol_EmergencyPending() || !state.hardware_ready || !lease_active)
    {
        TB6612_CutoffISR();
        __set_PRIMASK(mask);
        return;
    }
    if ((uint32_t)(now - ramp_tick) >= CHASSIS_RAMP_PERIOD_MS)
    {
        ramp_tick = now;
        state.left_duty =
            ramp_wheel(state.left_duty, state.left_target, &left_sign, &left_zero_tick, now);
        state.right_duty =
            ramp_wheel(state.right_duty, state.right_target, &right_sign, &right_zero_tick, now);
        TB6612_Apply(state.left_duty, state.right_duty);
    }
    __set_PRIMASK(mask);
}
void Chassis_GetStatus(ChassisStatus *s)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (s)
    {
        *s = state;
        s->estop = estop_latched;
        if (timeout_pending) s->timed_out = 1U;
        if (timeout_pending || estop_latched) s->left_duty = s->right_duty = 0;
    }
    __set_PRIMASK(mask);
}
