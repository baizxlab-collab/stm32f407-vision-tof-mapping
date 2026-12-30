#include "mapping_app.h"
#include "chassis.h"
#include "mapping_config.h"
#include "mapping.h"
#include "map_display.h"
#include "pan_motor.h"
#include "scan.h"
#include "vl53l1_port.h"
#include "oled_hal.h"
#include "servo.h"
#include "pitch_track.h"
#include "motor_track.h"
#include "openmv_video.h"
#include "usart.h"
#include "app_menu.h"
#include "app_keys.h"
#include <stdio.h>
#include "gimbal_manual.h"
#include "protocol.h"

/* 跟踪、扫描、蓝牙手动三套上层控制器共用USART1，但任何时刻只运行一套。
 * 跟踪模式：原motor_track.c、pitch_track.c正常执行。
 * 扫描模式：独立scan.c控制水平轴，原俯仰PWM保持机械水平。
 * 切换模式：给原速度跟踪器无目标，先停止并同步其内部状态。 */
static MappingAppMode mode;
static volatile uint8_t scan_rx_owner;
static uint8_t scan_rx_byte;
static uint8_t oled_ready;
static uint8_t tof_ready;
static uint8_t saved_pitch_angle;
static uint32_t mode_tick;
static uint32_t last_stop_attempt;
static uint8_t stop_sent;
static uint8_t track_range_wait;
static uint8_t track_range_valid;
static uint16_t track_range_mm;
static uint32_t track_range_tick;
static uint32_t next_range_poll;
static uint8_t restore_pitch;
static uint8_t emergency_latched;

static uint8_t switching(void)
{
    return mode == MAP_APP_STOP_FOR_SCAN || mode == MAP_APP_STOP_FOR_TRACK ||
           mode == MAP_APP_STOP_FOR_HOME || mode == MAP_APP_STOP_FOR_MANUAL;
}

/* abort停止旧接收；随后原驱动或扫描解析器各自接管一个字节的接收。
 * 关中断只覆盖这个短交接，避免回调在旧/新缓冲区之间发生。 */
static void select_uart_owner(uint8_t scan)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    (void)HAL_UART_AbortReceive(&huart1);
    scan_rx_owner = scan;
    PanMotor_RxError();
    if (scan != 0U)
        (void)HAL_UART_Receive_IT(&huart1, &scan_rx_byte, 1U);
    else
        MotorTrack_Init();
    __set_PRIMASK(mask);
}

MappingAppMode MappingApp_GetMode(void) { return mode; }

void MappingApp_GetStatus(MappingAppStatus *status)
{
    if (status == NULL) return;
    status->mode = mode;
    status->oled_ready = oled_ready;
    status->tof_ready = tof_ready;
    status->range_valid = track_range_valid && HAL_GetTick() - track_range_tick <= 300U;
    status->range_mm = track_range_mm;
}

uint8_t MappingApp_GetTrackingTarget(uint16_t *x, uint32_t *tick)
{
    if (mode != MAP_APP_TRACK) return 0U;
    return OpenMV_Video_GetSpiTarget(x, tick);
}

void MappingApp_MotorTrackProcess(void)
{
    if (!emergency_latched && !Protocol_EmergencyPending() && mode != MAP_APP_SCAN &&
        mode != MAP_APP_MANUAL)
        MotorTrack_Process();
}

void MappingApp_PitchTrackProcess(void)
{
    if (!emergency_latched && !Protocol_EmergencyPending() && mode == MAP_APP_TRACK)
        PitchTrack_Process();
}

void MappingApp_MotorRxCplt(void)
{
    if (scan_rx_owner != 0U)
    {
        PanMotor_RxByte(scan_rx_byte);
        (void)HAL_UART_Receive_IT(&huart1, &scan_rx_byte, 1U);
    }
    else
        MotorTrack_UartRxCplt();
}

void MappingApp_MotorRxError(void)
{
    if (scan_rx_owner != 0U)
    {
        PanMotor_RxError();
        (void)HAL_UART_Receive_IT(&huart1, &scan_rx_byte, 1U);
    }
    else
        MotorTrack_UartError();
}

void MappingApp_Init(void)
{
    AppKeys_Init();
    /* 上电先显示主菜单。原跟踪器收到无目标，只停止，不自动追球。 */
    mode = MAP_APP_HOME;
    emergency_latched = 0U;
    scan_rx_owner = 0U;
    Mapping_Init();
    /* 新外设缺失不会进入Error_Handler，旧跟踪和视频仍可使用。
     * 初始化阶段允许短等待，扫描与运行阶段采用状态机。 */
    oled_ready = (MapDisplay_Init() == HAL_OK) ? 1U : 0U;
    tof_ready = (ToF_Init() == HAL_OK) ? 1U : 0U;
    track_range_wait = track_range_valid = 0U;
    restore_pitch = 0U;
    AppMenu_Init();
}

uint8_t MappingApp_RequestMode(MappingAppMode requested)
{
    Chassis_Stop(); /* 包含触摸菜单发起的切换，底盘不能继续旧运动。 */
    if (emergency_latched || Protocol_EmergencyPending()) return 0U;
    if (requested != MAP_APP_HOME && requested != MAP_APP_TRACK && requested != MAP_APP_SCAN &&
        requested != MAP_APP_MANUAL)
        return 0U;
    if (requested == mode) return 1U;
    /* 长按返回可以取消尚未启动的扫描；其他请求需等本次交接完成。 */
    if (switching() && requested != MAP_APP_HOME) return 0U;
    if (requested == MAP_APP_SCAN && !tof_ready) return 0U;
    GimbalManual_Cancel();
    if (mode == MAP_APP_SCAN) PanScan_Stop();
    if (requested == MAP_APP_SCAN)
    {
        saved_pitch_angle = Servo_GetAngle();
        restore_pitch = 1U;
        /* 只调用现有的角度接口，不改变PWM换算或舵机控制参数。 */
        Servo_SetAngle(MAP_SCAN_HORIZONTAL_SERVO_DEG);
    }
    mode =
        requested == MAP_APP_SCAN
            ? MAP_APP_STOP_FOR_SCAN
            : (requested == MAP_APP_TRACK ? MAP_APP_STOP_FOR_TRACK
                                          : (requested == MAP_APP_MANUAL ? MAP_APP_STOP_FOR_MANUAL
                                                                         : MAP_APP_STOP_FOR_HOME));
    (void)ToF_StopMeasurement();
    track_range_wait = track_range_valid = 0U;
    mode_tick = HAL_GetTick();
    last_stop_attempt = mode_tick - 40U;
    stop_sent = 0U;
    return 1U;
}

uint8_t MappingApp_RequestToggle(void)
{
    return MappingApp_RequestMode(mode == MAP_APP_SCAN ? MAP_APP_TRACK : MAP_APP_SCAN);
}

uint8_t MappingApp_RequestRescan(void)
{
    if (emergency_latched || Protocol_EmergencyPending() || mode != MAP_APP_SCAN || !tof_ready)
        return 0U;
    return PanScan_Restart();
}

static void process_switch(uint32_t now)
{
    /* 原跟踪器已被无目标门控；至少执行超过一个40ms控制周期。
     * 独立停止帧同时保证上电尚未开始跟踪时也能停止水平轴。 */
    if (!stop_sent && now - last_stop_attempt >= 40U)
    {
        last_stop_attempt = now;
        stop_sent = (PanMotor_Stop() == HAL_OK) ? 1U : 0U;
    }
    if (!stop_sent || now - mode_tick < MAP_MODE_STOP_SETTLE_MS) return;
    if (mode == MAP_APP_STOP_FOR_SCAN)
    {
        select_uart_owner(1U);
        Mapping_Init();
        mode = MAP_APP_SCAN;
        PanScan_Init(); /* 此时电机实际姿态记为本轮地图的0°。 */
    }
    else
    {
        select_uart_owner(mode == MAP_APP_STOP_FOR_MANUAL ? 1U : 0U);
        if (restore_pitch)
        {
            Servo_SetAngle(saved_pitch_angle);
            restore_pitch = 0U;
        }
        if (mode == MAP_APP_STOP_FOR_TRACK)
        {
            PitchTrack_Init();
            mode = MAP_APP_TRACK;
        }
        else if (mode == MAP_APP_STOP_FOR_MANUAL)
        {
            mode = MAP_APP_MANUAL;
            GimbalManual_Init();
        }
        else
            mode = MAP_APP_HOME;
    }
}

static void track_ranging(uint32_t now)
{
    uint16_t distance;
    if (!tof_ready) return;
    if (!track_range_wait)
    {
        if (ToF_StartContinuousMeasurement() != HAL_OK)
        {
            tof_ready = 0U;
            return;
        }
        track_range_tick = now;
        next_range_poll = now + 10U;
        track_range_wait = 1U;
    }
    else if (now - track_range_tick >= 300U)
    {
        (void)ToF_StopMeasurement();
        track_range_valid = track_range_wait = 0U;
    }
    else if ((int32_t)(now - next_range_poll) >= 0)
    {
        next_range_poll = now + 10U;
        if (ToF_IsDataReady())
        {
            track_range_valid = ToF_ReadContinuousDistance(&distance);
            if (track_range_valid && distance >= MAP_MIN_VALID_RANGE_MM &&
                distance <= MAP_MAX_VALID_RANGE_MM)
                track_range_mm = distance;
            else
                track_range_valid = 0U;
            track_range_tick = now;
            /* 跟踪模式的俯仰角会变，且没有同步方位，因此只显示测距，不写二维地图。 */
        }
    }
}

void MappingApp_Process(void)
{
    uint32_t now = HAL_GetTick();
    AppMenu_HandleKey(AppKeys_Process());
    AppMenu_FastProcess();
    AppMenu_InputProcess(); /* 触摸/抬笔事件不受视频DMA门控。 */
    /* 返回回调因噪声丢失时只重启本模式的接收，不交换控制器。 */
    if (scan_rx_owner && huart1.RxState == HAL_UART_STATE_READY)
        (void)HAL_UART_Receive_IT(&huart1, &scan_rx_byte, 1U);
    if (emergency_latched || Protocol_EmergencyPending())
    {
        /* 锁定期间保持舵机当前PWM，不恢复扫描前角度、不发送运动命令。 */
        AppMenu_Process();
        return;
    }
    if (mode == MAP_APP_MANUAL) GimbalManual_Process();
    if (switching())
        process_switch(now);
    else if (OpenMV_Video_CanRunAuxTask() == 0U)
    {
        /* 主循环马上回到视频处理；按键和原跟踪已处理，不等待I2C。 */
        AppMenu_Process();
        return;
    }
    else if (mode == MAP_APP_SCAN)
    {
        PanScan_Process();
    }
    else
        track_ranging(now);
    AppMenu_Process();
    if (oled_ready && OpenMV_Video_CanRunAuxTask())
    {
        OLED_UpdateProcess();
    }
}

uint8_t MappingApp_IsEmergency(void) { return emergency_latched; }
uint8_t MappingApp_EmergencyStop(void)
{
    HAL_StatusTypeDef result;
    emergency_latched = 1U; /* 先封住菜单及所有控制器，后发送停止帧。 */
    GimbalManual_Cancel();
    restore_pitch = 0U;
    result = PanMotor_Stop();
    if (mode == MAP_APP_SCAN) PanScan_Stop();
    (void)ToF_StopMeasurement();
    track_range_wait = track_range_valid = 0U;
    mode = MAP_APP_HOME;
    return result == HAL_OK;
}
void MappingApp_ClearEmergency(void)
{
    /* 解除只回空闲，不恢复任何旧命令，必须重新选择运行模式。 */
    emergency_latched = 0U;
    mode = MAP_APP_HOME;
    restore_pitch = 0U;
    select_uart_owner(0U);
}
