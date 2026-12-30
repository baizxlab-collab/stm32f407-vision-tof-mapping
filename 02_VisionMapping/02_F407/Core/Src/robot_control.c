#include "robot_control.h"
#include "bluetooth.h"
#include "bluetooth_config.h"
#include "protocol.h"
#include "chassis.h"
#include "mapping_app.h"
#include "gimbal_manual.h"
#include "scan.h"
#include "mapping.h"
#include "servo.h"
#include "openmv_video.h"
#include "app_menu.h"
#include "pan_motor.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static int32_t speed = CHASSIS_DEFAULT_SPEED_MM_S;
static uint8_t stop_tx_ok;
static uint32_t stop_retry_tick;
static GimbalManualState previous_gimbal;
RobotMode_t RobotControl_GetMode(void)
{
    if (MappingApp_IsEmergency()) return ROBOT_MODE_ESTOP;
    switch (MappingApp_GetMode())
    {
    case MAP_APP_HOME:
        return ROBOT_MODE_HOME;
    case MAP_APP_TRACK:
        return ROBOT_MODE_TRACK;
    case MAP_APP_SCAN:
        return ROBOT_MODE_MAPPING;
    case MAP_APP_MANUAL:
        return ROBOT_MODE_MANUAL;
    default:
        return ROBOT_MODE_SWITCHING;
    }
}
const char *RobotControl_ModeName(void)
{
    static const char *names[] = {"MANUAL", "MAP", "AUTO", "ESTOP", "HOME", "TRACK", "SWITCHING"};
    return names[RobotControl_GetMode()];
}
void RobotControl_Init(void)
{
    Chassis_Init();
    speed = CHASSIS_DEFAULT_SPEED_MM_S;
    stop_tx_ok = 0;
    previous_gimbal = GIMBAL_OFF;
}
void RobotControl_EmergencyFastProcess(void)
{
    if (Protocol_EmergencyPending())
    {
        uint32_t mask;
        Chassis_EmergencyStop();
        stop_tx_ok = MappingApp_EmergencyStop();
        stop_retry_tick = HAL_GetTick();
        /* 丢弃急停前未执行的普通命令；清除锁定后也不会重放旧运动。 */
        mask = __get_PRIMASK();
        __disable_irq();
        Bluetooth_FlushInput();
        Protocol_AcknowledgeEmergency();
        __set_PRIMASK(mask);
        AppMenu_OnRemoteControl(0U);
        (void)Bluetooth_Send("OK,ESTOP,LOCKED\r\n");
    }
    if (MappingApp_IsEmergency() && !stop_tx_ok && HAL_GetTick() - stop_retry_tick >= 40U)
    {
        stop_retry_tick = HAL_GetTick();
        stop_tx_ok = (PanMotor_Stop() == HAL_OK);
    }
}
static void angle_text(char *out, size_t size, int16_t angle)
{
    int a = abs(angle);
    snprintf(out, size, "%s%d.%02d", angle < 0 ? "-" : "", a / 100, a % 100);
}
static void status(void)
{
    char out[720], pan[20] = "N/A", sample[20] = "N/A", tilt[20];
    MappingAppStatus app;
    GimbalManualStatus g;
    BluetoothStats bt;
    ProtocolStats p;
    OpenMVVideoStatus v;
    ScanConfig cfg;
    ScanDiagnostics diag;
    ChassisStatus chassis;
    int16_t a = 0;
    uint16_t distance = 0;
    uint8_t valid = 0;
    const char *source = "N/A";
    MappingApp_GetStatus(&app);
    GimbalManual_GetStatus(&g);
    Bluetooth_GetStats(&bt);
    Protocol_GetStats(&p);
    Chassis_GetStatus(&chassis);
    OpenMV_Video_GetStatus(&v);
    PanScan_GetConfig(&cfg);
    PanScan_GetDiagnostics(&diag);
    if (app.mode == MAP_APP_MANUAL && g.angle_valid) angle_text(pan, sizeof(pan), g.pan_cdeg);
    if (app.mode == MAP_APP_SCAN)
    {
        PanScan_GetLatest(&a, &distance, &valid);
        angle_text(sample, sizeof(sample), a);
        source = "SCAN_LAST_SAMPLE";
    }
    else if (app.range_valid)
    {
        distance = app.range_mm;
        valid = 1;
        source = "CONTINUOUS";
    }
    angle_text(tilt, sizeof(tilt), (int16_t)(((int16_t)Servo_GetAngle() - 45) * 100));
    /* 缺失底盘/导航/位置反馈一律N/A。PAN_SAMPLE是扫描采样方位，不冒充运动中实时角。 */
    snprintf(
        out, sizeof(out),
        "STATUS,BEGIN\r\nMODE=%s\r\nPAN=%s\r\nPAN_SAMPLE=%s\r\nTILT=N/A\r\nTILT_CMD=%s\r\nTOF=%s",
        RobotControl_ModeName(), pan, sample, tilt, valid ? "" : "N/A");
    if (valid)
    {
        char range[16];
        snprintf(range, sizeof(range), "%u", distance);
        (void)snprintf(out + strlen(out), sizeof(out) - strlen(out), "%s", range);
    }
    (void)snprintf(out + strlen(out), sizeof(out) - strlen(out),
                   "\r\nTOF_SOURCE=%s\r\nCHASSIS=%s\r\nSPEED_SET=%ld\r\nPWM_L=%d\r\nPWM_R=%"
                   "d\r\nCHASSIS_TIMEOUT=%u\r\nVL=N/A\r\nVR=N/A\r\nX=N/A\r\nY=N/A\r\nYAW=N/A\r\n"
                   "SCANCFG=%d,%d,%d,%u\r\nSCAN_ACTIVE=%u\r\nSCAN_DONE=%u\r\nSCAN_ERROR=%u\r\nMAP_"
                   "POINTS=%u\r\n"
                   "VIDEO_FPS=%u\r\nBT_BAUD=%lu\r\nBT_LINK=N/"
                   "A\r\nBT_RX=%lu\r\nBT_RX_DROP=%lu\r\nBT_UART_ERROR=%lu\r\nBT_TX_DROP=%lu\r\nBAD_"
                   "LINES=%lu\r\nQUEUE_DROP=%lu\r\n"
                   "GIMBAL_STATE=%u\r\nGIMBAL_ERROR=%u\r\nESTOP_STOP_TX=%u\r\nSTATUS,END\r\n",
                   source, chassis.hardware_ready ? "OPEN_LOOP" : "NOT_READY", (long)speed,
                   chassis.left_duty, chassis.right_duty, chassis.timed_out, cfg.min_deg,
                   cfg.max_deg, cfg.step_deg, cfg.speed_rpm, PanScan_IsActive(),
                   PanScan_IsComplete(), diag.error, Mapping_GetValidCount(), v.fps,
                   (unsigned long)BLUETOOTH_BAUD_RATE, (unsigned long)bt.rx_bytes,
                   (unsigned long)bt.rx_drops, (unsigned long)bt.uart_errors,
                   (unsigned long)bt.tx_drops, (unsigned long)p.bad_lines,
                   (unsigned long)p.queue_drops, g.state, g.error, stop_tx_ok);
    (void)Bluetooth_Send(out);
}
static void mode_request(MappingAppMode requested, uint8_t page)
{
    Chassis_Stop();
    if (MappingApp_RequestMode(requested))
    {
        AppMenu_OnRemoteControl(page);
        (void)Bluetooth_Send("OK,MODE,REQUESTED\r\n");
    }
    else
        (void)Bluetooth_Send("ERR,MODE_BUSY_OR_TOF_NOT_READY\r\n");
}
static void command(const ProtocolCommand *c)
{
    const char *reply = "ERR,BAD_COMMAND_OR_RANGE\r\n";
    if (c->kind == CMD_STATUS)
    {
        status();
        return;
    }
    if (c->kind == CMD_ESTOP)
    {
        Protocol_RequestEmergency();
        RobotControl_EmergencyFastProcess();
        return;
    }
    if (c->kind == CMD_CLEAR)
    {
        if (MappingApp_IsEmergency() && stop_tx_ok && !Protocol_EmergencyPending())
        {
            Chassis_ClearEmergency();
            MappingApp_ClearEmergency();
            reply = "OK,ESTOP,CLEARED_IDLE\r\n";
        }
        else
            reply = MappingApp_IsEmergency() ? "ERR,STOP_TX_PENDING\r\n" : "ERR,NOT_ESTOP\r\n";
        (void)Bluetooth_Send(reply);
        return;
    }
    if (MappingApp_IsEmergency())
    {
        (void)Bluetooth_Send("ERR,ESTOP_LOCKED\r\n");
        return;
    }
    switch (c->kind)
    {
    case CMD_MANUAL:
        mode_request(MAP_APP_MANUAL, 1U);
        return;
    case CMD_MAP:
    case CMD_SCAN_START:
        if (MappingApp_GetMode() == MAP_APP_SCAN)
        {
            if (PanScan_IsActive())
                reply = "ERR,SCAN_ALREADY_ACTIVE\r\n";
            else
                reply = MappingApp_RequestRescan() ? "OK,SCAN,REQUESTED\r\n"
                                                   : "ERR,SCAN_RESTART_FAILED\r\n";
        }
        else
        {
            mode_request(MAP_APP_SCAN, 2U);
            return;
        }
        break;
    case CMD_SCAN_STOP:
        mode_request(MAP_APP_HOME, 0U);
        return;
    case CMD_AUTO:
        reply = "ERR,AUTO_NOT_IMPLEMENTED\r\n";
        break;
    case CMD_STOP:
        Chassis_Stop();
        reply = "OK,S,DRIVE_DISABLED\r\n";
        break;
    case CMD_SPEED:
        Chassis_Stop();
        speed = c->value[0];
        reply = "OK,SPEED,OPEN_LOOP_SETPOINT\r\n";
        break;
    case CMD_PAN:
        reply = MappingApp_GetMode() != MAP_APP_MANUAL ? "ERR,MANUAL_REQUIRED\r\n"
                                                       : (GimbalManual_SetPan((int16_t)c->value[0])
                                                              ? "OK,PAN,ACCEPTED\r\n"
                                                              : "ERR,PAN_BUSY_OR_NO_FEEDBACK\r\n");
        break;
    case CMD_TILT:
        reply = MappingApp_GetMode() != MAP_APP_MANUAL
                    ? "ERR,MANUAL_REQUIRED\r\n"
                    : (GimbalManual_SetTilt((int16_t)c->value[0]) ? "OK,TILT,COMMAND_SET\r\n"
                                                                  : "ERR,TILT_NOT_READY\r\n");
        break;
    case CMD_SCAN_CONFIG:
    {
        ScanConfig cfg;
        if (MappingApp_GetMode() != MAP_APP_HOME)
        {
            reply = "ERR,SCANCFG_IDLE_REQUIRED\r\n";
            break;
        }
        if (c->value[0] < -180 || c->value[1] > 180 || c->value[2] < 5 || c->value[2] > 30 ||
            c->value[3] < 1 || c->value[3] > 30)
            break;
        cfg.min_deg = (int16_t)c->value[0];
        cfg.max_deg = (int16_t)c->value[1];
        cfg.step_deg = (int16_t)c->value[2];
        cfg.speed_rpm = (uint16_t)c->value[3];
        reply =
            PanScan_SetConfig(&cfg) ? "OK,SCANCFG,RAM_ONLY\r\n" : "ERR,SCANCFG_GRID_OR_RANGE\r\n";
        break;
    }
    case CMD_FORWARD:
    case CMD_BACK:
    case CMD_LEFT:
    case CMD_RIGHT:
        if (MappingApp_GetMode() != MAP_APP_MANUAL)
        {
            reply = "ERR,MANUAL_REQUIRED\r\n";
            break;
        }
        {
            uint8_t ok = 0U;
            if (c->kind == CMD_FORWARD) ok = Chassis_SetVelocity((float)speed, 0, 0);
            if (c->kind == CMD_BACK) ok = Chassis_SetVelocity(-(float)speed, 0, 0);
            if (c->kind == CMD_LEFT)
                ok = Chassis_SetVelocity(0, 0,
                                         (float)CHASSIS_TURN_MRAD_S / 1000.0f * (float)speed /
                                             CHASSIS_DEFAULT_SPEED_MM_S);
            if (c->kind == CMD_RIGHT)
                ok = Chassis_SetVelocity(0, 0,
                                         -(float)CHASSIS_TURN_MRAD_S / 1000.0f * (float)speed /
                                             CHASSIS_DEFAULT_SPEED_MM_S);
            reply = ok ? "OK,CHASSIS,OPEN_LOOP\r\n" : "ERR,CHASSIS_NOT_READY_OR_LOCKED\r\n";
        }
        break;
    default:
        break;
    }
    (void)Bluetooth_Send(reply);
}
void RobotControl_LocalCommand(ProtocolKind kind, int32_t value)
{
    ProtocolCommand c;
    memset(&c, 0, sizeof(c));
    c.kind = kind;
    c.value[0] = value;
    RobotControl_EmergencyFastProcess();
    command(&c);
}
int32_t RobotControl_GetSpeed(void) { return speed; }
void RobotControl_Process(void)
{
    ProtocolCommand c;
    GimbalManualStatus g;
    uint8_t budget = 2;
    RobotControl_EmergencyFastProcess();
    if (MappingApp_GetMode() != MAP_APP_MANUAL) Chassis_Stop();
    while (budget-- && Protocol_Pop(&c))
    {
        if (Protocol_EmergencyPending())
        {
            RobotControl_EmergencyFastProcess();
            break;
        }
        command(&c);
    }
    Chassis_Process();
    GimbalManual_GetStatus(&g);
    if (g.state != previous_gimbal)
    {
        if (g.state == GIMBAL_READY) (void)Bluetooth_Send("EVENT,PAN_READY\r\n");
        if (g.state == GIMBAL_FAULT) (void)Bluetooth_Send("EVENT,PAN_FAULT\r\n");
        previous_gimbal = g.state;
    }
}
