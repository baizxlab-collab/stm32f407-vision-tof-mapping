/* openmv_test11_lcd_pages 模块摘录。在原工程 SysTick_Handler 的 HAL_IncTick() 后调用
 * Chassis_SafetyTickISR()。 USART2 回调保留蓝牙急停入口。跟踪/视频以两个 mode_bridge.c 为编译单元。
 * 建图算法参考 SuperPixelElectronics / STM32 Navigation Mapping Car。 */
#ifndef CHASSIS_H
#define CHASSIS_H
#include <stdint.h>
/* vx/vy=mm/s目标、wz=rad/s目标，开环未标定，不是实测速度。 */
typedef struct
{
    float vx, vy, wz;
    int16_t left_target, right_target, left_duty, right_duty;
    uint8_t hardware_ready, estop, timed_out;
} ChassisStatus;
void Chassis_EarlySafeInit(void);
void Chassis_Init(void);
void Chassis_Process(void);
void Chassis_SafetyTickISR(void);
void Chassis_EmergencyCutoffISR(void);
uint8_t Chassis_SetVelocity(float vx, float vy, float wz);
void Chassis_Stop(void);
void Chassis_EmergencyStop(void);
void Chassis_ClearEmergency(void);
void Chassis_GetStatus(ChassisStatus *status);
#endif
