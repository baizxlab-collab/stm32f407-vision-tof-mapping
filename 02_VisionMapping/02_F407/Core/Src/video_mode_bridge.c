/* 单帧SPI接收与分块绘图，跟踪调度转交模式管理器，串口回调将USART2独占交给蓝牙。
 * Keil只编译本文件；不要再把openmv_video.c单独加入编译，否则符号重复。 */
#define MotorTrack_Process MappingApp_MotorTrackProcess
#define PitchTrack_Process MappingApp_PitchTrackProcess
#define MotorTrack_UartRxCplt MappingApp_MotorRxCplt
#define MotorTrack_UartError MappingApp_MotorRxError
#include "openmv_video.c"
