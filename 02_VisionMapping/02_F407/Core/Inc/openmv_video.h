#ifndef OPENMV_VIDEO_H
#define OPENMV_VIDEO_H

#include <stdint.h>

/* OpenMV H7 Plus 的 SPI2 → STM32F407 的 SPI1，传输绿球坐标及 RGB565 视频。 */
/* 初始化 LCD、SPI1、DMA；USART2由蓝牙独占。 */
void OpenMV_Video_Init(void);
/* 只门控LCD绘图，SPI/DMA和坐标接收始终运行。 */
void OpenMV_Video_SetDisplayEnabled(uint8_t enabled);
/* 在主循环中反复调用：解析完整帧、绘屏、处理超时和重新启动 DMA。 */
void OpenMV_Video_Process(void);
/* 有完整帧/错误/重启任务时禁止辅助I2C任务；视频接收先处理。 */
uint8_t OpenMV_Video_CanRunAuxTask(void);
/* Returns the latest SPI frame target; zero until the first complete frame. */
uint8_t OpenMV_Video_GetSpiTarget(uint16_t *x, uint32_t *tick);
/* Latest x/y are from the same validated SPI frame; 567/789 means no ball. */
uint8_t OpenMV_Video_GetSpiTargetXY(uint16_t *x, uint16_t *y, uint32_t *tick);

/* 菜单只读取统计快照，不干预SPI/DMA或视频缓冲区。 */
typedef struct {
  uint8_t fps, draw_ms, online;
  uint32_t frames, errors;
} OpenMVVideoStatus;
void OpenMV_Video_GetStatus(OpenMVVideoStatus *status);

#endif
