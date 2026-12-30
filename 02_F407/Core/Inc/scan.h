#ifndef SCAN_H
#define SCAN_H

#include <stdint.h>

typedef enum {
  SCAN_ERR_NONE = 0,
  SCAN_ERR_ENABLE_TX = 1,
  SCAN_ERR_BASE_TX = 2,
  SCAN_ERR_BASE_TIMEOUT = 3,
  SCAN_ERR_MOVE_TX = 4,
  SCAN_ERR_MOVE_TIMEOUT = 5,
  SCAN_ERR_STATUS_TX = 6,
  SCAN_ERR_STATUS_TIMEOUT = 7,
  SCAN_ERR_POSITION_TX = 8,
  SCAN_ERR_POSITION_TIMEOUT = 9,
  SCAN_ERR_ANGLE = 10,
  SCAN_ERR_TOF_START = 11,
  SCAN_ERR_TOF_STOP = 12,
  SCAN_ERR_INTERNAL = 13,
  SCAN_ERR_STOP_TX = 14
} ScanError;

typedef struct {
  ScanError error;
  int16_t target_cdeg;
  int16_t measured_cdeg;
  uint8_t motor_status;
} ScanDiagnostics;

typedef struct {int16_t min_deg,max_deg,step_deg;uint16_t speed_rpm;} ScanConfig;
uint8_t PanScan_SetConfig(const ScanConfig *config);
void PanScan_GetConfig(ScanConfig *config);
void PanScan_Init(void);
void PanScan_Stop(void);
void PanScan_Process(void);
uint8_t PanScan_IsActive(void);
uint8_t PanScan_GetLatest(int16_t *angle_cdeg, uint16_t *range_mm,
                          uint8_t *range_valid);
uint8_t PanScan_HasError(void);
uint8_t PanScan_IsComplete(void);
/* 完成后重新扫描，沿用本轮原点，避免把末端当成新零方向。 */
uint8_t PanScan_Restart(void);
uint32_t PanScan_GetElapsedMs(void);
void PanScan_GetDiagnostics(ScanDiagnostics *info);

#endif
