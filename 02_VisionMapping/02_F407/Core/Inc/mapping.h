#ifndef MAPPING_H
#define MAPPING_H

#include "mapping_config.h"
#include <stdint.h>

#define MAP_POINT_CAPACITY (((PAN_SCAN_MAX_DEG - PAN_SCAN_MIN_DEG) / PAN_SCAN_STEP_DEG) + 1)

typedef struct
{
  int16_t x_mm;
  int16_t y_mm;
  int16_t angle_cdeg;
  uint16_t range_mm;
  uint8_t valid;
} MapPoint;

/* 未来底盘接入接口：局部毫米点 + 机器人/云台位姿 -> 上一级坐标系。
 * 不读编码器或IMU，位姿由调用者提供；正角仍为从+Y朝+X转。 */
typedef struct {
  float x_mm;
  float y_mm;
  float yaw_cdeg;
} MapPose2D;
typedef struct {
  float x_mm;
  float y_mm;
} MapWorldPoint;
uint8_t Mapping_TransformLocal(const MapPoint *local, const MapPose2D *pose,
                               MapWorldPoint *world);

void Mapping_Init(void);
uint8_t Mapping_AddPolar(int16_t angle_cdeg, uint16_t distance_mm);
/* slot_angle为指令方位，angle为到位反馈；地图中只保存毫米。 */
uint8_t Mapping_AddSample(int16_t slot_angle_cdeg, int16_t angle_cdeg,
                         uint16_t distance_mm);
void Mapping_RemoveAngle(int16_t slot_angle_cdeg);
uint16_t Mapping_GetValidCount(void);
uint16_t Mapping_GetPointCount(void);
uint8_t Mapping_GetPoint(uint16_t index, MapPoint *point);
/* 点表变化版本；显示层据此更新派生栅格，避免每轮主循环重复膨胀。 */
uint32_t Mapping_GetRevision(void);

#endif
