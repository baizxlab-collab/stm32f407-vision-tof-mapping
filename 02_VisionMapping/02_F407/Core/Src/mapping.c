#include "mapping.h"

#include "mapping_config.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#define MAP_PI 3.14159265358979323846

static MapPoint map_points[MAP_POINT_CAPACITY];
static uint16_t valid_point_count;
static uint32_t map_revision;

/* 清空按扫描角度索引的稀疏地图点表。 */
void Mapping_Init(void)
{
  memset(map_points, 0, sizeof(map_points));
  valid_point_count = 0U;
  map_revision++;
}

static int32_t mapping_slot(int16_t slot_angle_cdeg)
{
  int32_t offset = (int32_t)slot_angle_cdeg - PAN_SCAN_MIN_DEG * 100;
  int32_t slot = (offset + PAN_SCAN_STEP_DEG * 50) / (PAN_SCAN_STEP_DEG * 100);
  if (offset < 0 || slot_angle_cdeg > PAN_SCAN_MAX_DEG * 100 ||
      slot >= MAP_POINT_CAPACITY) return -1;
  return slot;
}

void Mapping_RemoveAngle(int16_t slot_angle_cdeg)
{
  int32_t slot = mapping_slot(slot_angle_cdeg);
  if (slot >= 0 && map_points[slot].valid != 0U)
  {
    map_points[slot].valid = 0U;
    valid_point_count--;
    map_revision++;
  }
}

uint8_t Mapping_AddSample(int16_t slot_angle_cdeg, int16_t angle_cdeg,
                         uint16_t distance_mm)
{
  int32_t rounded_index = mapping_slot(slot_angle_cdeg);
  float radians, sine, cosine;
  float x_mm, y_mm;
  MapPoint *point;
  if (rounded_index < 0 || distance_mm < MAP_MIN_VALID_RANGE_MM ||
      distance_mm > MAP_MAX_VALID_RANGE_MM) return 0U;

  /* 约定：0°朝前为 +Y，角度向右为正，因此 x=d·sin(theta), y=d·cos(theta)。 */
  radians = ((float)angle_cdeg / 100.0f) * ((float)MAP_PI / 180.0f);
  sine = sinf(radians);
  cosine = cosf(radians);
  /* 先在传感器轴系构造点，再旋转平移到云台局部坐标系。 */
  x_mm = MAP_SENSOR_OFFSET_X_MM * cosine +
         ((float)distance_mm + MAP_SENSOR_OFFSET_Y_MM) * sine;
  y_mm = -MAP_SENSOR_OFFSET_X_MM * sine +
         ((float)distance_mm + MAP_SENSOR_OFFSET_Y_MM) * cosine;
  if (x_mm < -32768.0f || x_mm > 32767.0f ||
      y_mm < -32768.0f || y_mm > 32767.0f) return 0U;
  /* 同一方位更新原槽位，保存最近一轮测得的障碍端点。 */
  point = &map_points[rounded_index];
  if (point->valid == 0U) valid_point_count++;
  point->x_mm = (int16_t)((x_mm >= 0.0f) ? (x_mm + 0.5f) : (x_mm - 0.5f));
  point->y_mm = (int16_t)((y_mm >= 0.0f) ? (y_mm + 0.5f) : (y_mm - 0.5f));
  point->angle_cdeg = (int16_t)angle_cdeg;
  point->range_mm = distance_mm;
  point->valid = 1U;
  map_revision++;
  return 1U;
}

uint16_t Mapping_GetValidCount(void)
{
  return valid_point_count;
}

uint16_t Mapping_GetPointCount(void)
{
  return MAP_POINT_CAPACITY;
}

uint8_t Mapping_GetPoint(uint16_t index, MapPoint *point)
{
  if ((point == NULL) || (index >= MAP_POINT_CAPACITY)) return 0U;
  *point = map_points[index];
  return point->valid;
}

uint8_t Mapping_AddPolar(int16_t angle_cdeg, uint16_t distance_mm)
{
  return Mapping_AddSample(angle_cdeg, angle_cdeg, distance_mm);
}

uint32_t Mapping_GetRevision(void)
{
  return map_revision;
}

uint8_t Mapping_TransformLocal(const MapPoint *local, const MapPose2D *pose,
                               MapWorldPoint *world)
{
  float radians, sine, cosine;
  if (local == NULL || pose == NULL || world == NULL || !local->valid) return 0U;
  radians = pose->yaw_cdeg * ((float)MAP_PI / 18000.0f);
  sine = sinf(radians);
  cosine = cosf(radians);
  world->x_mm = pose->x_mm + local->x_mm * cosine + local->y_mm * sine;
  world->y_mm = pose->y_mm - local->x_mm * sine + local->y_mm * cosine;
  return 1U;
}
