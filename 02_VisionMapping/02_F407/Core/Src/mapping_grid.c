#include "mapping_grid.h"
#include "mapping.h"
#include <string.h>
#include <math.h>
#include <stdlib.h>

#define GRID_BITMAP_BYTES ((MAP_GRID_WIDTH * MAP_GRID_HEIGHT + 7U) / 8U)
#define INFLATION_CELL_RADIUS (MAP_INFLATION_RADIUS_MM / MAP_GRID_CELL_MM)

/* 340x340=115600格，三个位图共43350字节，不依赖OLED大小，不使用动态内存。
 * occupied保存原始占据；inflated保存occupied与圆形结构元素的膨胀结果。 */
static uint8_t occupied[GRID_BITMAP_BYTES];
static uint8_t inflated[GRID_BITMAP_BYTES];
static uint8_t observed_ray[GRID_BITMAP_BYTES];
static uint32_t built_revision;
static uint8_t grid_built;

static uint32_t cell_index(int16_t column, int16_t row)
{
  return (uint32_t)row * MAP_GRID_WIDTH + (uint16_t)column;
}

static uint8_t grid_contains(int16_t column, int16_t row)
{
  return column >= 0 && column < MAP_GRID_WIDTH && row >= 0 && row < MAP_GRID_HEIGHT;
}

static void set_bit(uint8_t *bitmap, int16_t column, int16_t row)
{
  uint32_t index;
  if (!grid_contains(column, row)) return; /* 圆形核越界部分裁剪，不会绕到下一行。 */
  index = cell_index(column, row);
  bitmap[index >> 3] |= (uint8_t)(1U << (index & 7U));
}

static uint8_t get_bit(const uint8_t *bitmap, uint32_t index)
{
  return (bitmap[index >> 3] & (uint8_t)(1U << (index & 7U))) != 0U;
}

uint8_t MappingGrid_WorldToCell(int32_t x_mm, int32_t y_mm,
                                int16_t *column, int16_t *row)
{
  int64_t x = (int64_t)x_mm - MAP_GRID_MIN_X_MM;
  int64_t y = (int64_t)y_mm - MAP_GRID_MIN_Y_MM;
  if (column == NULL || row == NULL || x < 0 || y < 0 ||
      x >= (int64_t)MAP_GRID_WIDTH * MAP_GRID_CELL_MM ||
      y >= (int64_t)MAP_GRID_HEIGHT * MAP_GRID_CELL_MM) return 0U;
  /* 先检查非负范围，再整数除法，避免负坐标被向零取整到地图内部。 */
  *column = (int16_t)(x / MAP_GRID_CELL_MM);
  *row = (int16_t)(y / MAP_GRID_CELL_MM);
  return 1U;
}

static void mark_observed_ray(const MapPoint *point)
{
  float radians = point->angle_cdeg * (3.14159265358979323846f / 18000.0f);
  float sine = sinf(radians), cosine = cosf(radians);
  int32_t origin_x = (int32_t)(MAP_SENSOR_OFFSET_X_MM * cosine + MAP_SENSOR_OFFSET_Y_MM * sine);
  int32_t origin_y = (int32_t)(-MAP_SENSOR_OFFSET_X_MM * sine + MAP_SENSOR_OFFSET_Y_MM * cosine);
  int32_t clearance = MAP_RAY_END_CLEARANCE_MM;
  int16_t x, y, end_x, end_y;
  int16_t dx, dy, sx, sy, error, twice;
  if (point->range_mm <= clearance) return;
  /* 从旋转后的ToF安装位置发出，端点前留100mm，余量与栅格边长分开。 */
  if (!MappingGrid_WorldToCell(origin_x, origin_y, &x, &y) ||
      !MappingGrid_WorldToCell(point->x_mm - (int32_t)(clearance * sine),
                               point->y_mm - (int32_t)(clearance * cosine), &end_x, &end_y)) return;
  dx = (int16_t)abs(end_x - x); dy = (int16_t)-abs(end_y - y);
  sx = (x < end_x) ? 1 : -1; sy = (y < end_y) ? 1 : -1;
  error = (int16_t)(dx + dy);
  for (;;)
  {
    set_bit(observed_ray, x, y);
    if (x == end_x && y == end_y) break;
    twice = (int16_t)(2 * error);
    if (twice >= dy) { error = (int16_t)(error + dy); x = (int16_t)(x + sx); }
    if (twice <= dx) { error = (int16_t)(error + dx); y = (int16_t)(y + sy); }
  }
}

uint8_t MappingGrid_Refresh(void)
{
  uint32_t revision = Mapping_GetRevision();
  uint16_t i;
  MapPoint point;
  int16_t column, row;
  int16_t dx, dy;
  if (grid_built && built_revision == revision) return 0U;
  memset(occupied, 0, sizeof(occupied));
  memset(inflated, 0, sizeof(inflated));
  memset(observed_ray, 0, sizeof(observed_ray));

  for (i = 0U; i < Mapping_GetPointCount(); i++)
  {
    if (!Mapping_GetPoint(i, &point) ||
        !MappingGrid_WorldToCell(point.x_mm, point.y_mm, &column, &row)) continue;
    set_bit(occupied, column, row);
    set_bit(inflated, column, row);
    mark_observed_ray(&point);
    if (!MAP_INFLATION_ENABLE) continue;
    /* 从原始障碍端点展开圆形核，结果只写inflated，绝不作为新种子。
     * 不递归膨胀，不填补射线空白，不把测量点修改成屏幕像素。 */
    for (dy = -INFLATION_CELL_RADIUS; dy <= INFLATION_CELL_RADIUS; dy++)
      for (dx = -INFLATION_CELL_RADIUS; dx <= INFLATION_CELL_RADIUS; dx++)
      {
        int32_t x_mm = (int32_t)dx * MAP_GRID_CELL_MM;
        int32_t y_mm = (int32_t)dy * MAP_GRID_CELL_MM;
        if ((int64_t)x_mm * x_mm + (int64_t)y_mm * y_mm <=
            (int64_t)MAP_INFLATION_RADIUS_MM * MAP_INFLATION_RADIUS_MM)
          set_bit(inflated, (int16_t)(column + dx), (int16_t)(row + dy));
      }
  }
  built_revision = revision;
  grid_built = 1U;
  return 1U;
}

MapCellState MappingGrid_GetCell(int16_t column, int16_t row)
{
  uint32_t index;
  if (!grid_contains(column, row)) return MAP_CELL_OUTSIDE;
  index = cell_index(column, row);
  if (get_bit(occupied, index)) return MAP_CELL_OCCUPIED;
  if (get_bit(inflated, index)) return MAP_CELL_INFLATED;
  return MAP_CELL_UNKNOWN;
}

uint8_t MappingGrid_IsObservedRay(int16_t column, int16_t row)
{
  uint32_t index;
  if (!grid_contains(column, row)) return 0U;
  index = cell_index(column, row);
  return !get_bit(occupied, index) && get_bit(observed_ray, index);
}

uint8_t MappingGrid_GetDisplayByte(uint32_t byte_index, uint8_t show_inflation)
{
  uint8_t value;
  if (byte_index >= GRID_BITMAP_BYTES) return 0U;
  value = show_inflation ? (uint8_t)(occupied[byte_index] | inflated[byte_index]) :
                          (uint8_t)(observed_ray[byte_index] & (uint8_t)~occupied[byte_index]);
  if ((MAP_GRID_WIDTH * MAP_GRID_HEIGHT) % 8U != 0U && byte_index == GRID_BITMAP_BYTES - 1U)
    value &= (uint8_t)((1U << ((MAP_GRID_WIDTH * MAP_GRID_HEIGHT) % 8U)) - 1U);
  return value;
}
