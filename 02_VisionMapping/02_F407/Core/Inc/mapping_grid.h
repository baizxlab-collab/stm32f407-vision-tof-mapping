#ifndef MAPPING_GRID_H
#define MAPPING_GRID_H

#include "mapping_config.h"
#include <stdint.h>

/* UNKNOWN只表示没有障碍端点证据，不能当作可通行区域。
 * INFLATED是人为扩大的区域；OCCUPIED保留测量端点，不被膨胀覆盖。 */
typedef enum {
  MAP_CELL_UNKNOWN = 0,
  MAP_CELL_OCCUPIED = 1,
  MAP_CELL_INFLATED = 2,
  MAP_CELL_OUTSIDE = 3
} MapCellState;

/* 点表版本变化时重建占据/膨胀/测量射线三个独立位图。 */
uint8_t MappingGrid_Refresh(void);
uint8_t MappingGrid_WorldToCell(int32_t x_mm, int32_t y_mm,
                                int16_t *column, int16_t *row);
MapCellState MappingGrid_GetCell(int16_t column, int16_t row);
/* 仅表示本轮有效测距射线经过的格，不代表两条射线之间也是自由空间。
 * 占据端点优先，膨胀区不算可通行；导航前仍需验证测量不确定性。 */
uint8_t MappingGrid_IsObservedRay(int16_t column, int16_t row);
/* 显示层按位图字节跳过空区；返回8格的绘制掩码，末字节多余位屏蔽。 */
uint8_t MappingGrid_GetDisplayByte(uint32_t byte_index, uint8_t show_inflation);

#endif
