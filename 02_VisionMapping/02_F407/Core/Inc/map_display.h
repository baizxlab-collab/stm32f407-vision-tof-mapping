#ifndef MAP_DISPLAY_H
#define MAP_DISPLAY_H

#include "main.h"

HAL_StatusTypeDef MapDisplay_Init(void);
typedef enum
{
    MAP_VIEW_AUTO,
    MAP_VIEW_RAW,
    MAP_VIEW_INFLATED,
    MAP_VIEW_SUMMARY
} MapDisplayView;
void MapDisplay_SetView(MapDisplayView view);
void MapDisplay_Process(void);
/* 已退出扫描后只查看RAM中的地图，不驱动电机、不启动测距。 */
void MapDisplay_ProcessSaved(void);
void MapDisplay_ShowError(const char *message);

#endif
