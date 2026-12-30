#ifndef OLED_HAL_H
#define OLED_HAL_H

#include "main.h"

#define OLED_WIDTH  128U
#define OLED_HEIGHT  64U

HAL_StatusTypeDef OLED_Init(void);
void OLED_Clear(void);
void OLED_ShowChar(uint8_t line, uint8_t column, char value);
void OLED_ShowString(uint8_t line, uint8_t column, const char *text);
/* 像素坐标的8x8小字，用于地图顶部两行统计，不改变旧跟踪页字体。 */
void OLED_ShowSmallString(uint8_t x, uint8_t y, const char *text);
void OLED_DrawPoint(int16_t x, int16_t y);
void OLED_DrawLine(int16_t x0, int16_t y0, int16_t x1, int16_t y1);
HAL_StatusTypeDef OLED_Update(void);
void OLED_UpdateStart(void);
void OLED_UpdateProcess(void);
uint8_t OLED_UpdateBusy(void);
uint8_t OLED_UpdateErrors(void);

#endif
