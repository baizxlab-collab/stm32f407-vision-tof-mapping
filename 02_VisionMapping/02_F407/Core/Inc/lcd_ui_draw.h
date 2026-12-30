#ifndef LCD_UI_DRAW_H
#define LCD_UI_DRAW_H
#include <stdint.h>
#define UI_BG 0x0863U
#define UI_PANEL 0x1927U
#define UI_TEXT 0xFFFFU
#define UI_MUTED 0xAD55U
#define UI_ACCENT 0x05DFU
#define UI_GREEN 0x366DU
#define UI_WARN 0xFD20U
void UI_Begin(void);
void UI_End(void);
void UI_Fill(int x,int y,int w,int h,uint16_t color);
void UI_Point(int x,int y,uint16_t color);
void UI_Line(int x,int y,int x2,int y2,uint16_t color);
void UI_Text(int x,int y,const char *text,uint8_t size,uint16_t color,uint16_t bg);
void UI_Icon(int x,int y,uint8_t icon,uint16_t color);
#endif
