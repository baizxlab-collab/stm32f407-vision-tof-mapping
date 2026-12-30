#ifndef APP_MENU_H
#define APP_MENU_H
#include "app_keys.h"
typedef enum
{
    APP_PAGE_HOME,
    APP_PAGE_TRACK,
    APP_PAGE_SCAN,
    APP_PAGE_MAP,
    APP_PAGE_STATUS,
    APP_PAGE_SETTINGS,
    APP_PAGE_MAP_HUB,
    APP_PAGE_CALIBRATE,
    APP_PAGE_CONFIRM,
    APP_PAGE_RACING,
    APP_PAGE_REMOTE,
    APP_PAGE_DRIVE,
    APP_PAGE_GIMBAL,
    APP_PAGE_BLUETOOTH
} AppMenuPage;
void AppMenu_Init(void);
void AppMenu_HandleKey(AppKeyEvent event);
/* 触摸事件/页面绘制由主循环调度，不依赖OLED存在。 */
void AppMenu_Process(void);
void AppMenu_InputProcess(void);
/* 游戏物理先于辅助I2C/绘屏推进，避免SPI辅助任务门控拖慢换道。 */
void AppMenu_FastProcess(void);
AppMenuPage AppMenu_GetPage(void);
/* 蓝牙请求成功后同步现有页面：0主页，1手动状态，2扫描页。 */
void AppMenu_OnRemoteControl(uint8_t mode_page);
#endif
