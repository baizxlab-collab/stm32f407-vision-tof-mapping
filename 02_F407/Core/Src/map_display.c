#include "map_display.h"
#include "mapping.h"
#include "mapping_grid.h"
#include "mapping_config.h"
#include "oled_hal.h"
#include "scan.h"
#include <stdio.h>
#include <stdlib.h>

static uint32_t last_refresh_tick, shown_revision, done_tick;
static uint8_t summary_ready, was_complete;
static uint16_t display_scale, min_range, max_range, valid_count;
static MapDisplayView selected_view;

/* 显示缩放不会修改毫米点表、物理栅格及200mm膨胀半径。 */
static int32_t scaled_floor(int32_t mm)
{
    int32_t scaled = mm * display_scale;
    return scaled >= 0 ? scaled / 1000 : -((-scaled + 999) / 1000);
}
static int16_t world_x_to_pixel(int32_t mm)
{
    return (int16_t)(MAP_DISPLAY_CENTER_X + scaled_floor(mm));
}
static int16_t world_y_to_pixel(int32_t mm)
{
    return (int16_t)(MAP_DISPLAY_ORIGIN_Y - scaled_floor(mm));
}
static void draw_map_point(int16_t x, int16_t y)
{
    if (x >= 0 && x < (int16_t)OLED_WIDTH && y >= 16 && y < (int16_t)OLED_HEIGHT)
        OLED_DrawPoint(x, y);
}

static void update_summary(void)
{
    uint32_t revision = Mapping_GetRevision();
    uint16_t i;
    int32_t max_x = 1, max_y = 1, candidate;
    int32_t room_x = MAP_DISPLAY_CENTER_X < (int16_t)OLED_WIDTH - 1 - MAP_DISPLAY_CENTER_X
                         ? MAP_DISPLAY_CENTER_X
                         : (int16_t)OLED_WIDTH - 1 - MAP_DISPLAY_CENTER_X;
    int32_t room_y = MAP_DISPLAY_ORIGIN_Y - 16 < (int16_t)OLED_HEIGHT - 1 - MAP_DISPLAY_ORIGIN_Y
                         ? MAP_DISPLAY_ORIGIN_Y - 16
                         : (int16_t)OLED_HEIGHT - 1 - MAP_DISPLAY_ORIGIN_Y;
    MapPoint point;
    if (summary_ready && revision == shown_revision) return;
    valid_count = 0U;
    min_range = 0U;
    max_range = 0U;
    for (i = 0U; i < Mapping_GetPointCount(); i++)
    {
        int32_t extent;
        if (!Mapping_GetPoint(i, &point)) continue;
        if (valid_count == 0U || point.range_mm < min_range) min_range = point.range_mm;
        if (point.range_mm > max_range) max_range = point.range_mm;
        valid_count++;
        /* 两张图比例相同，预留膨胀半径、一格量化和两像素余量。 */
        extent = abs(point.x_mm) + MAP_GRID_CELL_MM +
                 (MAP_INFLATION_ENABLE ? MAP_INFLATION_RADIUS_MM : 0);
        if (extent > max_x) max_x = extent;
        extent = abs(point.y_mm) + MAP_GRID_CELL_MM +
                 (MAP_INFLATION_ENABLE ? MAP_INFLATION_RADIUS_MM : 0);
        if (extent > max_y) max_y = extent;
    }
    candidate = (room_x - 2) * 1000 / max_x;
    if ((room_y - 2) * 1000 / max_y < candidate) candidate = (room_y - 2) * 1000 / max_y;
    if (candidate > MAP_DISPLAY_MAX_PIXELS_PER_METER) candidate = MAP_DISPLAY_MAX_PIXELS_PER_METER;
    if (candidate < MAP_DISPLAY_PIXELS_PER_METER) candidate = MAP_DISPLAY_PIXELS_PER_METER;
    if (!MAP_DISPLAY_AUTO_SCALE)
        display_scale = MAP_DISPLAY_PIXELS_PER_METER;
    else if (!summary_ready || valid_count == 0U)
        display_scale = (uint16_t)candidate;
    else if (candidate < display_scale)
        display_scale = (uint16_t)candidate;
    /* 一轮内仅扩大视野；KEY2清图后恢复近景，扫描结束后保持比例。 */
    shown_revision = revision;
    summary_ready = 1U;
}

static void draw_grid(uint8_t show_inflation)
{
    int16_t column, row;
    for (row = 0; row < MAP_GRID_HEIGHT; row++)
        for (column = 0; column < MAP_GRID_WIDTH; column++)
        {
            uint32_t index = (uint32_t)row * MAP_GRID_WIDTH + (uint16_t)column;
            MapCellState state;
            uint8_t ray;
            int32_t x_mm, y_mm;
            int16_t left, right, top, bottom, x, y;
            /* 25mm版格数增至16倍；每次跳过8个空格，减少OLED投影开销。 */
            if ((index & 7U) == 0U && column + 7 < MAP_GRID_WIDTH &&
                MappingGrid_GetDisplayByte(index >> 3, show_inflation) == 0U)
            {
                column = (int16_t)(column + 7);
                continue;
            }
            state = MappingGrid_GetCell(column, row);
            ray = MappingGrid_IsObservedRay(column, row);
            if (!(show_inflation && state == MAP_CELL_OCCUPIED) &&
                !(show_inflation && state == MAP_CELL_INFLATED) && !(!show_inflation && ray))
                continue;
            x_mm = MAP_GRID_MIN_X_MM + (int32_t)column * MAP_GRID_CELL_MM;
            y_mm = MAP_GRID_MIN_Y_MM + (int32_t)row * MAP_GRID_CELL_MM;
            left = world_x_to_pixel(x_mm);
            right = (int16_t)(world_x_to_pixel(x_mm + MAP_GRID_CELL_MM) - 1);
            top = (int16_t)(world_y_to_pixel(y_mm + MAP_GRID_CELL_MM) + 1);
            bottom = world_y_to_pixel(y_mm);
            if (right < left) left = right = world_x_to_pixel(x_mm + MAP_GRID_CELL_MM / 2);
            if (bottom < top) top = bottom = world_y_to_pixel(y_mm + MAP_GRID_CELL_MM / 2);
            if (left < 0) left = 0;
            if (right >= (int16_t)OLED_WIDTH) right = OLED_WIDTH - 1;
            if (top < 16) top = 16;
            if (bottom >= (int16_t)OLED_HEIGHT) bottom = OLED_HEIGHT - 1;
            for (y = top; y <= bottom; y++)
                for (x = left; x <= right; x++)
                    if ((show_inflation && state == MAP_CELL_OCCUPIED) ||
                        (show_inflation && state == MAP_CELL_INFLATED && ((x + y) & 1) == 0) ||
                        (!show_inflation && ray && (x & 3) == 0 && (y & 3) == 0))
                        draw_map_point(x, y);
        }
}

/* 只用于显示的虚线，不能作为膨胀或导航的障碍输入。 */
static void draw_contour_segment(const MapPoint *a, const MapPoint *b)
{
    int32_t wx = (int32_t)a->x_mm - b->x_mm, wy = (int32_t)a->y_mm - b->y_mm;
    int16_t x, y, end_x, end_y, dx, dy, sx, sy, error, twice;
    unsigned int dash = 0U;
    if (abs((int)a->range_mm - b->range_mm) > MAP_CONTOUR_MAX_RANGE_CHANGE_MM ||
        wx * wx + wy * wy > (int32_t)MAP_CONTOUR_MAX_GAP_MM * MAP_CONTOUR_MAX_GAP_MM)
        return;
    x = world_x_to_pixel(a->x_mm);
    y = world_y_to_pixel(a->y_mm);
    end_x = world_x_to_pixel(b->x_mm);
    end_y = world_y_to_pixel(b->y_mm);
    dx = (int16_t)abs(end_x - x);
    dy = (int16_t)-abs(end_y - y);
    sx = x < end_x ? 1 : -1;
    sy = y < end_y ? 1 : -1;
    error = (int16_t)(dx + dy);
    for (;;)
    {
        if ((dash++ & 1U) == 0U) draw_map_point(x, y);
        if (x == end_x && y == end_y) break;
        twice = (int16_t)(2 * error);
        if (twice >= dy)
        {
            error = (int16_t)(error + dy);
            x = (int16_t)(x + sx);
        }
        if (twice <= dx)
        {
            error = (int16_t)(error + dx);
            y = (int16_t)(y + sy);
        }
    }
}
static void draw_raw_contour(void)
{
    uint16_t i;
    uint8_t previous_valid = 0U;
    MapPoint previous, point;
    for (i = 0U; i < Mapping_GetPointCount(); i++)
    {
        int16_t x, y;
        if (!Mapping_GetPoint(i, &point))
        {
            previous_valid = 0U;
            continue;
        }
        if (previous_valid) draw_contour_segment(&previous, &point);
        x = world_x_to_pixel(point.x_mm);
        y = world_y_to_pixel(point.y_mm);
        /* 实测端点2x2亮点，轮廓提示1像素虚线，膨胀区域采用网点。 */
        draw_map_point(x, y);
        draw_map_point((int16_t)(x + 1), y);
        draw_map_point(x, (int16_t)(y + 1));
        draw_map_point((int16_t)(x + 1), (int16_t)(y + 1));
        previous = point;
        previous_valid = 1U;
    }
}

HAL_StatusTypeDef MapDisplay_Init(void)
{
    HAL_StatusTypeDef status = OLED_Init();
    if (status == HAL_OK)
    {
        OLED_Clear();
        OLED_ShowString(1U, 1U, "MAP START");
        (void)OLED_Update();
    }
    last_refresh_tick = HAL_GetTick();
    summary_ready = was_complete = 0U;
    display_scale = MAP_DISPLAY_MAX_PIXELS_PER_METER;
    selected_view = MAP_VIEW_AUTO;
    return status;
}
void MapDisplay_SetView(MapDisplayView view)
{
    if (view > MAP_VIEW_SUMMARY) return;
    selected_view = view;
    last_refresh_tick = HAL_GetTick() - MAP_DISPLAY_PERIOD_MS;
}
void MapDisplay_ShowError(const char *message)
{
    OLED_Clear();
    OLED_ShowString(1U, 1U, "MAP ERROR");
    if (message != NULL) OLED_ShowString(2U, 1U, message);
    (void)OLED_Update();
}
static void draw_view(uint8_t saved)
{
    uint32_t now = HAL_GetTick();
    uint16_t range_mm;
    int16_t angle_cdeg;
    uint8_t range_valid, complete, page = 0U, show_inflation;
    unsigned int shown_scale, shown_count, shown_total;
    char text[17];
    if (OLED_UpdateBusy() || now - last_refresh_tick < MAP_DISPLAY_PERIOD_MS) return;
    last_refresh_tick = now;
    OLED_Clear();
    if (!saved && PanScan_HasError())
    {
        ScanDiagnostics info;
        PanScan_GetDiagnostics(&info);
        (void)snprintf(text, sizeof(text), "SCAN ERR E%02u", (unsigned int)info.error);
        OLED_ShowString(1U, 1U, text);
        (void)snprintf(text, sizeof(text), "T%+6d cdeg", (int)info.target_cdeg);
        OLED_ShowString(2U, 1U, text);
        (void)snprintf(text, sizeof(text), "M%+6d cdeg", (int)info.measured_cdeg);
        OLED_ShowString(3U, 1U, text);
        (void)snprintf(text, sizeof(text), "S%02X K2:RETRY", (unsigned int)info.motor_status);
        OLED_ShowString(4U, 1U, text);
        OLED_UpdateStart();
        return;
    }
    update_summary();
    (void)MappingGrid_Refresh();
    shown_scale = display_scale > 999U ? 999U : display_scale;
    shown_count = valid_count > 999U ? 999U : valid_count;
    shown_total = Mapping_GetPointCount();
    if (shown_total > 999U) shown_total = 999U;
    complete = PanScan_IsComplete();
    if (complete && !was_complete) done_tick = now;
    was_complete = complete;
    if (complete) page = (uint8_t)(((now - done_tick) / MAP_DISPLAY_RESULT_PAGE_MS) % 3U);
    if (selected_view != MAP_VIEW_AUTO) page = (uint8_t)(selected_view - 1U);
    show_inflation = (page == 1U && MAP_INFLATION_ENABLE) ? 1U : 0U;
    if (selected_view == MAP_VIEW_SUMMARY)
    {
        OLED_ShowSmallString(0U, 0U, "MAP SUMMARY");
        (void)snprintf(text, sizeof(text), "PTS %u/%u", shown_count, shown_total);
        OLED_ShowSmallString(0U, 10U, text);
        (void)snprintf(text, sizeof(text), "R %u-%u mm", (unsigned int)min_range,
                       (unsigned int)max_range);
        OLED_ShowSmallString(0U, 20U, text);
        (void)snprintf(text, sizeof(text), "TIME %lus",
                       (unsigned long)(PanScan_GetElapsedMs() / 1000U));
        OLED_ShowSmallString(0U, 30U, text);
        (void)snprintf(text, sizeof(text), "I%u C%u mm", (unsigned int)MAP_INFLATION_RADIUS_MM,
                       (unsigned int)MAP_GRID_CELL_MM);
        OLED_ShowSmallString(0U, 40U, text);
        OLED_ShowSmallString(0U, 56U, saved ? "K0/1 K2:BACK" : "K0/1 K2:RESCAN");
        OLED_UpdateStart();
        return;
    }
    if (saved)
        (void)snprintf(text, sizeof(text), "SAVED %u/%u", shown_count, shown_total);
    else if (complete)
    {
        unsigned int seconds = PanScan_GetElapsedMs() / 1000U;
        unsigned int count = valid_count > 999U ? 999U : valid_count;
        unsigned int total = Mapping_GetPointCount();
        if (total > 999U) total = 999U;
        if (seconds > 9999U) seconds = 9999U;
        if (count <= 99U && total <= 99U)
            (void)snprintf(text, sizeof(text), "DONE%u/%u %us", count, total, seconds);
        else /* 改2度步长时有181槽，用D缩写避免超过16字符。 */
            (void)snprintf(text, sizeof(text), "D%u/%u %us", count, total, seconds);
    }
    else if (PanScan_GetLatest(&angle_cdeg, &range_mm, &range_valid) && range_valid)
        (void)snprintf(text, sizeof(text), "A%+4d R%4umm", (int)(angle_cdeg / 100),
                       (unsigned int)range_mm);
    else
        (void)snprintf(text, sizeof(text), "WAIT RANGE");
    OLED_ShowSmallString(0U, 0U, text);
    if (complete && page == 2U)
        (void)snprintf(text, sizeof(text), "R%u-%umm", (unsigned int)min_range,
                       (unsigned int)max_range);
    else if (show_inflation)
        (void)snprintf(text, sizeof(text), "I%umm S%upx/m", (unsigned int)MAP_INFLATION_RADIUS_MM,
                       shown_scale);
    else
        (void)snprintf(text, sizeof(text), "RAW S%upx/m", shown_scale);
    OLED_ShowSmallString(0U, 8U, text);
    /* 完成后仅切换视图，原始点与膨胀结果仍保留在内存里。 */
    draw_grid(show_inflation);
    draw_raw_contour();
    OLED_DrawLine(MAP_DISPLAY_CENTER_X, MAP_DISPLAY_ORIGIN_Y - 5, MAP_DISPLAY_CENTER_X - 3,
                  MAP_DISPLAY_ORIGIN_Y);
    OLED_DrawLine(MAP_DISPLAY_CENTER_X, MAP_DISPLAY_ORIGIN_Y - 5, MAP_DISPLAY_CENTER_X + 3,
                  MAP_DISPLAY_ORIGIN_Y);
    OLED_DrawLine(MAP_DISPLAY_CENTER_X - 3, MAP_DISPLAY_ORIGIN_Y, MAP_DISPLAY_CENTER_X + 3,
                  MAP_DISPLAY_ORIGIN_Y);
    OLED_UpdateStart();
}

void MapDisplay_Process(void) { draw_view(0U); }
void MapDisplay_ProcessSaved(void) { draw_view(1U); }
