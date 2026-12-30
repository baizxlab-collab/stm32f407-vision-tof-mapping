#ifndef MAPPING_CONFIG_H
#define MAPPING_CONFIG_H

/* 云台扫描配置：上电前把水平轴机械方向对准地图前方（+Y）。 */
/* 1=水平轴自动扫描；0=不发送电机命令，固定0°验证OLED测距。 */
#define ACTIVE_SCAN_MAPPING_ENABLE   1U
#define PAN_SCAN_MIN_DEG (-180)
#define PAN_SCAN_MAX_DEG 180
#define PAN_SCAN_STEP_DEG 5 /* 快速概览，改2提高密度但更慢 */
#define PAN_SCAN_SINGLE_PASS 1U /* 1=扫描一次后停止保图，0=连续往返 */
#define PAN_SCAN_SPEED_RPM           12U
#define PAN_SCAN_ACCELERATION        30U
#define PAN_MOTOR_ADDRESS             1U
/* Emm 协议方向位：0=CW；现有水平跟踪代码把 CW 定义为向右。反向时改成 1。 */
#define PAN_RIGHT_DIRECTION           0U
/* 驱动器当前细分每圈脉冲数；此处按 1.8°电机、16 细分的 3200 脉冲配置。 */
#define PAN_PULSES_PER_REV          3200U
#define PAN_GEAR_RATIO_NUM             1U
#define PAN_GEAR_RATIO_DEN             1U
#define PAN_MOVE_SETTLE_MARGIN_MS 60U
#define PAN_MOVE_TIMEOUT_MARGIN_MS  1500U
#define PAN_STATUS_POLL_MS            40U
#define PAN_QUERY_RETRY_MS           200U /* 丢失单次查询反馈时仅重发查询，不重发运动 */
#define PAN_QUERY_MAX_RETRIES          3U
#define PAN_POSITION_TOLERANCE_CDEG   150U /* 到位角误差最多1.5°，超出则停止扫描。 */
#define PAN_UART_TIMEOUT_MS           20U
#define PAN_BOOT_GUARD_MS             500U

#if PAN_SCAN_STEP_DEG <= 0 || PAN_SCAN_MAX_DEG <= PAN_SCAN_MIN_DEG
#error Invalid_scan_range_or_step
#endif
#if PAN_SCAN_MIN_DEG < -180 || PAN_SCAN_MAX_DEG > 180
#error Scan_range_exceeds_supported_local_angle_range
#endif
#if ((PAN_SCAN_MAX_DEG - PAN_SCAN_MIN_DEG) % PAN_SCAN_STEP_DEG) != 0
#error Scan_range_must_be_divisible_by_step
#endif
#if PAN_GEAR_RATIO_NUM == 0 || PAN_GEAR_RATIO_DEN == 0 || PAN_PULSES_PER_REV == 0
#error Invalid_pan_transmission_settings
#endif

/* 零角度时，传感器相对水平旋转轴的偏移(mm)：+X向右、+Y向前。
 * 偏移随云台旋转；安装后按实际尺寸填写，近轴安装可先设零。 */
#define MAP_SENSOR_OFFSET_X_MM          20
#define MAP_SENSOR_OFFSET_Y_MM          15
#define MAP_MIN_VALID_RANGE_MM          50U
#define MAP_MAX_VALID_RANGE_MM        4000U
/* 用户实测读数约偏大2cm：校正距离=驱动读数+此值(mm)。
 * 用有符号负数；设为0取消修正。需在多个距离处复核固定偏差。 */
#define TOF_DISTANCE_CORRECTION_MM    (-20)
#define MAP_DISPLAY_PERIOD_MS          200U

/* 障碍物膨胀：物理栅格与OLED像素分开，0=显示原始占据栅格。
 * 测试25mm/格，圆形核半径仍为200mm（8格）；不是测距修正。 */
#define MAP_INFLATION_ENABLE              1U
#define MAP_INFLATION_RADIUS_MM          200
#define MAP_GRID_CELL_MM                  25
#define MAP_GRID_WIDTH                   340
#define MAP_GRID_HEIGHT                  340
#define MAP_GRID_MIN_X_MM              (-4250)
#define MAP_GRID_MIN_Y_MM (-4250)
/* 射线到障碍前的保留距离单独配置，细化栅格时仍保留原100mm余量。 */
#define MAP_RAY_END_CLEARANCE_MM          100

#if MAP_GRID_CELL_MM <= 0 || MAP_GRID_WIDTH <= 0 || MAP_GRID_HEIGHT <= 0
#error Invalid_map_grid_dimensions
#endif
#if MAP_GRID_WIDTH > 1024 || MAP_GRID_HEIGHT > 1024 || \
    (((MAP_GRID_WIDTH * MAP_GRID_HEIGHT + 7U) / 8U) * 3U) > 49152U
#error Map_grid_exceeds_configured_memory_limit
#endif
#if MAP_RAY_END_CLEARANCE_MM < MAP_GRID_CELL_MM
#error Ray_clearance_must_cover_at_least_one_cell
#endif
#if MAP_INFLATION_RADIUS_MM < 0 || (MAP_INFLATION_RADIUS_MM / MAP_GRID_CELL_MM) > 16
#error Inflation_kernel_exceeds_configured_work_limit
#endif

/* 128×64 OLED：顶部16像素为状态，全周地图原点移到中部，前方朝上。 */
#define MAP_DISPLAY_CENTER_X            64
#define MAP_DISPLAY_ORIGIN_Y 40
#define MAP_DISPLAY_PIXELS_PER_METER 5
/* 根据本轮障碍范围自动缩放：近处展开，远处自动缩小；一轮内只缩小不跳动。 */
#define MAP_DISPLAY_AUTO_SCALE 1U
#define MAP_DISPLAY_MAX_PIXELS_PER_METER 80
#define MAP_DISPLAY_RESULT_PAGE_MS 4000U /* 完成后原始图/膨胀图各保留4秒 */
/* 仅用于显示的轮廓提示：相邻有效角度且距离变化不突变才画虚线。
 * 不跨无效采样，不写入真实占据栅格，不凭连线把空档判成墙。 */
#define MAP_CONTOUR_MAX_GAP_MM 400
#define MAP_CONTOUR_MAX_RANGE_CHANGE_MM 200
#if MAP_DISPLAY_PIXELS_PER_METER <= 0 || MAP_DISPLAY_MAX_PIXELS_PER_METER < MAP_DISPLAY_PIXELS_PER_METER
#error Invalid_map_display_scale
#endif
#if MAP_DISPLAY_RESULT_PAGE_MS == 0
#error Invalid_map_result_page_period
#endif

/* 菜单：KEY0=PE4上一项，KEY1=PE3下一项，KEY2=PE2确认/长按返回。 */
#define MAP_SCAN_HORIZONTAL_SERVO_DEG 45U /* 机械水平角需现场校准，非保证45°就是水平 */
#define MAP_MODE_STOP_SETTLE_MS      160U
#define MAP_KEY_DEBOUNCE_MS           25U
#define APP_KEY_BACK_HOLD_MS         800U
#define APP_MENU_REFRESH_MS          250U
#endif
