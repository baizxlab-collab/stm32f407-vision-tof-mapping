#include "openmv_video.h"
#include "bluetooth.h"

#include "main.h"
#include "usart.h"
#include "motor_track.h"
#include "pitch_track.h"
#include "servo.h"
#include "lcd_ui_draw.h"
#include "./BSP/LCD/lcd.h"
#include "./SYSTEM/delay/delay.h"

#include <stdio.h>
#include <string.h>

/*
 * 稳定版视频链路（对应 OpenMV green_live_distant_30fps_v9.py）：
 * OpenMV SPI2 主机：P0 MOSI→PA7，P2 SCK→PA5，P3 CS→PA4，双方共地。
 * STM32 SPI1 从机接收，DMA2_Stream0 把每帧写入 video_buffer。
 * 头部 12 字节："MV02" + 宽/高/目标x/目标y（均为小端 uint16_t）。
 * 后面紧跟 160×120×2 字节 RGB565 像素；总计 38412 字节。
 * 当前 OpenMV 脚本的图像和坐标都走 SPI；USART2 独占交给 HC-05，不再接收旧坐标协议。
 */
/* SPI frame: "MV02", width/height/cx/cy LE16, then RGB565 pixels LE16. */
#define VIDEO_WIDTH         160U
#define VIDEO_HEIGHT        120U//定义分辨率
#define VIDEO_HEADER_SIZE   12U
#define VIDEO_FRAME_SIZE    (VIDEO_HEADER_SIZE + VIDEO_WIDTH * VIDEO_HEIGHT * 2U)
#define SPI_RECEIVE_TIMEOUT_MS 1500U
#define VIDEO_LOST_TIMEOUT_MS  5000U
#define COORD_STALE_TIMEOUT_MS 5000U
#define NO_TARGET_X         567U
#define NO_TARGET_Y         789U

/* SPI/DMA 句柄、整帧缓冲区，以及由中断写入的完成/错误标志。 */
static SPI_HandleTypeDef hspi1;
static DMA_HandleTypeDef hdma_spi1_rx;
static uint8_t video_buffer[VIDEO_FRAME_SIZE];
static volatile uint8_t video_ready;
static volatile uint8_t video_error;
/* 记录接收进度，用于判断“传输开始后停住”和超时，而不是等待拍照时误报。 */
static uint32_t rx_last_progress_tick;
static uint32_t rx_last_remaining;
static uint8_t rx_active;
static uint32_t last_video_tick;
static uint32_t video_count;
static uint32_t fps_window_tick;
static uint16_t fps_window_frames;
static uint8_t fps_window_started;
static uint8_t lcd_fps;
static uint8_t lcd_draw_ms;
static uint8_t rearm_pending;
static uint32_t rearm_retry_tick;
static uint8_t rearm_retry_wait;
static uint8_t draw_active;
static uint16_t draw_row;
static uint32_t draw_elapsed;
static volatile uint32_t spi_complete_count;
static volatile uint32_t spi_error_count;
static uint32_t spi_timeout_count;
static uint32_t bad_header_count;
static volatile uint32_t max_spi_bytes;
static volatile uint32_t last_spi_error_code;
static uint8_t last_header[4];

/* 有效 SPI 帧提供目标坐标；不再启动摄像头 UART 接收。 */
static volatile uint32_t coord_frame_count;
static volatile uint16_t target_x = NO_TARGET_X;
static volatile uint16_t target_y = NO_TARGET_Y;
static volatile uint32_t last_coord_tick;
/* Motor tracking reads only coordinates carried by valid SPI video frames. */
static uint16_t spi_target_x = NO_TARGET_X;
static uint16_t spi_target_y = NO_TARGET_Y;
static uint32_t spi_target_tick;

static void startup_failure(const char *message)
{
  /* 初始化失败时在 LCD 显示错误，并停入统一错误处理函数。 */
  UI_Begin();UI_Text(12,208,message,16,UI_WARN,UI_BG);UI_End();
  Error_Handler();
}

static void spi_arm_next_frame(void)
{
  /* DMA_NORMAL 模式每帧只能接收一次，因此必须为下一帧重新启动 DMA。 */
  video_ready = 0U;
  video_error = 0U;
  if (HAL_SPI_Receive_DMA(&hspi1, video_buffer, VIDEO_FRAME_SIZE) != HAL_OK)
  {
    /* 运行时BUSY/错误只重试，不能把整个菜单锁进Error_Handler。 */
    spi_error_count++;
    (void)HAL_SPI_Abort(&hspi1);
    rearm_pending=1U;rearm_retry_wait=1U;rearm_retry_tick=HAL_GetTick()+10U;
    return;
  }
  rx_last_progress_tick = HAL_GetTick();
  rearm_retry_wait=0U;
  rx_last_remaining = VIDEO_FRAME_SIZE;
  rx_active = 0U;
}

/* 菜单拥有LCD，接收与跟踪不依赖是否显示直播。 */
static uint8_t display_enabled;
void OpenMV_Video_SetDisplayEnabled(uint8_t enabled)
{
 if(display_enabled!=enabled){fps_window_started=0U;fps_window_frames=0U;lcd_fps=0U;}
 display_enabled=enabled;
 if(!enabled&&draw_active){draw_active=0U;rearm_pending=1U;}
}
/* 每次最多绘8行，单帧缓存绘完才重新接收；主循环可在行块之间处理按键、急停。 */
static void draw_video_frame(void)
{
 uint16_t row,col,left,top,end,pixel;const uint8_t *src;
 uint32_t start=HAL_GetTick(),elapsed;
 if(!display_enabled||lcddev.width<320U||lcddev.height<240U){draw_active=0U;return;}
 left=(lcddev.width-320U)/2U+48U;top=(lcddev.height-240U)/2U+32U;
 end=draw_row+8U;if(end>168U)end=168U;
 /* 使用与文字相同的保守FSMC时序，每块独立设置窗口。 */
 UI_Begin();lcd_set_window(left,top+draw_row,224U,end-draw_row);lcd_write_ram_prepare();
 for(row=draw_row;row<end;row++)
 {
  src=&video_buffer[VIDEO_HEADER_SIZE+(uint32_t)(row*VIDEO_HEIGHT/168U)*VIDEO_WIDTH*2U];
  for(col=0;col<224U;col++){uint16_t offset=(uint16_t)(col*VIDEO_WIDTH/224U)*2U;pixel=(uint16_t)src[offset]|((uint16_t)src[offset+1U]<<8);LCD->LCD_RAM=pixel;}
 }
 UI_End();draw_elapsed+=HAL_GetTick()-start;draw_row=end;
 if(draw_row<168U)return;
 draw_active=0U;lcd_draw_ms=(uint8_t)(draw_elapsed>99U?99U:draw_elapsed);
 if(!fps_window_started){fps_window_started=1U;fps_window_tick=start;fps_window_frames=0U;}
 fps_window_frames++;elapsed=start-fps_window_tick;
 if(elapsed>=1000U){uint32_t fps=((uint32_t)fps_window_frames*1000U+elapsed/2U)/elapsed;lcd_fps=(uint8_t)(fps>99U?99U:fps);fps_window_tick=start;fps_window_frames=0U;}
}

void HAL_SPI_MspInit(SPI_HandleTypeDef *hspi)
{
  /* HAL_SPI_Init 会调用这里来配置 SPI1 引脚、DMA 和中断。 */
  GPIO_InitTypeDef gpio = {0};

  if (hspi->Instance != SPI1)
  {
    return;
  }
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_SPI1_CLK_ENABLE();
  __HAL_RCC_DMA2_CLK_ENABLE();

  /* MISO/PA6 is unused: this is a one-way image stream. */
  gpio.Pin = GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_7;
  gpio.Mode = GPIO_MODE_AF_PP;
  gpio.Pull = GPIO_PULLDOWN;
  gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  gpio.Alternate = GPIO_AF5_SPI1;
  HAL_GPIO_Init(GPIOA, &gpio);

  hdma_spi1_rx.Instance = DMA2_Stream0;
  /* 外设到内存、每次 1 字节、内存地址递增、普通模式接收一整帧。 */
  hdma_spi1_rx.Init.Channel = DMA_CHANNEL_3;
  hdma_spi1_rx.Init.Direction = DMA_PERIPH_TO_MEMORY;
  hdma_spi1_rx.Init.PeriphInc = DMA_PINC_DISABLE;
  hdma_spi1_rx.Init.MemInc = DMA_MINC_ENABLE;
  hdma_spi1_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
  hdma_spi1_rx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
  hdma_spi1_rx.Init.Mode = DMA_NORMAL;
  hdma_spi1_rx.Init.Priority = DMA_PRIORITY_VERY_HIGH;
  hdma_spi1_rx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
  if (HAL_DMA_Init(&hdma_spi1_rx) != HAL_OK)
  {
    startup_failure(/* 视频接收初始化失败 */"\xE8\xA7\x86\xE9\xA2\x91\xE6\x8E\xA5\xE6\x94\xB6\xE5\x88\x9D\xE5\xA7\x8B\xE5\x8C\x96\xE5\xA4\xB1\xE8\xB4\xA5");
  }
  __HAL_LINKDMA(hspi, hdmarx, hdma_spi1_rx);

  HAL_NVIC_SetPriority(DMA2_Stream0_IRQn, 1U, 0U);
  HAL_NVIC_EnableIRQ(DMA2_Stream0_IRQn);
  HAL_NVIC_SetPriority(SPI1_IRQn, 1U, 1U);
  HAL_NVIC_EnableIRQ(SPI1_IRQn);
}

void OpenMV_Video_Init(void)
{
  /* PA9 is now USART1_TX; the stable OpenMV script uses no P9 handshake. */

  delay_init((uint16_t)(HAL_RCC_GetHCLKFreq() / 1000000U));
  lcd_init();
  lcd_display_dir(1U);
  lcd_clear(WHITE);
  fps_window_started = 0U; display_enabled = 0U;
  UI_Begin();UI_Fill(0,0,320,240,UI_BG);
  UI_Text(12,8,/* 正在启动触摸界面 */"\xE6\xAD\xA3\xE5\x9C\xA8\xE5\x90\xAF\xE5\x8A\xA8\xE8\xA7\xA6\xE6\x91\xB8\xE7\x95\x8C\xE9\x9D\xA2",16,UI_TEXT,UI_BG);
  UI_Text(12,32,/* 正在初始化设备 */"\xE6\xAD\xA3\xE5\x9C\xA8\xE5\x88\x9D\xE5\xA7\x8B\xE5\x8C\x96\xE8\xAE\xBE\xE5\xA4\x87",16,UI_MUTED,UI_BG);UI_End();

  hspi1.Instance = SPI1;
  /* OpenMV 产生 SCK 与 NSS；STM32 按 SPI 模式 0、8 位、硬件片选接收。 */
  hspi1.Init.Mode = SPI_MODE_SLAVE;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_HARD_INPUT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_8;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 7U;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    startup_failure(/* 视频接口初始化失败 */"\xE8\xA7\x86\xE9\xA2\x91\xE6\x8E\xA5\xE5\x8F\xA3\xE5\x88\x9D\xE5\xA7\x8B\xE5\x8C\x96\xE5\xA4\xB1\xE8\xB4\xA5");
  }

  spi_arm_next_frame();
}

/* main.c 的 while(1) 反复调用此函数，负责处理完整帧和超时恢复。 */
void OpenMV_Video_Process(void)
{
  uint32_t now = HAL_GetTick();
  uint32_t remaining;
  uint8_t nss_low;

  if(draw_active)
  {
    draw_video_frame();
    if(!draw_active)rearm_pending=1U;
    return;
  }
  if (rearm_pending != 0U)
  {
    /* 单帧缓存绘完才重启DMA；必须在CS高电平的帧间隙接收。
     * 若已错过帧头，则丢掉正在发送的帧，不能从帧中间开始接收。 */
    if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_4) == GPIO_PIN_SET && (!rearm_retry_wait || (int32_t)(now-rearm_retry_tick)>=0))
    {
      rearm_pending = 0U;
      spi_arm_next_frame();
    }
  }
  else if (video_ready != 0U)
  {
    /* 接收完成中断只置位标志，解析与 LCD 绘图放在主循环执行。 */
    video_ready = 0U;
    last_header[0] = video_buffer[0];
    last_header[1] = video_buffer[1];
    last_header[2] = video_buffer[2];
    last_header[3] = video_buffer[3];
    if (video_buffer[0] == 'M' && video_buffer[1] == 'V' &&
        video_buffer[2] == '0' && video_buffer[3] == '2' &&
        video_buffer[4] == (uint8_t)VIDEO_WIDTH && video_buffer[5] == 0U &&
        video_buffer[6] == (uint8_t)VIDEO_HEIGHT && video_buffer[7] == 0U)
    {
      /* 通过帧头和宽高校验，再从小端字节中读出中心坐标。 */
      uint16_t frame_x = (uint16_t)video_buffer[8] | ((uint16_t)video_buffer[9] << 8);
      uint16_t frame_y = (uint16_t)video_buffer[10] | ((uint16_t)video_buffer[11] << 8);
      if (((frame_x < VIDEO_WIDTH) && (frame_y < VIDEO_HEIGHT)) ||
          ((frame_x == NO_TARGET_X) && (frame_y == NO_TARGET_Y)))
      {
        target_x = frame_x;
        target_y = frame_y;
      }
      else
      {
        target_x = NO_TARGET_X;
        target_y = NO_TARGET_Y;
      }
      last_coord_tick = HAL_GetTick();
      spi_target_x = target_x;
      spi_target_y = target_y;
      spi_target_tick = last_coord_tick;
      coord_frame_count++;
      last_video_tick = HAL_GetTick();
      video_count++;
      /* React to fresh coordinates before the slower full-screen LCD copy. */
      MotorTrack_Process();
      PitchTrack_Process();
      /* 每收到一帧有效图像，就把 160×120 内容放大绘制到 LCD。 */
      if(display_enabled){draw_row=0U;draw_elapsed=0U;draw_active=1U;draw_video_frame();}
      if(draw_active)return;
    }
    else
    {
      bad_header_count++;
    }
    rearm_pending = 1U;
    /* 无额外10ms等待。缓存使用已结束，CS空闲时立即准备下一帧。 */
    if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_4) == GPIO_PIN_SET)
    {
      rearm_pending = 0U;
      spi_arm_next_frame();
    }
  }
  else
  {
    /* DMA 等待或接收期间监控进度；只有已开始接收却停滞才判定超时。 */
    remaining = __HAL_DMA_GET_COUNTER(&hdma_spi1_rx);
    nss_low = (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_4) == GPIO_PIN_RESET);
    if (rx_active == 0U && (nss_low != 0U || remaining < VIDEO_FRAME_SIZE))
    {
      rx_active = 1U;
      rx_last_progress_tick = now;
    }
    if (remaining < rx_last_remaining)
    {
      rx_last_remaining = remaining;
      rx_last_progress_tick = now;
    }
    /* An armed DMA may wait indefinitely while the camera captures a frame.
       Recover only after a transfer has started and then stopped advancing. */
    if (video_error != 0U ||
        (rx_active != 0U && (now - rx_last_progress_tick) > SPI_RECEIVE_TIMEOUT_MS))
    {
      if (video_error == 0U)
      {
        spi_timeout_count++;
      }
      (void)HAL_SPI_Abort(&hspi1);
      rearm_pending = 1U;
    }
  }




}

uint8_t OpenMV_Video_GetSpiTarget(uint16_t *x, uint32_t *tick)
{
  if (x == NULL || tick == NULL || video_count == 0U) return 0U;
  *x = spi_target_x;
  *tick = spi_target_tick;
  return 1U;
}

void OpenMV_Video_GetStatus(OpenMVVideoStatus *status)
{
  if (status == NULL) return;
  status->fps = lcd_fps;
  status->draw_ms = lcd_draw_ms;
  status->frames = video_count;
  status->errors = spi_error_count + spi_timeout_count + bad_header_count;
  status->online = video_count != 0U && HAL_GetTick() - last_video_tick <= 500U;
}

uint8_t OpenMV_Video_GetSpiTargetXY(uint16_t *x, uint16_t *y, uint32_t *tick)
{
  if (x == NULL || y == NULL || tick == NULL || video_count == 0U) return 0U;
  *x = spi_target_x;
  *y = spi_target_y;
  *tick = spi_target_tick;
  return 1U;
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  /* USART2 只交给蓝牙环形缓冲；USART1 保持现有电机反馈路由。 */
  if (huart->Instance == USART2) { Bluetooth_RxComplete(); return; }
  if (huart->Instance == USART1) { MotorTrack_UartRxCplt(); return; }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  /* USART2 只交给蓝牙环形缓冲；USART1 保持现有电机反馈路由。 */
  if (huart->Instance == USART2) { Bluetooth_RxError(); return; }
  if (huart->Instance == USART1) { MotorTrack_UartError(); return; }
}

void HAL_SPI_RxCpltCallback(SPI_HandleTypeDef *hspi)
{
  /* DMA 收满 38412 字节的回调：只置位 video_ready，避免在中断中绘屏。 */
  if (hspi->Instance == SPI1)
  {
    spi_complete_count++;
    max_spi_bytes = VIDEO_FRAME_SIZE;
    video_ready = 1U;
  }
}

void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi)
{
  /* SPI 错误由主循环统一执行 Abort 和重新启动。 */
  if (hspi->Instance == SPI1)
  {
    last_spi_error_code = hspi->ErrorCode;
    spi_error_count++;
    video_error = 1U;
  }
}

void DMA2_Stream0_IRQHandler(void)
{
  /* 把 DMA 硬件中断交给 HAL，最终触发 HAL_SPI_RxCpltCallback。 */
  HAL_DMA_IRQHandler(&hdma_spi1_rx);
}

void SPI1_IRQHandler(void)
{
  /* SPI1 硬件错误等事件交给 HAL 处理。 */
  HAL_SPI_IRQHandler(&hspi1);
}

/* 不增加双帧缓存：完整帧、错误恢复和DMA重启始终优先。
 * 接收快结束时也让主循环尽快返回视频处理；正常I2C操作仅在有余量时执行。 */
uint8_t OpenMV_Video_CanRunAuxTask(void)
{
  uint32_t remaining;
  /* 链路异常时不能饿死扫描/菜单；恢复仍由下一次视频Process优先处理。 */
  if(video_error||rearm_pending)return 1U;
  if(video_ready)return 0U;
  if(draw_active)return 1U;
  remaining = __HAL_DMA_GET_COUNTER(&hdma_spi1_rx);
  return (remaining > 16000U || !rx_active || HAL_GetTick()-rx_last_progress_tick>=20U) ? 1U : 0U;
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{if(huart->Instance==USART2)Bluetooth_TxComplete();}
