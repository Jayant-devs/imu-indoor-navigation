/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : STM32F446RE Wireless HC-05 Telemetry Bridge & Debug Analyzer
  *                   Receives 52-byte v2 NavPackets from standalone ESP32 via
  *                   HC-05 (UART4 @ 38400), prints 1 Hz dashboards or 20 Hz CSV
  *                   data over ST-Link USART2 (115200), and forwards commands.
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include "hc05_uart.h"
#include "nav_protocol.h"
#include "nav_parser.h"
/* USER CODE END Includes */

/* Private variables ---------------------------------------------------------*/
UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
#define PC_RX_BUFFER_SIZE 256U
static volatile uint8_t  pc_rx_buf[PC_RX_BUFFER_SIZE];
static volatile uint16_t pc_rx_head = 0;
static volatile uint16_t pc_rx_tail = 0;

/* Offload large formatting buffers from MSP stack into static .bss */
static char uart_buf[1024];
static char csv_line[320];
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */
static void UART_Print(const char *msg);
/* USER CODE END PFP */

/* USER CODE BEGIN 0 */
void PC_UART_IRQHandler(void)
{
    uint32_t isrflags = USART2->SR;
    if (isrflags & (USART_SR_RXNE | USART_SR_ORE))
    {
        uint8_t byte = (uint8_t)(USART2->DR & 0xFFU);
        uint16_t next_head = (pc_rx_head + 1U) & (PC_RX_BUFFER_SIZE - 1U);
        if (next_head != pc_rx_tail)
        {
            pc_rx_buf[pc_rx_head] = byte;
            pc_rx_head = next_head;
        }
    }
    if (isrflags & (USART_SR_FE | USART_SR_NE | USART_SR_PE))
    {
        volatile uint32_t dummy = USART2->DR;
        (void)dummy;
    }
}

bool PC_RingBuffer_Get(uint8_t *ch)
{
    if (ch == NULL || pc_rx_head == pc_rx_tail)
    {
        return false;
    }
    *ch = pc_rx_buf[pc_rx_tail];
    pc_rx_tail = (pc_rx_tail + 1U) & (PC_RX_BUFFER_SIZE - 1U);
    return true;
}

#define LATENCY_MARKER_PULSE() do { \
    LATENCY_MARKER_GPIO_Port->BSRR = LATENCY_MARKER_Pin; \
    for (volatile int _i = 0; _i < 20; _i++) { __NOP(); } \
    LATENCY_MARKER_GPIO_Port->BSRR = (uint32_t)LATENCY_MARKER_Pin << 16; \
} while (0)

/**
  * @brief Exact integer-scaled fixed-point formatter safe with newlib-nano.
  */
static void format_fixed(char *buf, size_t sz, int32_t scaled, int32_t divisor, uint8_t dec, bool force_sign)
{
    bool neg = (scaled < 0);
    uint32_t abs_v = neg ? (uint32_t)(-(int64_t)scaled) : (uint32_t)scaled;
    uint32_t whole = abs_v / (uint32_t)divisor;
    uint32_t frac  = abs_v % (uint32_t)divisor;
    const char *sign = neg ? "-" : (force_sign ? "+" : "");

    if (dec == 1)      snprintf(buf, sz, "%s%lu.%01lu", sign, (unsigned long)whole, (unsigned long)frac);
    else if (dec == 2) snprintf(buf, sz, "%s%lu.%02lu", sign, (unsigned long)whole, (unsigned long)frac);
    else if (dec == 3) snprintf(buf, sz, "%s%lu.%03lu", sign, (unsigned long)whole, (unsigned long)frac);
    else               snprintf(buf, sz, "%s%lu", sign, (unsigned long)whole);
}

static const char *get_esp32_state_str(uint8_t status)
{
    if (status & NAV_STATUS_SETTLING)    return "SETTLE";
    if (status & NAV_STATUS_CALIBRATING) return "CALIB";
    if (!(status & NAV_STATUS_NAV_ENABLED)) return "PAUSED";
    if (status & NAV_STATUS_STATIONARY)  return "ZUPT";
    return "MOVING";
}

static void emit_csv_row(uint32_t rx_ms, const NavPacket_t *p)
{
    char r[16], pt[16], y[16], ax[16], ay[16], az[16];
    char vx[16], vy[16], vz[16], px[16], py[16], pz[16], path[16], hz[16];

    format_fixed(hz,   sizeof(hz),   (int32_t)p->imu_rate_dhz, 10,   1, false);
    format_fixed(r,    sizeof(r),    p->roll_cdeg,   100,  2, false);
    format_fixed(pt,   sizeof(pt),   p->pitch_cdeg,  100,  2, false);
    format_fixed(y,    sizeof(y),    p->yaw_cdeg,    100,  2, false);
    format_fixed(ax,   sizeof(ax),   p->lin_ax_mms2, 1000, 3, false);
    format_fixed(ay,   sizeof(ay),   p->lin_ay_mms2, 1000, 3, false);
    format_fixed(az,   sizeof(az),   p->lin_az_mms2, 1000, 3, false);
    format_fixed(vx,   sizeof(vx),   p->vel_x_mms,   1000, 3, false);
    format_fixed(vy,   sizeof(vy),   p->vel_y_mms,   1000, 3, false);
    format_fixed(vz,   sizeof(vz),   p->vel_z_mms,   1000, 3, false);
    format_fixed(px,   sizeof(px),   p->pos_x_mm,    1000, 3, false);
    format_fixed(py,   sizeof(py),   p->pos_y_mm,    1000, 3, false);
    format_fixed(pz,   sizeof(pz),   p->pos_z_mm,    1000, 3, false);
    format_fixed(path, sizeof(path), (int32_t)p->path_mm, 1000, 3, false);

    snprintf(csv_line, sizeof(csv_line),
             "%lu,%u,%s,%u,%u,%u,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%u,%u,0x%02X\r\n",
             (unsigned long)rx_ms, (unsigned int)p->seq, hz,
             (unsigned int)p->last_dt_us, (unsigned int)p->min_dt_us, (unsigned int)p->max_dt_us,
             r, pt, y, ax, ay, az, vx, vy, vz, px, py, pz, path,
             (unsigned int)p->accel_scale_lsb, (unsigned int)p->i2c_errors, (unsigned int)p->status);
    UART_Print(csv_line);
}

static void send_esp32_cmd(uint8_t cmd, const char *ok_msg, bool csv_mode)
{
    if (HC05_UART_SendByte(cmd))
    {
        UART_Print(csv_mode ? "# " : "\r\n");
        UART_Print(ok_msg);
    }
    else
    {
        UART_Print(csv_mode ? "# [ERROR] UART4 TX failed!\r\n" : "\r\n[ERROR] UART4 TX failed!\r\n");
    }
}
/* USER CODE END 0 */

int main(void)
{
  HAL_Init();
  SystemClock_Config();

  MX_GPIO_Init();
  MX_USART2_UART_Init();

  /* USER CODE BEGIN 2 */
  UART_Print("\r\n=======================================================\r\n");
  UART_Print("   STM32F446RE Wireless HC-05 Debug & Analysis Bridge  \r\n");
  UART_Print("   HC-05 UART4 (PA0 TX / PA1 RX) @ 38400 bps (52B v2)  \r\n");
  UART_Print("   PC Console USART2 (PA2/PA3) @ 115200 bps            \r\n");
  UART_Print("   Keys: 't'=Tare 'e'=Pause 'p'=Page 'r'=Reset 'c'=CSV \r\n");
  UART_Print("=======================================================\r\n");

  if (!HC05_UART_Init(38400))
  {
      UART_Print("[ERROR] Failed to initialize UART4 for HC-05!\r\n");
      Error_Handler();
  }

  static NavParser_t nav_parser;
  NavParser_Init(&nav_parser);
  UART_Print("[INFO] Listening for 52-byte v2 frames from ESP32...\r\n\r\n");

  NavPacket_t latest_pkt;
  memset(&latest_pkt, 0, sizeof(latest_pkt));
  bool has_packet = false;
  bool link_idle_resynced = false;
  bool csv_mode = false;
  uint32_t window_packets_received = 0;
  uint32_t last_pkt_ms = 0;
  uint32_t last_diag_tick = 0;
  uint32_t last_rate_tick = 0;
  uint32_t last_led_tick = 0;
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
      /* USER CODE END WHILE */

      /* USER CODE BEGIN 3 */
      uint32_t now = HAL_GetTick();

      /* 0. Re-sync sequence baseline after extended idle (> 1.5 s) so ESP32 reboots don't look like gaps */
      if (has_packet && !link_idle_resynced && (now - last_pkt_ms) > 1500U)
      {
          NavParser_ResetSequence(&nav_parser);
          link_idle_resynced = true;
      }

      /* 1. Drain HC-05 UART4 Ring Buffer -> 52-Byte v2 Frame Parser */
      uint8_t bt_ch;
      while (HC05_RingBuffer_Get(&bt_ch))
      {
          NavPacket_t decoded_pkt;
          bool gap_detected = false;
          uint8_t gap_count = 0;

          if (NavParser_ProcessByte(&nav_parser, bt_ch, &decoded_pkt, &gap_detected, &gap_count))
          {
              latest_pkt = decoded_pkt;
              has_packet = true;
              link_idle_resynced = false;
              last_pkt_ms = now;
              window_packets_received++;
              LATENCY_MARKER_PULSE();

              if (csv_mode)
              {
                  emit_csv_row(now, &latest_pkt);
              }
              else if (gap_detected)
              {
                  snprintf(uart_buf, sizeof(uart_buf),
                           "[DATA GAP] Lost %u frame(s) before Seq %u\r\n",
                           (unsigned int)gap_count, (unsigned int)latest_pkt.seq);
                  UART_Print(uart_buf);
              }
          }
      }

      /* 2. PC Keyboard Commands -> Forward remotely to ESP32 over HC-05 */
      uint8_t pc_ch;
      while (PC_RingBuffer_Get(&pc_ch))
      {
          if (pc_ch == 't' || pc_ch == '0' || pc_ch == 'T')
          {
              send_esp32_cmd('t', "[PC->ESP32] Sent TARE ('t')\r\n", csv_mode);
          }
          else if (pc_ch == 'e' || pc_ch == 'E')
          {
              send_esp32_cmd('e', "[PC->ESP32] Sent PAUSE/RESUME ('e')\r\n", csv_mode);
          }
          else if (pc_ch == 'p' || pc_ch == 'P')
          {
              send_esp32_cmd('p', "[PC->ESP32] Sent PAGE TOGGLE ('p')\r\n", csv_mode);
          }
          else if (pc_ch == 'r' || pc_ch == 'R')
          {
              NavParser_Init(&nav_parser);
              HC05_UART_ResetStats();
              link_idle_resynced = false;
              send_esp32_cmd('r', "[PC->ESP32] Link Stats RESET + Sent ('r')\r\n", csv_mode);
          }
          else if (pc_ch == 'c' || pc_ch == 'C')
          {
              csv_mode = !csv_mode;
              if (csv_mode)
              {
                  UART_Print("\r\n# CSV STREAM ENABLED (20 Hz). Press 'c' for dashboard.\r\n");
                  UART_Print("rx_ms,seq,imu_hz,dt_us,min_dt_us,max_dt_us,roll_deg,pitch_deg,yaw_deg,"
                             "ax_mps2,ay_mps2,az_mps2,vx_mps,vy_mps,vz_mps,px_m,py_m,pz_m,"
                             "path_m,scale_lsb,i2c_err,status_hex\r\n");
              }
              else
              {
                  UART_Print("\r\n# DASHBOARD MODE ENABLED (1 Hz).\r\n");
              }
          }
          else if (pc_ch == '?' || pc_ch == 'h' || pc_ch == 'H')
          {
              UART_Print(csv_mode ? "# " : "\r\n");
              UART_Print("[HELP] 't'=Tare | 'e'=Pause | 'p'=Page | 'r'=Reset | 'c'=Toggle CSV\r\n");
          }
      }

      /* 3. Nucleo Blue Button B1 (PC13) -> Remote ESP32 Control */
      static bool btn_was_pressed = false;
      static uint32_t btn_down_time = 0;
      static uint32_t last_btn_release = 0;
      static uint8_t click_count = 0;

      bool btn_is_pressed = (HAL_GPIO_ReadPin(B1_GPIO_Port, B1_Pin) == GPIO_PIN_RESET);
      if (btn_is_pressed && !btn_was_pressed)
      {
          btn_was_pressed = true;
          btn_down_time = now;
      }
      else if (!btn_is_pressed && btn_was_pressed)
      {
          btn_was_pressed = false;
          uint32_t press_ms = now - btn_down_time;
          if (press_ms >= 40 && press_ms < 1000)
          {
              click_count++;
              last_btn_release = now;
          }
          else if (press_ms >= 1000)
          {
              send_esp32_cmd('e', "[B1->ESP32] Long-Press -> Sent PAUSE/RESUME ('e')\r\n", csv_mode);
          }
      }

      if (click_count > 0 && (now - last_btn_release) > 250)
      {
          if (click_count == 1)
          {
              send_esp32_cmd('t', "[B1->ESP32] Single-Click -> Sent TARE ('t')\r\n", csv_mode);
          }
          else
          {
              NavParser_Init(&nav_parser);
              HC05_UART_ResetStats();
              link_idle_resynced = false;
              send_esp32_cmd('r', "[B1->ESP32] Double-Click -> Stats RESET + Sent ('r')\r\n", csv_mode);
          }
          click_count = 0;
      }

      /* 4. LD2 Heartbeat LED (PA5): Fast pulse when live link active, slow blink when idle */
      uint32_t led_interval = (has_packet && (now - last_pkt_ms) < 500U) ? 100U : 500U;
      if ((now - last_led_tick) >= led_interval)
      {
          last_led_tick = now;
          HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
      }

      /* 5. Periodic 1 Hz Telemetry Dashboard & UART4 Health Recovery */
      if ((now - last_diag_tick) >= 1000U)
      {
          uint32_t elapsed = now - last_rate_tick;
          uint32_t rate_dhz = (elapsed > 0U) ? ((window_packets_received * 10000U) / elapsed) : 0U;
          last_rate_tick = now;
          last_diag_tick = now;
          window_packets_received = 0;

          HC05_UART_CheckHealth();

          if (!csv_mode)
          {
              HC05_Stats_t hc05_stats;
              HC05_UART_GetStats(&hc05_stats);

              NavParserStats_t parser_stats;
              NavParser_GetStats(&nav_parser, &parser_stats);

              char str_link_hz[16], str_imu_hz[16];
              char str_roll[16], str_pitch[16], str_yaw[16];
              char str_ax[16], str_ay[16], str_az[16];
              char str_vx[16], str_vy[16], str_vz[16];
              char str_px[16], str_py[16], str_pz[16], str_path[16];

              format_fixed(str_link_hz, sizeof(str_link_hz), (int32_t)rate_dhz, 10, 1, false);

              if (!has_packet || (now - last_pkt_ms) > 2000U)
              {
                  snprintf(uart_buf, sizeof(uart_buf),
                           "[WAIT] HC-05 Link: %s Hz | Bytes:%lu Pkts:%lu CRC_Err:%lu Ver_Err:%lu HW_Err:%lu\r\n",
                           str_link_hz,
                           (unsigned long)hc05_stats.rx_bytes,
                           (unsigned long)parser_stats.valid_packets,
                           (unsigned long)parser_stats.crc_errors,
                           (unsigned long)parser_stats.version_errors,
                           (unsigned long)hc05_stats.uart_errors);
                  UART_Print(uart_buf);
              }
              else
              {
                  format_fixed(str_imu_hz, sizeof(str_imu_hz), (int32_t)latest_pkt.imu_rate_dhz, 10, 1, false);
                  format_fixed(str_roll,   sizeof(str_roll),   latest_pkt.roll_cdeg,   100,  2, true);
                  format_fixed(str_pitch,  sizeof(str_pitch),  latest_pkt.pitch_cdeg,  100,  2, true);
                  format_fixed(str_yaw,    sizeof(str_yaw),    latest_pkt.yaw_cdeg,    100,  2, true);

                  format_fixed(str_ax,     sizeof(str_ax),     latest_pkt.lin_ax_mms2, 1000, 3, true);
                  format_fixed(str_ay,     sizeof(str_ay),     latest_pkt.lin_ay_mms2, 1000, 3, true);
                  format_fixed(str_az,     sizeof(str_az),     latest_pkt.lin_az_mms2, 1000, 3, true);

                  format_fixed(str_vx,     sizeof(str_vx),     latest_pkt.vel_x_mms,   1000, 3, true);
                  format_fixed(str_vy,     sizeof(str_vy),     latest_pkt.vel_y_mms,   1000, 3, true);
                  format_fixed(str_vz,     sizeof(str_vz),     latest_pkt.vel_z_mms,   1000, 3, true);

                  format_fixed(str_px,     sizeof(str_px),     latest_pkt.pos_x_mm,    1000, 3, true);
                  format_fixed(str_py,     sizeof(str_py),     latest_pkt.pos_y_mm,    1000, 3, true);
                  format_fixed(str_pz,     sizeof(str_pz),     latest_pkt.pos_z_mm,    1000, 3, true);
                  format_fixed(str_path,   sizeof(str_path),   (int32_t)latest_pkt.path_mm, 1000, 3, false);

                  snprintf(uart_buf, sizeof(uart_buf),
                           "\r\n====================== [STM32 WIRELESS NAV TELEMETRY] ======================\r\n"
                           "[LINK]   Rate: %s Hz | Bytes: %lu | Pkts: %lu | CRC: %lu | Ver: %lu | Gaps: %lu\r\n"
                           "[UART4]  HW Err: %lu (0x%lx) | Overflows: %lu | InBuf: %u B\r\n"
                           "[ESP32]  Seq: %u | State: [%s%s%s] | IMU: %s Hz | dt: %u us [%u..%u]\r\n"
                           "[CAL/UI] 1g-Norm: %u LSB | I2C Err: %u | ST7789 UI: %u FPS\r\n"
                           "[ATT]    Roll: %s deg | Pitch: %s deg | Yaw: %s deg\r\n"
                           "[LIN-A]  X: %s m/s^2 | Y: %s m/s^2 | Z: %s m/s^2\r\n"
                           "[VEL]    X: %s m/s   | Y: %s m/s   | Z: %s m/s\r\n"
                           "[POS]    X: %s m     | Y: %s m     | Z: %s m     | Path: %s m\r\n"
                           "============================================================================\r\n",
                           str_link_hz,
                           (unsigned long)hc05_stats.rx_bytes,
                           (unsigned long)parser_stats.valid_packets,
                           (unsigned long)parser_stats.crc_errors,
                           (unsigned long)parser_stats.version_errors,
                           (unsigned long)parser_stats.missing_packets,
                           (unsigned long)hc05_stats.uart_errors,
                           (unsigned long)hc05_stats.last_error_code,
                           (unsigned long)hc05_stats.rx_overflows,
                           HC05_RingBuffer_Available(),
                           (unsigned int)latest_pkt.seq,
                           get_esp32_state_str(latest_pkt.status),
                           (latest_pkt.status & NAV_STATUS_IMU_STALE) ? "|STALE" : "",
                           (latest_pkt.status & NAV_STATUS_SW1_ACTIVE) ? "|SW1" : "",
                           str_imu_hz,
                           (unsigned int)latest_pkt.last_dt_us,
                           (unsigned int)latest_pkt.min_dt_us,
                           (unsigned int)latest_pkt.max_dt_us,
                           (unsigned int)latest_pkt.accel_scale_lsb,
                           (unsigned int)latest_pkt.i2c_errors,
                           (unsigned int)latest_pkt.ui_fps,
                           str_roll, str_pitch, str_yaw,
                           str_ax, str_ay, str_az,
                           str_vx, str_vy, str_vz,
                           str_px, str_py, str_pz, str_path);
                  UART_Print(uart_buf);
              }
          }
      }
      /* USER CODE END 3 */
  }
}

void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 180;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4; /* 360 MHz / 4 = 90 MHz */
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                                RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2; /* 45 MHz */
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1; /* 90 MHz */

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

static void MX_USART2_UART_Init(void)
{
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }

  HAL_NVIC_SetPriority(USART2_IRQn, 2, 0);
  HAL_NVIC_EnableIRQ(USART2_IRQn);
  __HAL_UART_CLEAR_OREFLAG(&huart2);
  __HAL_UART_ENABLE_IT(&huart2, UART_IT_RXNE);
}

static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /* Blue Push Button B1 (PC13, Active LOW) */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /* Logic Analyser Latency Marker (PA4) */
  HAL_GPIO_WritePin(LATENCY_MARKER_GPIO_Port, LATENCY_MARKER_Pin, GPIO_PIN_RESET);
  GPIO_InitStruct.Pin = LATENCY_MARKER_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  HAL_GPIO_Init(LATENCY_MARKER_GPIO_Port, &GPIO_InitStruct);

  /* Nucleo Green Status LED LD2 (PA5) */
  HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);
  GPIO_InitStruct.Pin = LD2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LD2_GPIO_Port, &GPIO_InitStruct);
}

static void UART_Print(const char *msg)
{
    HAL_UART_Transmit(&huart2, (uint8_t *)msg, (uint16_t)strlen(msg), HAL_MAX_DELAY);
}

int __io_putchar(int ch)
{
    HAL_UART_Transmit(&huart2, (uint8_t *)&ch, 1, HAL_MAX_DELAY);
    return ch;
}

void Error_Handler(void)
{
  __disable_irq();
  while (1)
  {
  }
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
  (void)file;
  (void)line;
}
#endif
