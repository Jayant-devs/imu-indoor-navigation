/**
  ******************************************************************************
  * @file           : hc05_uart.h
  * @brief          : HC-05 Bluetooth Classic UART Driver for STM32F446RE
  *                   Handles asynchronous 38400 baud reception on UART4
  *                   (PA0 TX, PA1 RX) with ring buffer & error recovery.
  ******************************************************************************
  * @attention
  *
  * Hardware Wiring (Option A - Arduino Analog Headers):
  * - HC-05 TXD -> STM32 PA1 (UART4_RX, Arduino Header Pin A1) [3.3V Direct]
  * - HC-05 RXD -> STM32 PA0 (UART4_TX, Arduino Header Pin A0) [3.3V Direct]
  * - HC-05 GND -> STM32 GND
  * - HC-05 VCC -> 5V (or 3.3V depending on breakout board LDO)
  *
  ******************************************************************************
  */

#ifndef HC05_UART_H_
#define HC05_UART_H_

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include <stdint.h>
#include <stdbool.h>
#include <string.h>

/* Exported constants --------------------------------------------------------*/
/**
 * @brief Ring buffer capacity in bytes.
 * Must be a power of 2 (e.g. 256, 512, 1024) for fast bitmask indexing.
 */
#define HC05_RX_BUFFER_SIZE     512U

/* Exported types ------------------------------------------------------------*/
/**
 * @brief Communication statistics and diagnostics structure.
 */
typedef struct {
    volatile uint32_t rx_bytes;         /*!< Total bytes received into ring buffer */
    volatile uint32_t tx_bytes;         /*!< Total bytes transmitted out of UART4 */
    volatile uint32_t rx_overflows;     /*!< Bytes dropped due to ring buffer full */
    volatile uint32_t uart_errors;      /*!< Hardware UART errors (ORE, FE, NE, PE) */
    volatile uint32_t last_error_code;  /*!< Last HAL error code (e.g. HAL_UART_ERROR_ORE) */
} HC05_Stats_t;

/* Exported variables --------------------------------------------------------*/
extern UART_HandleTypeDef huart4;

/* Exported function prototypes ----------------------------------------------*/

/**
 * @brief  Initializes UART4 at the specified baud rate (38400 baud, 8N1).
 *         Configures the ring buffer and arms 1-byte interrupt reception.
 * @param  baudrate Target UART baud rate (e.g., 38400)
 * @retval true on success, false on failure
 */
bool HC05_UART_Init(uint32_t baudrate);

/**
 * @brief  De-initializes UART4 and disables its interrupts.
 * @retval true on success, false on failure
 */
bool HC05_UART_DeInit(void);

/**
 * @brief  Retrieves one byte from the ring buffer.
 * @param  ch Pointer to destination byte
 * @retval true if a byte was read, false if buffer is empty
 */
bool HC05_RingBuffer_Get(uint8_t *ch);

/**
 * @brief  Reads multiple bytes from the ring buffer up to max_len.
 * @param  dest Destination memory buffer
 * @param  max_len Maximum number of bytes to retrieve
 * @retval Number of bytes actually retrieved
 */
uint16_t HC05_RingBuffer_GetBlock(uint8_t *dest, uint16_t max_len);

/**
 * @brief  Returns the count of bytes currently available in the ring buffer.
 * @retval Number of readable bytes
 */
uint16_t HC05_RingBuffer_Available(void);

/**
 * @brief  Clears the ring buffer.
 */
void HC05_RingBuffer_Clear(void);

/**
 * @brief  Transmits a raw buffer over UART4 to HC-05 (blocking with timeout).
 * @param  data Pointer to data buffer
 * @param  size Number of bytes to transmit
 * @param  timeout Timeout in milliseconds
 * @retval true on success, false on error/timeout
 */
bool HC05_UART_Transmit(const uint8_t *data, uint16_t size, uint32_t timeout);

/**
 * @brief  Transmits a null-terminated string over UART4 to HC-05.
 * @param  str String to transmit
 * @retval true on success, false on error
 */
bool HC05_UART_SendString(const char *str);

/**
 * @brief  Transmits a single byte over UART4 to HC-05.
 * @param  byte Character/byte to transmit
 * @retval true on success, false on error
 */
bool HC05_UART_SendByte(uint8_t byte);

/**
 * @brief  Retrieves a copy of the current diagnostic counters.
 * @param  stats Destination stats structure pointer
 */
void HC05_UART_GetStats(HC05_Stats_t *stats);

/**
 * @brief  Resets diagnostic counters to zero.
 */
void HC05_UART_ResetStats(void);

/**
 * @brief  Health monitor and auto-recovery routine.
 *         Ensures UART reception has not stalled due to uncaught error flags.
 */
void HC05_UART_CheckHealth(void);

/**
 * @brief  Direct-register interrupt handler for UART4.
 *         Must be invoked from UART4_IRQHandler in stm32f4xx_it.c.
 *         Handles RXNE, ORE, and error flags with zero HAL overhead.
 */
void HC05_UART_IRQHandler(void);

#ifdef __cplusplus
}
#endif

#endif /* HC05_UART_H_ */

