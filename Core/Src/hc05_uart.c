/**
  ******************************************************************************
  * @file           : hc05_uart.c
  * @brief          : HC-05 Bluetooth Classic UART Driver Implementation
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "hc05_uart.h"

/* Private variables ---------------------------------------------------------*/
UART_HandleTypeDef huart4;

/* Single-byte reception buffer for interrupt reception */
static volatile uint8_t  hc05_rx_byte;

/* Circular ring buffer */
static volatile uint8_t  hc05_rx_buf[HC05_RX_BUFFER_SIZE];
static volatile uint16_t hc05_rx_head = 0;
static volatile uint16_t hc05_rx_tail = 0;

/* Statistics and diagnostics */
static volatile HC05_Stats_t hc05_stats = {0};

/* Public functions ----------------------------------------------------------*/

bool HC05_UART_Init(uint32_t baudrate)
{
    /* 1. Hardware Resource Initialization (Clocks, GPIOs, NVIC) */
    __HAL_RCC_UART4_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();

    GPIO_InitTypeDef gpio = {0};
    gpio.Pin = GPIO_PIN_0 | GPIO_PIN_1;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = GPIO_AF8_UART4;
    HAL_GPIO_Init(GPIOA, &gpio);

    HAL_NVIC_SetPriority(UART4_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(UART4_IRQn);

    /* 2. Configure UART4 parameters */
    huart4.Instance          = UART4;
    huart4.Init.BaudRate     = baudrate;
    huart4.Init.WordLength   = UART_WORDLENGTH_8B;
    huart4.Init.StopBits     = UART_STOPBITS_1;
    huart4.Init.Parity       = UART_PARITY_NONE;
    huart4.Init.Mode         = UART_MODE_TX_RX;
    huart4.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
    huart4.Init.OverSampling = UART_OVERSAMPLING_16;

    if (HAL_UART_Init(&huart4) != HAL_OK)
    {
        return false;
    }

    /* 3. Reset ring buffer and statistics */
    hc05_rx_head = 0;
    hc05_rx_tail = 0;
    memset((void *)&hc05_stats, 0, sizeof(hc05_stats));

    /* 4. Clear any pending error flags in hardware status register */
    __HAL_UART_CLEAR_OREFLAG(&huart4);
    __HAL_UART_CLEAR_NEFLAG(&huart4);
    __HAL_UART_CLEAR_FEFLAG(&huart4);
    __HAL_UART_CLEAR_PEFLAG(&huart4);

    /* 5. Enable RXNE interrupt directly at hardware register level (zero HAL overhead) */
    __HAL_UART_ENABLE_IT(&huart4, UART_IT_RXNE);

    return true;
}

bool HC05_UART_DeInit(void)
{
    HAL_NVIC_DisableIRQ(UART4_IRQn);
    __HAL_RCC_UART4_CLK_DISABLE();
    HAL_GPIO_DeInit(GPIOA, GPIO_PIN_0 | GPIO_PIN_1);
    if (HAL_UART_DeInit(&huart4) != HAL_OK)
    {
        return false;
    }
    return true;
}

bool HC05_RingBuffer_Get(uint8_t *ch)
{
    if (ch == NULL || hc05_rx_head == hc05_rx_tail)
    {
        return false; /* Buffer is empty */
    }

    *ch = hc05_rx_buf[hc05_rx_tail];
    hc05_rx_tail = (hc05_rx_tail + 1U) & (HC05_RX_BUFFER_SIZE - 1U);
    return true;
}

uint16_t HC05_RingBuffer_GetBlock(uint8_t *dest, uint16_t max_len)
{
    if (dest == NULL || max_len == 0)
    {
        return 0;
    }

    uint16_t count = 0;
    while (count < max_len && hc05_rx_head != hc05_rx_tail)
    {
        dest[count++] = hc05_rx_buf[hc05_rx_tail];
        hc05_rx_tail = (hc05_rx_tail + 1U) & (HC05_RX_BUFFER_SIZE - 1U);
    }
    return count;
}

uint16_t HC05_RingBuffer_Available(void)
{
    return (uint16_t)((hc05_rx_head - hc05_rx_tail) & (HC05_RX_BUFFER_SIZE - 1U));
}

void HC05_RingBuffer_Clear(void)
{
    __disable_irq();
    hc05_rx_tail = hc05_rx_head;
    __enable_irq();
}

bool HC05_UART_Transmit(const uint8_t *data, uint16_t size, uint32_t timeout)
{
    if (data == NULL || size == 0)
    {
        return false;
    }

    HAL_StatusTypeDef status = HAL_UART_Transmit(&huart4, (uint8_t *)data, size, timeout);
    if (status == HAL_OK)
    {
        hc05_stats.tx_bytes += size;
        return true;
    }
    return false;
}

bool HC05_UART_SendString(const char *str)
{
    if (str == NULL)
    {
        return false;
    }
    return HC05_UART_Transmit((const uint8_t *)str, (uint16_t)strlen(str), 1000);
}

bool HC05_UART_SendByte(uint8_t byte)
{
    return HC05_UART_Transmit(&byte, 1, 100);
}

void HC05_UART_GetStats(HC05_Stats_t *stats)
{
    if (stats != NULL)
    {
        stats->rx_bytes        = hc05_stats.rx_bytes;
        stats->tx_bytes        = hc05_stats.tx_bytes;
        stats->rx_overflows    = hc05_stats.rx_overflows;
        stats->uart_errors     = hc05_stats.uart_errors;
        stats->last_error_code = hc05_stats.last_error_code;
    }
}

void HC05_UART_ResetStats(void)
{
    __disable_irq();
    hc05_stats.rx_bytes        = 0;
    hc05_stats.tx_bytes        = 0;
    hc05_stats.rx_overflows    = 0;
    hc05_stats.uart_errors     = 0;
    hc05_stats.last_error_code = 0;
    __enable_irq();
}

void HC05_UART_CheckHealth(void)
{
    /* If the RXNE interrupt was disabled or error flags are pending */
    if ((UART4->CR1 & USART_CR1_RXNEIE) == 0U)
    {
        __HAL_UART_CLEAR_OREFLAG(&huart4);
        __HAL_UART_CLEAR_NEFLAG(&huart4);
        __HAL_UART_CLEAR_FEFLAG(&huart4);
        __HAL_UART_CLEAR_PEFLAG(&huart4);
        __HAL_UART_ENABLE_IT(&huart4, UART_IT_RXNE);
    }
}

/**
 * @brief  Direct-register interrupt handler for UART4.
 *         Invoked directly from UART4_IRQHandler in stm32f4xx_it.c.
 *         Bypasses HAL to prevent ORE drops during back-to-back character bursts.
 */
void HC05_UART_IRQHandler(void)
{
    uint32_t isrflags = UART4->SR;

    /* Check for incoming data (RXNE) or overrun (ORE) */
    if (isrflags & (USART_SR_RXNE | USART_SR_ORE))
    {
        /* Reading SR followed by DR clears both RXNE and ORE */
        uint8_t byte = (uint8_t)(UART4->DR & 0xFF);

        if (isrflags & USART_SR_ORE)
        {
            hc05_stats.uart_errors++;
            hc05_stats.last_error_code = HAL_UART_ERROR_ORE;
        }

        uint16_t next_head = (hc05_rx_head + 1U) & (HC05_RX_BUFFER_SIZE - 1U);
        if (next_head != hc05_rx_tail)
        {
            hc05_rx_buf[hc05_rx_head] = byte;
            hc05_rx_head = next_head;
            hc05_stats.rx_bytes++;
        }
        else
        {
            /* Buffer overflow: drop new byte and increment overflow diagnostic */
            hc05_stats.rx_overflows++;
        }
    }

    /* Clear any framing (FE), noise (NE), or parity (PE) error flags */
    if (isrflags & (USART_SR_FE | USART_SR_NE | USART_SR_PE))
    {
        hc05_stats.uart_errors++;
        if (isrflags & USART_SR_FE) hc05_stats.last_error_code = HAL_UART_ERROR_FE;
        if (isrflags & USART_SR_NE) hc05_stats.last_error_code = HAL_UART_ERROR_NE;
        if (isrflags & USART_SR_PE) hc05_stats.last_error_code = HAL_UART_ERROR_PE;

        volatile uint32_t dummy = UART4->DR;
        (void)dummy;
    }
}
