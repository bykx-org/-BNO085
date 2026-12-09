#include "bno085_stm32_port.h"

/* 每段 SPI DMA 传输的超时上限，单位为毫秒。 */
#define SPI_DMA_TIMEOUT_MS 20U

static bool DmaPending(SPI_HandleTypeDef *spi)
{
  return HAL_SPI_GetState(spi) != HAL_SPI_STATE_READY ||
         HAL_DMA_GetState(spi->hdmarx) != HAL_DMA_STATE_READY ||
         HAL_DMA_GetState(spi->hdmatx) != HAL_DMA_STATE_READY;
}

static bool Transfer(void *context, uint8_t *tx, uint8_t *rx, uint16_t length)
{
  SPI_HandleTypeDef *spi = context;
  const HAL_StatusTypeDef result = HAL_SPI_TransmitReceive_DMA(spi, tx, rx, length);
  const uint32_t start = HAL_GetTick();

  if (result != HAL_OK)
  {
    return false;
  }
  while (DmaPending(spi))
  {
    if (HAL_GetTick() - start >= SPI_DMA_TIMEOUT_MS)
    {
      return false;
    }

    /* 短暂屏蔽中断再检查 DMA 状态，避免检查结束到 WFI 之间错过完成事件。 */
    __disable_irq();
    if (DmaPending(spi))
    {
      __DSB();
      __WFI();
    }
    __enable_irq();
  }

  return HAL_SPI_GetError(spi) == HAL_SPI_ERROR_NONE &&
         HAL_DMA_GetError(spi->hdmarx) == HAL_DMA_ERROR_NONE &&
         HAL_DMA_GetError(spi->hdmatx) == HAL_DMA_ERROR_NONE;
}

static void Recover(void *context)
{
  SPI_HandleTypeDef *spi = context;

  (void)HAL_SPI_Abort(spi);
  /* DMA 出错时，SPI 可能已经关闭 DMA 请求，但收发流仍需分别停止。 */
  if (HAL_DMA_GetState(spi->hdmarx) == HAL_DMA_STATE_BUSY)
  {
    (void)HAL_DMA_Abort(spi->hdmarx);
  }
  if (HAL_DMA_GetState(spi->hdmatx) == HAL_DMA_STATE_BUSY)
  {
    (void)HAL_DMA_Abort(spi->hdmatx);
  }
  __HAL_SPI_ENABLE(spi);
}

static void Select(void *context, bool selected)
{
  (void)context;
  HAL_GPIO_WritePin(BNO085_CS_GPIO_Port, BNO085_CS_Pin,
                    selected ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

static void Reset(void *context, bool asserted)
{
  (void)context;
  HAL_GPIO_WritePin(BNO085_RST_GPIO_Port, BNO085_RST_Pin,
                    asserted ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

static bool DataReady(void *context)
{
  (void)context;
  return HAL_GPIO_ReadPin(BNO085_INT_GPIO_Port, BNO085_INT_Pin) == GPIO_PIN_RESET;
}

static uint32_t TickMs(void *context)
{
  (void)context;
  return HAL_GetTick();
}

static void DelayMs(void *context, uint32_t duration)
{
  (void)context;
  HAL_Delay(duration);
}

BNO085_SpiPort BNO085_STM32_CreatePort(SPI_HandleTypeDef *spi)
{
  const BNO085_SpiPort port = {
    .context = spi,
    .transfer = Transfer,
    .select = Select,
    .reset = Reset,
    .data_ready = DataReady,
    .tick_ms = TickMs,
    .delay_ms = DelayMs,
    .recover = Recover
  };

  /* 在第一次拉低 CS 前启用 SPI，使 Mode 3 的 SCK 进入高电平空闲状态。 */
  __HAL_SPI_ENABLE(spi);
  return port;
}
