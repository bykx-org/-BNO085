#include "gpio.h"

void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef gpio = {0};

  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  HAL_GPIO_WritePin(BNO085_CS_GPIO_Port, BNO085_CS_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(BNO085_RST_GPIO_Port, BNO085_RST_Pin, GPIO_PIN_SET);

  gpio.Mode = GPIO_MODE_OUTPUT_PP;
  gpio.Pull = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_LOW;
  gpio.Pin = BNO085_CS_Pin;
  HAL_GPIO_Init(BNO085_CS_GPIO_Port, &gpio);
  gpio.Pin = BNO085_RST_Pin;
  HAL_GPIO_Init(BNO085_RST_GPIO_Port, &gpio);

  gpio.Pin = BNO085_INT_Pin;
  gpio.Mode = GPIO_MODE_INPUT;
  gpio.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(BNO085_INT_GPIO_Port, &gpio);
}
