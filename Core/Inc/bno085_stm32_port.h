#ifndef BNO085_STM32_PORT_H
#define BNO085_STM32_PORT_H

#include "bno085_spi.h"
#include "spi.h"

/*
 * 在 GPIO、DMA 和 SPI 初始化完成后创建 STM32 适配实例。
 * 从任务或主循环调用驱动，确保 SysTick 和 DMA 完成中断可以正常响应。
 * 移植到其他平台时，实现 bno085_spi.h 中的 BNO085_SpiPort 回调即可。
 */
BNO085_SpiPort BNO085_STM32_CreatePort(SPI_HandleTypeDef *spi);

#endif
