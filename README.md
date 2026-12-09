# -BNO085

STM32F407ZGT6 通过 SPI 读取 BNO085 姿态的示例。SPI1 收发和 USART1 波形输出使用 DMA，可在 VOFA+ 中对比原始航向、静止零漂补偿后的航向和互补滤波结果。

## STM32 示例

用 Keil µVision 打开 [MDK-ARM/MKF.uvprojx](MDK-ARM/MKF.uvprojx)，使用 Arm Compiler 6.21 及工程指定的 STM32F4 设备包。配置板卡对应的调试器后编译下载。[MKF.ioc](MKF.ioc) 可在 STM32CubeMX 中查看引脚和外设配置。

| BNO085 | STM32F407 |
| --- | --- |
| SCL / SCK | PA5 |
| SDA / MISO | PA6 |
| AD0 / MOSI | PA7 |
| CS | PA4 |
| INT | PB0 |
| RST | PB1 |
| PS0、PS1 | 拉高到模块的 3.3 V 逻辑电源 |
| VCC、GND | 模块支持 3.3 V 供电时接 3.3 V 和共地 |

USART1 的 PA9 接 USB 转串口的 RXD，两端共地。需要接收时将 PA10 接转串口的 TXD。VOFA+ 选择 **FireWater**，串口使用 **115200、8N1**。

| 通道 | 数据 |
| --- | --- |
| CH0–CH3 | 四元数 w、x、y、z |
| CH4–CH6 | 相对初始姿态的 Roll、Pitch、零漂补偿后的 Yaw，单位为度 |
| CH7–CH8 | 精度等级、主机毫秒时间戳 |
| CH9–CH11 | 原始 Yaw、静止状态、互补滤波后的 Yaw |

程序将第一帧精度等级为 2 或 3 的姿态存为参考零点。CH10 为 1 时表示静止锁定，为 0 时表示跟随姿态，为 −1 时表示近期没有有效角速度数据。

## 移植

1. 将 [Modules/BNO085](Modules/BNO085) 中的驱动源码和头文件加入目标工程，并添加头文件搜索路径。
2. 实现 [BNO085_SpiPort](Modules/BNO085/bno085_spi.h) 中的 SPI 全双工收发、片选、复位、数据就绪、毫秒计时和延时回调。SPI 使用 Mode 3、8 位、MSB 先行，时钟不超过 3 MHz。STM32 的 DMA 适配可参考 [bno085_stm32_port.c](Core/Src/bno085_stm32_port.c)。
3. 依次调用 `BNO085_Init`、`BNO085_Start`，再在主循环调用 `BNO085_Poll`。需要角速度时，在启动前调用 `BNO085_SetGyroHandler`。
4. 需要相对姿态和航向滤波时，再加入 [Modules/Attitude](Modules/Attitude)。角速度用 °/s，时间用毫秒，四元数顺序为 w、x、y、z。
