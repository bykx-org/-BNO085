#ifndef BNO085_SPI_H
#define BNO085_SPI_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 移植时将本头文件和 bno085_spi.c 一起加入目标工程，使用 C99 编译。
 * 在目标平台初始化 SPI 和 GPIO，再填好下面的回调。
 * 调用顺序为 BNO085_Init、可选的 BNO085_SetGyroHandler、BNO085_Start、循环 BNO085_Poll。
 */
#define BNO085_PACKET_CAPACITY 1024U

typedef struct
{
  void *context;  /* 原样传入各回调，可指向总线句柄、引脚配置或其他平台状态。 */
  /*
   * SPI 主机全双工收发，Mode 3（CPOL=1、CPHA=1），8 位、MSB 先行，SCK 不超过 3 MHz。
   * length 是字节数，tx 只读。最后一位传输完且 rx 可读后返回 true，失败返回 false。
   * 底层可以使用轮询、中断或 DMA。请关闭自动片选，由 select 回调统一控制 CS。
   * 同一次片选内可能先后调用两次 transfer。若共享 SPI 总线，应在整次片选期间独占总线。
   * 若 recover 为 NULL，transfer 失败时须自行停止传输，再返回 false。
   */
  bool (*transfer)(void *context, uint8_t *tx, uint8_t *rx, uint16_t length);
  /* selected 为 true 时拉低 CS，为 false 时拉高 CS。 */
  void (*select)(void *context, bool selected);
  /* asserted 为 true 时拉低 RST，为 false 时释放复位。 */
  void (*reset)(void *context, bool asserted);
  /* 读取 INT 当前电平，低电平返回 true，即使没有新的下降沿。 */
  bool (*data_ready)(void *context);
  /* 返回持续递增的毫秒计数，支持 uint32_t 自然回绕。 */
  uint32_t (*tick_ms)(void *context);
  /* 阻塞等待指定毫秒数，用于复位和上电时序。 */
  void (*delay_ms)(void *context, uint32_t duration);
  /* 可选。在 CS 已拉高后清理失败的传输，恢复总线以供下次收发。 */
  void (*recover)(void *context);
} BNO085_SpiPort;

/* 传感器本体坐标系到参考坐标系的四元数，accuracy 为 SH-2 精度等级（0～3）。 */
typedef struct
{
  float w;
  float x;
  float y;
  float z;
  uint8_t accuracy;
} BNO085_Rotation;

/* 传感器本体坐标系中的角速度，单位为 °/s。 */
typedef struct
{
  float x_dps;
  float y_dps;
  float z_dps;
  uint32_t timestamp_ms;  /* 主机读到该包时的 tick_ms 值。 */
} BNO085_Gyroscope;

/* Start 或 Poll 在当前调用中逐条回调。sample 仅在回调期间有效，需要留存时请复制。 */
typedef void (*BNO085_GyroHandler)(void *context, const BNO085_Gyroscope *sample);

typedef enum
{
  BNO085_OK,
  BNO085_NO_DATA,
  BNO085_INVALID_ARGUMENT,
  BNO085_NOT_STARTED,
  BNO085_ADVERTISEMENT_TIMEOUT,
  BNO085_CONFIG_TIMEOUT,
  BNO085_FEATURE_RESPONSE_TIMEOUT,
  BNO085_ROTATION_TIMEOUT,
  BNO085_SPI_ERROR,
  BNO085_PACKET_ERROR
} BNO085_Result;

/*
 * 调用方为每个设备分配一个实例，调用同一实例的接口时须串行执行。
 * 若 DMA 直接访问收发缓冲区，请将实例放在 DMA 可访问的 RAM 中。
 * 若平台有缓存或 DMA 对齐限制，请在 transfer 中处理缓存一致性或使用中转缓冲区。
 */
typedef struct
{
  BNO085_SpiPort port;
  BNO085_GyroHandler gyro_handler;
  void *gyro_context;
  uint32_t report_interval_us;
  uint32_t last_gyro_report_ms;
  uint32_t last_gyro_request_ms;
  uint8_t control_sequence;
  uint8_t gyro_requests;
  bool gyro_received;
  bool running;
  uint8_t rx[BNO085_PACKET_CAPACITY];
  uint8_t tx[BNO085_PACKET_CAPACITY];
} BNO085_Device;

/*
 * 保存平台回调并初始化驱动状态。report_interval_us 是请求的上报周期，单位为微秒。
 * 调用 Start 前配置好 SPI 和 GPIO，并将 PS0、PS1 拉高，保持到复位后 INT 首次拉低。
 */
BNO085_Result BNO085_Init(BNO085_Device *device, const BNO085_SpiPort *port,
                         uint32_t report_interval_us);
/* 可选。需要角速度时，先注册回调，之后 Poll 会请求已校准的陀螺仪报告。 */
void BNO085_SetGyroHandler(BNO085_Device *device, BNO085_GyroHandler handler, void *context);
/* Init 成功后调用。阻塞完成设备复位、Rotation Vector 配置，并返回首帧姿态。 */
BNO085_Result BNO085_Start(BNO085_Device *device, BNO085_Rotation *rotation);
/*
 * 从任务或主循环频繁调用，以及时响应 INT。
 * BNO085_OK 表示写入了一帧姿态。BNO085_NO_DATA 表示本次没有姿态帧，
 * 其中也包括已处理仅含陀螺仪报告或控制应答的数据包。
 */
BNO085_Result BNO085_Poll(BNO085_Device *device, BNO085_Rotation *rotation);

#ifdef __cplusplus
}
#endif

#endif
