#include "bno085_spi.h"

#include <string.h>

#define SHTP_HEADER_SIZE 4U
#define SHTP_CHANNEL_COMMAND 0U
#define SHTP_CHANNEL_CONTROL 2U
#define SHTP_CHANNEL_REPORTS 3U
#define SHTP_CONTINUATION 0x8000U
#define SHTP_ADVERTISEMENT 0x00U
#define SH2_SET_FEATURE 0xFDU
#define SH2_GET_FEATURE_RESPONSE 0xFCU
#define SH2_FEATURE_RESPONSE_SIZE 17U
#define SH2_GYROSCOPE_CALIBRATED 0x02U
#define SH2_GYRO_REPORT_SIZE 10U
#define SH2_ROTATION_VECTOR 0x05U
#define SH2_ROTATION_REPORT_SIZE 14U
#define SH2_TIMESTAMP_REFERENCE 0xFBU
#define SH2_TIMESTAMP_REBASE 0xFAU
#define SH2_TIMESTAMP_REPORT_SIZE 5U
#define BNO085_STARTUP_TIMEOUT_MS 1000U
#define BNO085_GYRO_REQUEST_RETRY_MS 250U
#define BNO085_GYRO_REQUEST_MAX 3U
#define BNO085_GYRO_STALE_MS 100U
#define GYRO_Q9_TO_DPS (57.2957795f / 512.0f)

static uint16_t ReadLE16(const uint8_t *data)
{
  /* 协议字段按小端逐字节读取，兼容不同的主机字节序和对齐要求。 */
  return (uint16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8));
}

static int32_t ReadSignedLE16(const uint8_t *data)
{
  const int32_t value = ReadLE16(data);
  return value < 32768 ? value : value - 65536L;
}

static float ReadQ14(const uint8_t *data)
{
  return (float)ReadSignedLE16(data) / 16384.0f;
}

static bool WaitForInterrupt(const BNO085_SpiPort *port, uint32_t start)
{
  while (port->tick_ms(port->context) - start < BNO085_STARTUP_TIMEOUT_MS)
  {
    if (port->data_ready(port->context))
    {
      return true;
    }
  }
  return false;
}

static BNO085_Result Exchange(BNO085_Device *device, uint8_t feature, uint16_t *rx_length)
{
  const BNO085_SpiPort *port = &device->port;
  const uint16_t feature_packet_size = 21U;
  uint16_t tx_length = SHTP_HEADER_SIZE;
  uint16_t length;
  uint16_t header;

  *rx_length = 0U;
  memset(device->tx, 0, feature_packet_size);
  if (feature != 0U)
  {
    const uint32_t interval = device->report_interval_us;
    device->tx[0] = (uint8_t)feature_packet_size;
    device->tx[2] = SHTP_CHANNEL_CONTROL;
    device->tx[3] = device->control_sequence++;
    device->tx[4] = SH2_SET_FEATURE;
    device->tx[5] = feature;
    device->tx[9] = (uint8_t)interval;
    device->tx[10] = (uint8_t)(interval >> 8);
    device->tx[11] = (uint8_t)(interval >> 16);
    device->tx[12] = (uint8_t)(interval >> 24);
    tx_length = feature_packet_size;
  }

  port->select(port->context, true);
  if (!port->transfer(port->context, device->tx, device->rx, SHTP_HEADER_SIZE))
  {
    goto spi_error;
  }

  header = ReadLE16(device->rx);
  *rx_length = header & (SHTP_CONTINUATION - 1U);
  if (header == 0xFFFFU || *rx_length > sizeof(device->rx) ||
      (*rx_length != 0U && *rx_length < SHTP_HEADER_SIZE))
  {
    port->select(port->context, false);
    return BNO085_PACKET_ERROR;
  }

  /* 包头和包体分两段收发，期间 CS 一直为低。收发长度取两者中的较大值。 */
  length = *rx_length > tx_length ? *rx_length : tx_length;
  if (length > SHTP_HEADER_SIZE &&
      !port->transfer(port->context, device->tx + SHTP_HEADER_SIZE,
                      device->rx + SHTP_HEADER_SIZE, length - SHTP_HEADER_SIZE))
  {
    goto spi_error;
  }
  port->select(port->context, false);
  return BNO085_OK;

spi_error:
  port->select(port->context, false);
  if (port->recover != NULL)
  {
    port->recover(port->context);
  }
  return BNO085_SPI_ERROR;
}

static bool ReadInputReports(BNO085_Device *device, uint16_t length, BNO085_Rotation *rotation)
{
  const uint32_t now = device->port.tick_ms(device->port.context);
  uint16_t offset = SHTP_HEADER_SIZE;
  bool rotation_found = false;

  /* 按完整 SHTP 包解析普通传感器通道的报告。 */
  if (length <= offset || device->rx[2] != SHTP_CHANNEL_REPORTS ||
      (device->rx[1] & (SHTP_CONTINUATION >> 8)) != 0U)
  {
    return false;
  }

  while (offset < length)
  {
    const uint8_t *report = device->rx + offset;
    uint16_t report_length;

    switch (report[0])
    {
      case SH2_TIMESTAMP_REFERENCE:
      case SH2_TIMESTAMP_REBASE:
        report_length = SH2_TIMESTAMP_REPORT_SIZE;
        break;
      case SH2_GYROSCOPE_CALIBRATED:
        report_length = SH2_GYRO_REPORT_SIZE;
        break;
      case SH2_ROTATION_VECTOR:
        report_length = SH2_ROTATION_REPORT_SIZE;
        break;
      default:
        return rotation_found;
    }
    if (report_length > length - offset)
    {
      break;
    }

    if (report[0] == SH2_GYROSCOPE_CALIBRATED)
    {
      device->gyro_received = true;
      device->last_gyro_report_ms = now;
      if (device->gyro_handler != NULL)
      {
        const BNO085_Gyroscope sample = {
          (float)ReadSignedLE16(report + 4U) * GYRO_Q9_TO_DPS,
          (float)ReadSignedLE16(report + 6U) * GYRO_Q9_TO_DPS,
          (float)ReadSignedLE16(report + 8U) * GYRO_Q9_TO_DPS,
          now
        };
        device->gyro_handler(device->gyro_context, &sample);
      }
    }
    else if (report[0] == SH2_ROTATION_VECTOR)
    {
      rotation->x = ReadQ14(report + 4U);
      rotation->y = ReadQ14(report + 6U);
      rotation->z = ReadQ14(report + 8U);
      rotation->w = ReadQ14(report + 10U);
      rotation->accuracy = report[2] & 0x03U;
      rotation_found = true;
    }
    offset += report_length;
  }
  return rotation_found;
}

BNO085_Result BNO085_Init(BNO085_Device *device, const BNO085_SpiPort *port,
                         uint32_t report_interval_us)
{
  if (device == NULL || port == NULL || report_interval_us == 0U ||
      port->transfer == NULL || port->select == NULL || port->reset == NULL ||
      port->data_ready == NULL || port->tick_ms == NULL || port->delay_ms == NULL)
  {
    return BNO085_INVALID_ARGUMENT;
  }

  device->port = *port;
  device->gyro_handler = NULL;
  device->gyro_context = NULL;
  device->report_interval_us = report_interval_us;
  device->last_gyro_report_ms = 0U;
  device->last_gyro_request_ms = 0U;
  device->control_sequence = 0U;
  device->gyro_requests = 0U;
  device->gyro_received = false;
  device->running = false;
  memset(device->tx, 0, sizeof(device->tx));
  return BNO085_OK;
}

void BNO085_SetGyroHandler(BNO085_Device *device, BNO085_GyroHandler handler, void *context)
{
  device->gyro_handler = handler;
  device->gyro_context = context;
  device->gyro_requests = 0U;
}

BNO085_Result BNO085_Start(BNO085_Device *device, BNO085_Rotation *rotation)
{
  BNO085_Result result;
  uint16_t length;
  uint32_t start;
  bool feature_confirmed = false;
  const BNO085_SpiPort *port;

  if (device == NULL || rotation == NULL)
  {
    return BNO085_INVALID_ARGUMENT;
  }
  port = &device->port;
  if (port->transfer == NULL)
  {
    return BNO085_NOT_STARTED;
  }
  device->running = false;
  device->control_sequence = 0U;
  device->gyro_requests = 0U;
  device->gyro_received = false;
  port->select(port->context, false);
  port->reset(port->context, true);
  port->delay_ms(port->context, 10U);
  port->reset(port->context, false);
  port->delay_ms(port->context, 90U);

  start = port->tick_ms(port->context);
  do
  {
    if (!WaitForInterrupt(port, start))
    {
      return BNO085_ADVERTISEMENT_TIMEOUT;
    }
    result = Exchange(device, 0U, &length);
    if (result != BNO085_OK)
    {
      return result;
    }
  } while (length <= SHTP_HEADER_SIZE || device->rx[2] != SHTP_CHANNEL_COMMAND ||
           device->rx[SHTP_HEADER_SIZE] != SHTP_ADVERTISEMENT);

  /* PS0 固定拉高时，在收到启动广播后的下一次 INT 就发送配置命令，
     利用模块进入休眠前的传输机会。 */
  if (!WaitForInterrupt(port, port->tick_ms(port->context)))
  {
    return BNO085_CONFIG_TIMEOUT;
  }
  result = Exchange(device, SH2_ROTATION_VECTOR, &length);
  if (result != BNO085_OK)
  {
    return result;
  }

  start = port->tick_ms(port->context);
  do
  {
    if (!WaitForInterrupt(port, start))
    {
      return feature_confirmed ? BNO085_ROTATION_TIMEOUT : BNO085_FEATURE_RESPONSE_TIMEOUT;
    }
    result = Exchange(device, 0U, &length);
    if (result != BNO085_OK)
    {
      return result;
    }
    if (length >= SHTP_HEADER_SIZE + SH2_FEATURE_RESPONSE_SIZE &&
        device->rx[2] == SHTP_CHANNEL_CONTROL &&
        device->rx[SHTP_HEADER_SIZE] == SH2_GET_FEATURE_RESPONSE &&
        device->rx[SHTP_HEADER_SIZE + 1U] == SH2_ROTATION_VECTOR)
    {
      feature_confirmed = true;
    }
  } while (!ReadInputReports(device, length, rotation));

  device->running = true;
  return BNO085_OK;
}

BNO085_Result BNO085_Poll(BNO085_Device *device, BNO085_Rotation *rotation)
{
  uint8_t feature = 0U;
  uint16_t length;
  BNO085_Result result;

  if (device == NULL || rotation == NULL)
  {
    return BNO085_INVALID_ARGUMENT;
  }
  if (!device->running)
  {
    return BNO085_NOT_STARTED;
  }
  if (!device->port.data_ready(device->port.context))
  {
    return BNO085_NO_DATA;
  }

  if (device->gyro_handler != NULL)
  {
    const uint32_t now = device->port.tick_ms(device->port.context);
    /* 利用姿态上报时的 INT，在同一次全双工传输中发送陀螺仪配置。 */
    if (device->gyro_received && now - device->last_gyro_report_ms < BNO085_GYRO_STALE_MS)
    {
      device->gyro_requests = 0U;
    }
    else if (device->gyro_requests < BNO085_GYRO_REQUEST_MAX &&
             (device->gyro_requests == 0U ||
              now - device->last_gyro_request_ms >= BNO085_GYRO_REQUEST_RETRY_MS))
    {
      feature = SH2_GYROSCOPE_CALIBRATED;
      device->last_gyro_request_ms = now;
      ++device->gyro_requests;
    }
  }

  result = Exchange(device, feature, &length);
  if (result != BNO085_OK)
  {
    return result;
  }
  return ReadInputReports(device, length, rotation) ? BNO085_OK : BNO085_NO_DATA;
}
