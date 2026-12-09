#ifndef ATTITUDE_H
#define ATTITUDE_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 本模块只依赖标准 C99 库。移植时加入本头文件和 attitude.c，
 * 使用 GCC 等工具链时，如数学函数需要单独链接，请加上 -lm。
 */
#define ATTITUDE_MIN_HEADING_ACCURACY 2U

typedef struct
{
  float w;
  float x;
  float y;
  float z;
} Attitude_Quaternion;

typedef struct
{
  /* 下列角度均为相对参考姿态的角度，单位为度。 */
  float roll_deg;
  float pitch_deg;
  float yaw_deg;           /* 静止零漂补偿后的航向。 */
  float raw_yaw_deg;       /* 直接由相对四元数计算的航向。 */
  float filtered_yaw_deg;  /* 互补滤波后的航向。 */
  int8_t stationary;      /* 1 静止锁定，0 跟随姿态，-1 近期无有效角速度数据。 */
} Attitude_Estimate;

typedef enum
{
  ATTITUDE_NO_GYRO,
  ATTITUDE_MOVING,
  ATTITUDE_SETTLING,
  ATTITUDE_STILL
} Attitude_Motion;

typedef struct
{
  Attitude_Quaternion reference;
  Attitude_Motion motion;
  uint32_t last_gyro_ms;
  uint32_t quiet_since_ms;
  uint32_t previous_heading_ms;
  float gyro_y_dps;
  float gyro_z_dps;
  float yaw_offset;
  float held_yaw;
  float filtered_yaw;
  float previous_reference_yaw;
  bool reference_valid;
  bool was_stationary;
  bool filter_initialized;
} Attitude_Filter;

/* 每个解算实例先初始化，再设置参考姿态并输入样本。 */
void Attitude_Init(Attitude_Filter *filter);
/* 设置相对姿态的零点并清空航向滤波历史，保留陀螺仪静止检测状态。 */
bool Attitude_SetReference(Attitude_Filter *filter, const Attitude_Quaternion *reference);
/* 输入传感器本体坐标系中的三轴角速度，单位为 °/s，与 Attitude_Update 共用毫秒时钟。 */
void Attitude_UpdateGyro(Attitude_Filter *filter, float x_dps, float y_dps, float z_dps,
                        uint32_t now_ms);
/*
 * 输入从本体坐标系旋转到同一参考坐标系的四元数，顺序为 w、x、y、z。
 * 精度等级为 0～3，达到 ATTITUDE_MIN_HEADING_ACCURACY 才参与航向校正。
 * 返回 true 时 estimate 有效。参考姿态尚未设置或输入四元数无效时返回 false。
 */
bool Attitude_Update(Attitude_Filter *filter, const Attitude_Quaternion *rotation,
                     uint8_t accuracy, uint32_t now_ms, Attitude_Estimate *estimate);

#ifdef __cplusplus
}
#endif

#endif
