#include "attitude.h"

#include <math.h>

/* 静止检测使用进入和退出两个角速度阈值，避免在阈值附近反复切换。 */
#define GYRO_STALE_MS 100U
#define STILL_TIME_MS 500U
#define STILL_ENTER_DPS 0.5f
#define STILL_EXIT_DPS 0.8f
#define YAW_CORRECTION_TIME_S 1.0f
#define MIN_PITCH_COS_SQUARED 0.04f
#define RADIANS_TO_DEGREES 57.2957795f

static float WrapYaw(float yaw)
{
  if (yaw > 540.0f || yaw < -540.0f)
  {
    yaw = fmodf(yaw, 360.0f);
  }
  if (yaw > 180.0f)
  {
    yaw -= 360.0f;
  }
  if (yaw < -180.0f)
  {
    yaw += 360.0f;
  }
  return yaw;
}

static float StabilizeYaw(Attitude_Filter *filter, float raw_yaw, bool stationary)
{
  float yaw = WrapYaw(raw_yaw - filter->yaw_offset);

  if (stationary)
  {
    if (!filter->was_stationary)
    {
      filter->held_yaw = yaw;
    }
    /* 保留进入静止时的航向，将静止期间的航向变化累积为补偿量。 */
    filter->yaw_offset = WrapYaw(raw_yaw - filter->held_yaw);
    yaw = filter->held_yaw;
  }
  filter->was_stationary = stationary;
  return yaw;
}

static float FilterYaw(Attitude_Filter *filter, float reference_yaw, float yaw_rate,
                       uint32_t now, bool stationary, bool gyro_usable, uint8_t accuracy)
{
  const uint32_t elapsed = now - filter->previous_heading_ms;

  if (!filter->filter_initialized)
  {
    filter->filtered_yaw = reference_yaw;
    filter->filter_initialized = true;
  }
  else if (!stationary)
  {
    if (!gyro_usable || elapsed >= GYRO_STALE_MS)
    {
      /* 陀螺仪数据中断或接近欧拉角奇异点时，用参考航向的变化量继续跟踪。 */
      const float delta = WrapYaw(reference_yaw - filter->previous_reference_yaw);
      filter->filtered_yaw = WrapYaw(filter->filtered_yaw + delta);
    }
    else if (elapsed != 0U)
    {
      const float dt = (float)elapsed * 0.001f;
      /* 用角速度预测航向，再用精度达标的参考航向缓慢校正。 */
      filter->filtered_yaw = WrapYaw(filter->filtered_yaw + yaw_rate * dt);
      if (accuracy >= ATTITUDE_MIN_HEADING_ACCURACY)
      {
        const float gain = dt / (YAW_CORRECTION_TIME_S + dt);
        const float error = WrapYaw(reference_yaw - filter->filtered_yaw);
        filter->filtered_yaw = WrapYaw(filter->filtered_yaw + gain * error);
      }
    }
  }
  filter->previous_heading_ms = now;
  filter->previous_reference_yaw = reference_yaw;
  return filter->filtered_yaw;
}

void Attitude_Init(Attitude_Filter *filter)
{
  *filter = (Attitude_Filter){0};
}

bool Attitude_SetReference(Attitude_Filter *filter, const Attitude_Quaternion *reference)
{
  const float norm_squared = reference->w * reference->w + reference->x * reference->x +
                             reference->y * reference->y + reference->z * reference->z;

  if (!(norm_squared > 0.0f) || !isfinite(norm_squared))
  {
    return false;
  }
  filter->reference = *reference;
  filter->reference_valid = true;
  filter->yaw_offset = 0.0f;
  filter->was_stationary = false;
  filter->filter_initialized = false;
  return true;
}

void Attitude_UpdateGyro(Attitude_Filter *filter, float x, float y, float z, uint32_t now)
{
  const float rate_squared = x * x + y * y + z * z;
  float limit;

  if (!isfinite(rate_squared))
  {
    filter->motion = ATTITUDE_NO_GYRO;
    return;
  }
  if (now - filter->last_gyro_ms >= GYRO_STALE_MS)
  {
    filter->motion = ATTITUDE_MOVING;
  }
  filter->last_gyro_ms = now;
  filter->gyro_y_dps = y;
  filter->gyro_z_dps = z;

  limit = filter->motion == ATTITUDE_STILL ? STILL_EXIT_DPS : STILL_ENTER_DPS;
  if (rate_squared >= limit * limit)
  {
    filter->motion = ATTITUDE_MOVING;
  }
  else if (filter->motion != ATTITUDE_STILL)
  {
    if (filter->motion != ATTITUDE_SETTLING)
    {
      filter->quiet_since_ms = now;
      filter->motion = ATTITUDE_SETTLING;
    }
    else if (now - filter->quiet_since_ms >= STILL_TIME_MS)
    {
      filter->motion = ATTITUDE_STILL;
    }
  }
}

bool Attitude_Update(Attitude_Filter *filter, const Attitude_Quaternion *rotation,
                     uint8_t accuracy, uint32_t now, Attitude_Estimate *estimate)
{
  const Attitude_Quaternion *ref = &filter->reference;
  /* 相对四元数由参考四元数的共轭乘以当前四元数得到。 */
  const float w = ref->w * rotation->w + ref->x * rotation->x +
                  ref->y * rotation->y + ref->z * rotation->z;
  const float x = ref->w * rotation->x - ref->x * rotation->w -
                  ref->y * rotation->z + ref->z * rotation->y;
  const float y = ref->w * rotation->y + ref->x * rotation->z -
                  ref->y * rotation->w - ref->z * rotation->x;
  const float z = ref->w * rotation->z - ref->x * rotation->y +
                  ref->y * rotation->x - ref->z * rotation->w;
  const float norm_squared = w * w + x * x + y * y + z * z;
  const float roll_num = 2.0f * (w * x + y * z);
  const float roll_denom = norm_squared - 2.0f * (x * x + y * y);
  float pitch_sine;
  float cos_pitch_squared;
  float yaw_rate = 0.0f;
  bool gyro_usable;
  bool stationary;

  if (!filter->reference_valid || !(norm_squared > 0.0f) || !isfinite(norm_squared))
  {
    return false;
  }
  pitch_sine = 2.0f * (w * y - z * x) / norm_squared;
  if (pitch_sine > 1.0f)
  {
    pitch_sine = 1.0f;
  }
  else if (pitch_sine < -1.0f)
  {
    pitch_sine = -1.0f;
  }
  estimate->roll_deg = atan2f(roll_num, roll_denom) * RADIANS_TO_DEGREES;
  estimate->pitch_deg = asinf(pitch_sine) * RADIANS_TO_DEGREES;
  estimate->raw_yaw_deg = atan2f(2.0f * (w * z + x * y),
                                  norm_squared - 2.0f * (y * y + z * z)) * RADIANS_TO_DEGREES;

  estimate->stationary = -1;
  if (filter->motion != ATTITUDE_NO_GYRO && now - filter->last_gyro_ms < GYRO_STALE_MS)
  {
    estimate->stationary = filter->motion == ATTITUDE_STILL;
  }
  stationary = estimate->stationary == 1;
  estimate->yaw_deg = StabilizeYaw(filter, estimate->raw_yaw_deg, stationary);

  cos_pitch_squared = 1.0f - pitch_sine * pitch_sine;
  gyro_usable = estimate->stationary >= 0 && cos_pitch_squared >= MIN_PITCH_COS_SQUARED;
  if (gyro_usable)
  {
    /* 模块倾斜时，ZYX 欧拉角的航向角速度由本体 Y、Z 轴角速度共同决定。 */
    yaw_rate = (roll_num * filter->gyro_y_dps + roll_denom * filter->gyro_z_dps) /
               (norm_squared * cos_pitch_squared);
    gyro_usable = isfinite(yaw_rate);
  }
  estimate->filtered_yaw_deg = FilterYaw(filter, estimate->yaw_deg, yaw_rate, now,
                                         stationary, gyro_usable, accuracy);
  return true;
}
