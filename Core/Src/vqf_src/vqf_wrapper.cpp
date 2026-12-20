#include "vqf_wrapper.h"

static VQF filter(MAIN_PERIOD);
static bool useMag = false;

void VQF_Init(void)
{
  filter.resetState();
  useMag = false;
}

void VQF_UpdateIMU(float gx, float gy, float gz, float ax, float ay, float az)
{
  if(!isfinite(gx) || !isfinite(gy) || !isfinite(gz) || !isfinite(ax) || !isfinite(ay) || !isfinite(az))
    return;

  const vqf_real_t gyro[3] = {gx, gy, gz};
  const vqf_real_t accel[3] = {ax, ay, az};
  filter.update(gyro, accel);
  useMag = false;
}

void VQF_Update(float gx, float gy, float gz, float ax, float ay, float az, float mx, float my, float mz)
{
  if(!isfinite(gx) || !isfinite(gy) || !isfinite(gz) || !isfinite(ax) || !isfinite(ay) || !isfinite(az))
    return;

  if(!isfinite(mx) || !isfinite(my) || !isfinite(mz) || (mx == 0.0f && my == 0.0f && mz == 0.0f))
  {
    VQF_UpdateIMU(gx, gy, gz, ax, ay, az);
    return;
  }

  const vqf_real_t gyro[3] = {gx, gy, gz};
  const vqf_real_t accel[3] = {ax, ay, az};
  const vqf_real_t mag[3] = {mx, my, mz};
  filter.update(gyro, accel, mag);
  useMag = true;
}

void VQF_ComputeAngles(float *pitch, float *roll, float *yaw)
{
  if(pitch == NULL || roll == NULL || yaw == NULL)
    return;

  vqf_real_t q[4];
  if(useMag)
    filter.getQuat9D(q);
  else
    filter.getQuat6D(q);

  *pitch = atan2f(2.0f * (q[0] * q[1] + q[2] * q[3]), q[0] * q[0] - q[1] * q[1] - q[2] * q[2] + q[3] * q[3]) * RAD_TO_DEG;
  float sinRoll = 2.0f * (q[0] * q[2] - q[3] * q[1]);
  *roll = asinf(fminf(1.0f, fmaxf(-1.0f, sinRoll))) * RAD_TO_DEG;
  *yaw = -atan2f(2.0f * (q[0] * q[3] + q[1] * q[2]), q[0] * q[0] + q[1] * q[1] - q[2] * q[2] - q[3] * q[3]) * RAD_TO_DEG;
}
