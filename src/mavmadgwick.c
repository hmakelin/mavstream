#include "mavmadgwick.h"

#include <math.h>
#include <string.h>

static gboolean
normalize (double *vector, guint count)
{
  double magnitude = 0;
  guint index;
  for (index = 0; index < count; index++) {
    if (!isfinite (vector[index]))
      return FALSE;
    magnitude += vector[index] * vector[index];
  }
  if (!isfinite (magnitude) || magnitude < 1e-24)
    return FALSE;
  magnitude = sqrt (magnitude);
  for (index = 0; index < count; index++)
    vector[index] /= magnitude;
  return TRUE;
}

static void
rotate (const double quaternion[4], const double vector[3], double result[3])
{
  double scalar = quaternion[0], x = quaternion[1], y = quaternion[2], z = quaternion[3];
  result[0] = (1 - 2 * (y * y + z * z)) * vector[0] +
      2 * (x * y - scalar * z) * vector[1] + 2 * (x * z + scalar * y) * vector[2];
  result[1] = 2 * (x * y + scalar * z) * vector[0] +
      (1 - 2 * (x * x + z * z)) * vector[1] + 2 * (y * z - scalar * x) * vector[2];
  result[2] = 2 * (x * z - scalar * y) * vector[0] +
      2 * (y * z + scalar * x) * vector[1] + (1 - 2 * (x * x + y * y)) * vector[2];
}

void
mav_madgwick_reset (MavMadgwick *filter)
{
  memset (filter, 0, sizeof *filter);
  filter->quaternion[0] = 1;
}

gboolean
mav_madgwick_initialize (MavMadgwick *filter, const double acceleration[3],
    const double *magnetic)
{
  double accel[3], mag[3], earth[3];
  double roll, pitch, yaw = 0, cr, sr, cp, sp, cy, sy;
  memcpy (accel, acceleration, sizeof accel);
  if (!normalize (accel, 3))
    return FALSE;
  roll = atan2 (-accel[1], -accel[2]);
  pitch = atan2 (accel[0], hypot (accel[1], accel[2]));
  cr = cos (roll / 2); sr = sin (roll / 2);
  cp = cos (pitch / 2); sp = sin (pitch / 2);
  filter->quaternion[0] = cr * cp;
  filter->quaternion[1] = sr * cp;
  filter->quaternion[2] = cr * sp;
  filter->quaternion[3] = -sr * sp;
  if (magnetic != NULL) {
    memcpy (mag, magnetic, sizeof mag);
    if (normalize (mag, 3)) {
      rotate (filter->quaternion, mag, earth);
      if (hypot (earth[0], earth[1]) > 1e-12)
        yaw = -atan2 (earth[1], earth[0]);
    }
  }
  cy = cos (yaw / 2); sy = sin (yaw / 2);
  filter->quaternion[0] = cr * cp * cy + sr * sp * sy;
  filter->quaternion[1] = sr * cp * cy - cr * sp * sy;
  filter->quaternion[2] = cr * sp * cy + sr * cp * sy;
  filter->quaternion[3] = cr * cp * sy - sr * sp * cy;
  filter->initialized = TRUE;
  return TRUE;
}

static void
add_gradient (const double quaternion[4], const double measured[3],
    const double reference[3], double gradient[4])
{
  double scalar = quaternion[0], x = quaternion[1], y = quaternion[2], z = quaternion[3];
  double vx = measured[0], vy = measured[1], vz = measured[2];
  double predicted[3], error[3];
  double jacobian[3][4] = {
    {2 * (-z * vy + y * vz), 2 * (y * vy + z * vz),
      -4 * y * vx + 2 * x * vy + 2 * scalar * vz,
      -4 * z * vx - 2 * scalar * vy + 2 * x * vz},
    {2 * (z * vx - x * vz), 2 * y * vx - 4 * x * vy - 2 * scalar * vz,
      2 * (x * vx + z * vz), 2 * scalar * vx - 4 * z * vy + 2 * y * vz},
    {2 * (-y * vx + x * vy), 2 * z * vx + 2 * scalar * vy - 4 * x * vz,
      -2 * scalar * vx + 2 * z * vy - 4 * y * vz, 2 * (x * vx + y * vy)}
  };
  guint row, column;
  rotate (quaternion, measured, predicted);
  for (row = 0; row < 3; row++)
    error[row] = predicted[row] - reference[row];
  for (column = 0; column < 4; column++)
    for (row = 0; row < 3; row++)
      gradient[column] += jacobian[row][column] * error[row];
}

gboolean
mav_madgwick_update (MavMadgwick *filter, const double gyro[3],
    const double *acceleration, const double *magnetic, double beta, double dt)
{
  double accel[3], mag[3], earth[3], reference[3], gradient[4] = {0};
  double derivative[4], next[4];
  double *quat = filter->quaternion;
  guint index;

  if (!filter->initialized || !isfinite (dt) || dt <= 0 || !isfinite (beta) || beta < 0)
    return FALSE;
  for (index = 0; index < 3; index++)
    if (!isfinite (gyro[index]))
      return FALSE;
  derivative[0] = -0.5 * (quat[1] * gyro[0] + quat[2] * gyro[1] + quat[3] * gyro[2]);
  derivative[1] = 0.5 * (quat[0] * gyro[0] + quat[2] * gyro[2] - quat[3] * gyro[1]);
  derivative[2] = 0.5 * (quat[0] * gyro[1] - quat[1] * gyro[2] + quat[3] * gyro[0]);
  derivative[3] = 0.5 * (quat[0] * gyro[2] + quat[1] * gyro[1] - quat[2] * gyro[0]);
  if (acceleration != NULL) {
    memcpy (accel, acceleration, sizeof accel);
    if (normalize (accel, 3)) {
      reference[0] = 0; reference[1] = 0; reference[2] = -1;
      add_gradient (quat, accel, reference, gradient);
      if (magnetic != NULL) {
        memcpy (mag, magnetic, sizeof mag);
        if (normalize (mag, 3)) {
          rotate (quat, mag, earth);
          reference[0] = hypot (earth[0], earth[1]);
          reference[1] = 0;
          reference[2] = earth[2];
          add_gradient (quat, mag, reference, gradient);
        }
      }
    }
  }
  if (normalize (gradient, 4))
    for (index = 0; index < 4; index++)
      derivative[index] -= beta * gradient[index];
  for (index = 0; index < 4; index++)
    next[index] = quat[index] + derivative[index] * dt;
  if (!normalize (next, 4))
    return FALSE;
  memcpy (quat, next, sizeof next);
  return TRUE;
}