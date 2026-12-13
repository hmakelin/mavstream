#pragma once

#include <glib.h>

typedef struct {
  double quaternion[4];
  gboolean initialized;
} MavMadgwick;

void mav_madgwick_reset (MavMadgwick *filter);
gboolean mav_madgwick_initialize (MavMadgwick *filter,
    const double acceleration[3], const double *magnetic);
gboolean mav_madgwick_update (MavMadgwick *filter, const double gyro[3],
    const double *acceleration, const double *magnetic, double beta, double dt);