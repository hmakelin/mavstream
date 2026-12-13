#include "mavmadgwick.h"

#include <float.h>
#include <math.h>
#include <string.h>

static const double level_accel[3] = { 0, 0, -1 };
static const double north_mag[3] = { 1, 0, 0 };
static const double zero_vector[3] = { 0, 0, 0 };

static void
assert_quaternion (const MavMadgwick *filter, const double expected[4],
    double tolerance)
{
  double dot = 0, norm = 0;
  guint index;

  g_assert_true (filter->initialized);
  for (index = 0; index < 4; index++) {
    g_assert_true (isfinite (filter->quaternion[index]));
    dot += filter->quaternion[index] * expected[index];
    norm += filter->quaternion[index] * filter->quaternion[index];
  }
  g_assert_cmpfloat (fabs (norm - 1), <, 1e-12);
  g_assert_cmpfloat (fabs (fabs (dot) - 1), <, tolerance);
}

static void
assert_same_state (const MavMadgwick *actual, const MavMadgwick *expected)
{
  guint index;

  g_assert_cmpint (actual->initialized, ==, expected->initialized);
  for (index = 0; index < 4; index++)
    g_assert_cmpfloat (actual->quaternion[index], ==, expected->quaternion[index]);
}

static void
test_reset_and_level (void)
{
  MavMadgwick filter;
  const double identity[4] = { 1, 0, 0, 0 };
  const double scaled_accel[3] = { 0, 0, -9.81 };
  const double scaled_mag[3] = { 3, 0, 0 };

  memset (&filter, 0xff, sizeof filter);
  mav_madgwick_reset (&filter);
  g_assert_false (filter.initialized);
  g_assert_cmpfloat (filter.quaternion[0], ==, 1);
  g_assert_cmpfloat (filter.quaternion[1], ==, 0);
  g_assert_cmpfloat (filter.quaternion[2], ==, 0);
  g_assert_cmpfloat (filter.quaternion[3], ==, 0);
  g_assert_true (mav_madgwick_initialize (&filter, scaled_accel, scaled_mag));
  assert_quaternion (&filter, identity, 1e-12);
}

static void
test_initialization_orientation (void)
{
  MavMadgwick filter;
  const double east_mag[3] = { 0, -1, 0 };
  const double tilted_accel[3] = { 0, -1, 0 };
  const double tilted_mag[3] = { 0, 0, 1 };
  const double pitched_accel[3] = { 0.5, 0, -0.8660254037844386 };
  const double west_mag[3] = { 0, 1, 0 };
  const double yaw_90[4] = { G_SQRT2 / 2, 0, 0, G_SQRT2 / 2 };
  const double roll_yaw_90[4] = { 0.5, 0.5, 0.5, 0.5 };
  const double tilted_no_mag[4] = { G_SQRT2 / 2, G_SQRT2 / 2, 0, 0 };
  const double pitch_west[4] = {
    cos (G_PI / 12) * G_SQRT2 / 2, sin (G_PI / 12) * G_SQRT2 / 2,
    sin (G_PI / 12) * G_SQRT2 / 2, -cos (G_PI / 12) * G_SQRT2 / 2
  };

  mav_madgwick_reset (&filter);
  g_assert_true (mav_madgwick_initialize (&filter, level_accel, east_mag));
  assert_quaternion (&filter, yaw_90, 1e-12);
  g_assert_true (mav_madgwick_initialize (&filter, tilted_accel, tilted_mag));
  assert_quaternion (&filter, roll_yaw_90, 1e-12);
  g_assert_true (mav_madgwick_initialize (&filter, tilted_accel, NULL));
  assert_quaternion (&filter, tilted_no_mag, 1e-12);
  g_assert_true (mav_madgwick_initialize (&filter, pitched_accel, west_mag));
  assert_quaternion (&filter, pitch_west, 1e-12);
}

static void
test_initialization_invalid (void)
{
  MavMadgwick filter, before;
  const double invalid[][3] = {
    { 0, 0, 0 }, { NAN, 0, -1 }, { 0, INFINITY, -1 },
    { DBL_MAX, DBL_MAX, 0 }, { 1e-13, 0, 0 }
  };
  const double identity[4] = { 1, 0, 0, 0 };
  const double vertical_mag[3] = { 0, 0, 1 };
  guint index;

  mav_madgwick_reset (&filter);
  before = filter;
  for (index = 0; index < G_N_ELEMENTS (invalid); index++) {
    g_assert_false (mav_madgwick_initialize (&filter, invalid[index], north_mag));
    assert_same_state (&filter, &before);
  }
  for (index = 0; index < G_N_ELEMENTS (invalid); index++) {
    g_assert_true (mav_madgwick_initialize (&filter, level_accel, invalid[index]));
    assert_quaternion (&filter, identity, 1e-12);
  }
  g_assert_true (mav_madgwick_initialize (&filter, level_accel, vertical_mag));
  assert_quaternion (&filter, identity, 1e-12);
}

static void
test_gyro_yaw (void)
{
  MavMadgwick filter;
  const double gyro[3] = { 0, 0, G_PI / 2 };
  const double yaw_90[4] = { G_SQRT2 / 2, 0, 0, G_SQRT2 / 2 };
  guint index;

  mav_madgwick_reset (&filter);
  g_assert_true (mav_madgwick_initialize (&filter, level_accel, north_mag));
  for (index = 0; index < 1000; index++)
    g_assert_true (mav_madgwick_update (&filter, gyro, level_accel, north_mag,
        0, 0.001));
  assert_quaternion (&filter, yaw_90, 1e-12);
  g_assert_cmpfloat (filter.quaternion[3], >, 0);
}

static void
test_correction_convergence (void)
{
  MavMadgwick filter;
  const double identity[4] = { 1, 0, 0, 0 };
  guint index;

  mav_madgwick_reset (&filter);
  g_assert_true (mav_madgwick_initialize (&filter, level_accel, north_mag));
  filter.quaternion[0] = cos (0.25) * cos (0.3);
  filter.quaternion[1] = sin (0.25) * cos (0.3);
  filter.quaternion[2] = sin (0.25) * sin (0.3);
  filter.quaternion[3] = cos (0.25) * sin (0.3);
  for (index = 0; index < 5000; index++) {
    g_assert_true (mav_madgwick_update (&filter, zero_vector, level_accel,
        north_mag, 0.15, 0.01));
    if (index % 100 == 0) {
      double norm = 0;
      guint component;
      for (component = 0; component < 4; component++)
        norm += filter.quaternion[component] * filter.quaternion[component];
      g_assert_cmpfloat (fabs (norm - 1), <, 1e-12);
    }
  }
  assert_quaternion (&filter, identity, 1e-5);
}

static void
test_no_magnetometer (void)
{
  MavMadgwick filter;
  const double yaw[4] = { cos (0.3), 0, 0, sin (0.3) };
  guint index;

  mav_madgwick_reset (&filter);
  g_assert_true (mav_madgwick_initialize (&filter, level_accel, NULL));
  filter.quaternion[0] = cos (0.25) * cos (0.3);
  filter.quaternion[1] = sin (0.25) * cos (0.3);
  filter.quaternion[2] = sin (0.25) * sin (0.3);
  filter.quaternion[3] = cos (0.25) * sin (0.3);
  for (index = 0; index < 5000; index++)
    g_assert_true (mav_madgwick_update (&filter, zero_vector, level_accel,
        NULL, 0.15, 0.01));
  assert_quaternion (&filter, yaw, 1e-5);
}

static void
test_invalid_updates (void)
{
  MavMadgwick filter, before;
  const double bad_gyro[][3] = { { NAN, 0, 0 }, { 0, INFINITY, 0 },
    { 0, 0, -INFINITY } };
  const double bad_dt[] = { 0, -1, NAN, INFINITY, -INFINITY };
  const double bad_beta[] = { -1, NAN, INFINITY, -INFINITY };
  const double huge_gyro[3] = { DBL_MAX, DBL_MAX, DBL_MAX };
  guint index;

  mav_madgwick_reset (&filter);
  before = filter;
  g_assert_false (mav_madgwick_update (&filter, zero_vector, level_accel,
      north_mag, 0.1, 0.01));
  assert_same_state (&filter, &before);
  g_assert_true (mav_madgwick_initialize (&filter, level_accel, north_mag));
  before = filter;
  for (index = 0; index < G_N_ELEMENTS (bad_dt); index++) {
    g_assert_false (mav_madgwick_update (&filter, zero_vector, level_accel,
        north_mag, 0.1, bad_dt[index]));
    assert_same_state (&filter, &before);
  }
  for (index = 0; index < G_N_ELEMENTS (bad_beta); index++) {
    g_assert_false (mav_madgwick_update (&filter, zero_vector, level_accel,
        north_mag, bad_beta[index], 0.01));
    assert_same_state (&filter, &before);
  }
  for (index = 0; index < G_N_ELEMENTS (bad_gyro); index++) {
    g_assert_false (mav_madgwick_update (&filter, bad_gyro[index], level_accel,
        north_mag, 0.1, 0.01));
    assert_same_state (&filter, &before);
  }
  g_assert_false (mav_madgwick_update (&filter, huge_gyro, NULL, NULL, 0, 2));
  assert_same_state (&filter, &before);
}

static void
test_invalid_measurement_fallback (void)
{
  MavMadgwick initial, expected, actual;
  const double gyro[3] = { 0.1, -0.2, 0.3 };
  const double invalid[][3] = { { 0, 0, 0 }, { NAN, 0, 0 },
    { 0, INFINITY, 0 }, { DBL_MAX, DBL_MAX, 0 } };
  guint index;

  mav_madgwick_reset (&initial);
  g_assert_true (mav_madgwick_initialize (&initial, level_accel, north_mag));
  initial.quaternion[0] = cos (0.2);
  initial.quaternion[1] = sin (0.2);
  expected = initial;
  g_assert_true (mav_madgwick_update (&expected, gyro, NULL, north_mag, 0.1, 0.01));
  for (index = 0; index < G_N_ELEMENTS (invalid); index++) {
    actual = initial;
    g_assert_true (mav_madgwick_update (&actual, gyro, invalid[index], north_mag,
        0.1, 0.01));
    assert_same_state (&actual, &expected);
  }
  expected = initial;
  g_assert_true (mav_madgwick_update (&expected, gyro, level_accel, NULL, 0.1, 0.01));
  for (index = 0; index < G_N_ELEMENTS (invalid); index++) {
    actual = initial;
    g_assert_true (mav_madgwick_update (&actual, gyro, level_accel, invalid[index],
        0.1, 0.01));
    assert_same_state (&actual, &expected);
  }
}

int
main (int argc, char **argv)
{
  g_test_init (&argc, &argv, NULL);
  g_test_add_func ("/mavmadgwick/reset-level", test_reset_and_level);
  g_test_add_func ("/mavmadgwick/initialization-orientation", test_initialization_orientation);
  g_test_add_func ("/mavmadgwick/initialization-invalid", test_initialization_invalid);
  g_test_add_func ("/mavmadgwick/gyro-yaw", test_gyro_yaw);
  g_test_add_func ("/mavmadgwick/correction-convergence", test_correction_convergence);
  g_test_add_func ("/mavmadgwick/no-magnetometer", test_no_magnetometer);
  g_test_add_func ("/mavmadgwick/invalid-updates", test_invalid_updates);
  g_test_add_func ("/mavmadgwick/invalid-measurement-fallback", test_invalid_measurement_fallback);
  return g_test_run ();
}