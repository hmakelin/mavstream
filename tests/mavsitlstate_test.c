#include "mavsitlstate.h"
#include "gstmavframeparser.h"

#include <math.h>
#include <string.h>

static void
put_u32 (guint8 *data, guint32 value)
{
  data[0] = value; data[1] = value >> 8; data[2] = value >> 16; data[3] = value >> 24;
}

static void
put_u64 (guint8 *data, guint64 value)
{
  put_u32 (data, (guint32) value);
  put_u32 (data + 4, (guint32) (value >> 32));
}

static void
put_float (guint8 *data, float value)
{
  guint32 bits;
  memcpy (&bits, &value, sizeof (bits));
  put_u32 (data, bits);
}

static GstBuffer *
frame (guint message, const guint8 *payload, guint length, gboolean v2,
    guint system, guint component)
{
  guint8 bytes[280] = { 0 }, extra;
  guint header = v2 ? 10 : 6;
  guint16 crc;
  bytes[0] = v2 ? 0xfd : 0xfe; bytes[1] = length;
  bytes[v2 ? 5 : 3] = system; bytes[v2 ? 6 : 4] = component;
  bytes[v2 ? 7 : 5] = message;
  memcpy (bytes + header, payload, length);
  g_assert_true (gst_mav_frame_parser_lookup_crc_extra (message, &extra));
  crc = gst_mav_frame_parser_crc_calculate (bytes + 1, header - 1 + length);
  crc = gst_mav_frame_parser_crc_accumulate (crc, extra);
  bytes[header + length] = crc; bytes[header + length + 1] = crc >> 8;
  return gst_buffer_new_memdup (bytes, header + length + 2);
}

static gboolean
push (MavSitlState *state, guint message, guint8 *payload, guint length,
    gboolean v2, guint system, guint component, gint64 time)
{
  GstBuffer *buffer = frame (message, payload, length, v2, system, component);
  gboolean result = mav_sitl_state_push (state, buffer, time);
  gst_buffer_unref (buffer);
  return result;
}

static void
fill_imu (guint8 *payload, guint64 source_time, float altitude, guint flags, guint id)
{
  memset (payload, 0, 63);
  put_u64 (payload, source_time);
  put_float (payload + 8, 1);
  put_float (payload + 12, 2);
  put_float (payload + 16, -9.8f);
  put_float (payload + 20, 0.1f);
  put_float (payload + 24, 0.2f);
  put_float (payload + 28, 0.3f);
  put_float (payload + 52, altitude);
  payload[60] = flags;
  payload[61] = flags >> 8;
  payload[62] = id;
}

static void
fill_position (guint8 *payload, guint32 source_time, gint32 latitude,
    gint32 longitude, gint32 altitude)
{
  memset (payload, 0, 28);
  put_u32 (payload, source_time);
  put_u32 (payload + 4, (guint32) latitude);
  put_u32 (payload + 8, (guint32) longitude);
  put_u32 (payload + 12, (guint32) altitude);
  payload[20] = 123;
  payload[22] = 0x38;
  payload[23] = 0xff;
  payload[24] = 0x10;
  payload[25] = 0x27;
}

static void
fill_attitude (guint8 *payload)
{
  memset (payload, 0, 32);
  put_float (payload + 4, 2);
}

static double
json_number (const gchar *json, const gchar *key, guint array_index)
{
  const gchar *cursor = strstr (json, key);
  gchar *end;
  guint index;
  double result;
  g_assert_nonnull (cursor);
  cursor = strchr (cursor, ':') + 1;
  if (*cursor == '[') {
    cursor++;
    for (index = 0; index < array_index; index++) {
      cursor = strchr (cursor, ',');
      g_assert_nonnull (cursor);
      cursor++;
    }
  }
  result = g_ascii_strtod (cursor, &end);
  g_assert_true (cursor != end);
  return result;
}

static gboolean
get_json (MavSitlState *state, gint64 time, GString *json, gboolean *degraded)
{
  g_string_truncate (json, 0);
  return mav_sitl_state_json (state, time, json, degraded);
}

static void
test_validation_and_sources (void)
{
  MavSitlConfig config = { .imu_id = 256, .stationary_fallback = TRUE,
    .trust_position_alt = TRUE, .trust_horizontal_velocity = TRUE };
  MavSitlState *state = mav_sitl_state_new (&config);
  guint8 imu[63], position[28], attitude[32], byte;
  GstBuffer *buffer;
  GString *json = g_string_new ("unchanged");
  gboolean degraded;
  fill_imu (imu, 1, 100, 0x83f, 4);
  fill_position (position, 1, 100, 200, 300);
  fill_attitude (attitude);

  buffer = frame (105, imu, 63, TRUE, 1, 2);
  gst_buffer_extract (buffer, 12, &byte, 1); byte ^= 1;
  gst_buffer_fill (buffer, 12, &byte, 1);
  g_assert_false (mav_sitl_state_push (state, buffer, 1));
  gst_buffer_unref (buffer);
  buffer = frame (105, imu, 63, TRUE, 1, 2);
  gst_buffer_resize (buffer, 0, gst_buffer_get_size (buffer) - 1);
  g_assert_false (mav_sitl_state_push (state, buffer, 1));
  gst_buffer_unref (buffer);
  buffer = frame (105, imu, 63, TRUE, 1, 2);
  byte = 2; gst_buffer_fill (buffer, 2, &byte, 1);
  g_assert_false (mav_sitl_state_push (state, buffer, 1));
  gst_buffer_unref (buffer);
  buffer = gst_buffer_new_allocate (NULL, 9, NULL);
  byte = 0xfd; gst_buffer_fill (buffer, 0, &byte, 1);
  g_assert_false (mav_sitl_state_push (state, buffer, 1));
  gst_buffer_unref (buffer);
  g_assert_false (push (state, 105, imu, 63, TRUE, 0, 2, 1));
  g_assert_true (push (state, 105, imu, 63, TRUE, 3, 2, 1));
  g_assert_false (push (state, 105, imu, 63, TRUE, 1, 2, 2));
  imu[62] = 5;
  g_assert_false (push (state, 105, imu, 63, TRUE, 3, 2, 2));
  g_assert_true (push (state, 33, position, 28, FALSE, 4, 5, 1));
  g_assert_false (push (state, 33, position, 28, FALSE, 4, 6, 2));
  g_assert_true (push (state, 31, attitude, 8, TRUE, 6, 7, 1));
  g_assert_false (push (state, 31, attitude, 8, TRUE, 7, 7, 2));
  g_assert_true (mav_sitl_state_json (state, 1, json, &degraded));
  g_assert_true (g_str_has_prefix (json->str, "unchanged{"));
  mav_sitl_state_reset (state);
  g_string_assign (json, "unchanged");
  g_assert_false (mav_sitl_state_json (state, 1, json, &degraded));
  g_assert_cmpstr (json->str, ==, "unchanged");
  g_assert_true (push (state, 105, imu, 63, TRUE, 1, 2, 1));
  buffer = frame (105, imu, 63, TRUE, 3, 2);
  GST_BUFFER_FLAG_SET (buffer, GST_BUFFER_FLAG_DISCONT);
  g_assert_true (mav_sitl_state_push (state, buffer, 2));
  gst_buffer_unref (buffer);
  g_assert_false (mav_sitl_state_json (state, 2, json, NULL));
  g_string_free (json, TRUE);
  mav_sitl_state_free (state);

  config.imu_system = 9; config.imu_component = 10; config.imu_id = 0;
  state = mav_sitl_state_new (&config);
  fill_imu (imu, 1, 0, 0x3f, 1);
  g_assert_false (push (state, 105, imu, 63, TRUE, 9, 10, 1));
  imu[62] = 0;
  g_assert_false (push (state, 105, imu, 63, TRUE, 8, 10, 1));
  g_assert_false (push (state, 105, imu, 63, TRUE, 9, 11, 1));
  g_assert_true (push (state, 105, imu, 62, FALSE, 9, 10, 1));
  mav_sitl_state_free (state);
  config.imu_id = 257;
  g_assert_null (mav_sitl_state_new (&config));
  config.imu_id = 0; config.vertical_tau_s = NAN;
  g_assert_null (mav_sitl_state_new (&config));
}

static void
test_position_estimates (void)
{
  MavSitlConfig config = { .imu_id = 256, .max_age_ms = 10000,
    .vertical_tau_s = 1, .max_climb_mps = 5, .trust_position_alt = TRUE };
  MavSitlState *state = mav_sitl_state_new (&config);
  guint8 imu[63], position[28], attitude[32];
  GString *json = g_string_new (NULL);
  gboolean degraded;
  fill_imu (imu, 1000000, 100, 0x3f, 0);
  fill_attitude (attitude);
  fill_position (position, 1000, 0, 1799999900, 100000);
  g_assert_true (push (state, 105, imu, 63, TRUE, 1, 1, 1000000));
  g_assert_true (push (state, 31, attitude, 8, TRUE, 1, 1, 1000000));
  g_assert_true (push (state, 33, position, 28, TRUE, 1, 1, 1000000));
  g_assert_false (get_json (state, 1000000, json, &degraded));
  fill_position (position, 2000, 90, -1799999900, 102000);
  g_assert_true (push (state, 33, position, 28, TRUE, 1, 1, 2000000));
  g_assert_true (get_json (state, 2000000, json, &degraded));
  g_assert_false (degraded);
  g_assert_cmpfloat_with_epsilon (json_number (json->str, "\"velocity\"", 0), 1.00075, 0.01);
  g_assert_cmpfloat_with_epsilon (json_number (json->str, "\"velocity\"", 1), 2.2239, 0.01);
  g_assert_cmpfloat_with_epsilon (json_number (json->str, "\"velocity\"", 2), -2, 0.001);
  fill_position (position, 2000, 90, -1799999900, 102000);
  g_assert_true (push (state, 33, position, 28, TRUE, 1, 1, 2500000));
  fill_position (position, 3000, 180, -1799999800, 103000);
  g_assert_true (push (state, 33, position, 28, TRUE, 1, 1, 3000000));
  g_assert_true (get_json (state, 3000000, json, &degraded));
  g_assert_cmpfloat_with_epsilon (json_number (json->str, "\"velocity\"", 2), -1.5, 0.001);
  fill_position (position, 4000, 270, -1799999700, 500000);
  g_assert_true (push (state, 33, position, 28, TRUE, 1, 1, 4000000));
  g_assert_false (get_json (state, 4000000, json, &degraded));
  fill_position (position, 5000, 360, -1799999600, 501000);
  g_assert_true (push (state, 33, position, 28, TRUE, 1, 1, 5000000));
  g_assert_true (get_json (state, 5000000, json, &degraded));
  g_assert_cmpfloat_with_epsilon (json_number (json->str, "\"velocity\"", 2), -1, 0.001);
  fill_position (position, 4000, 360, -1799999600, 501000);
  g_assert_true (push (state, 33, position, 28, TRUE, 1, 1, 6000000));
  g_assert_false (get_json (state, 6000000, json, &degraded));
  fill_position (position, 15000, 360, -1799999600, 501000);
  g_assert_true (push (state, 33, position, 28, TRUE, 1, 1, 7000000));
  g_assert_false (get_json (state, 7000000, json, &degraded));
  fill_position (position, 16000, 200000000, -1799999600, 502000);
  g_assert_true (push (state, 33, position, 28, TRUE, 1, 1, 8000000));
  g_assert_false (get_json (state, 8000000, json, &degraded));
  fill_position (position, 17000, 200000000, -1799999600, 503000);
  g_assert_true (push (state, 33, position, 28, TRUE, 1, 1, 9000000));
  g_assert_true (get_json (state, 9000000, json, &degraded));
  g_assert_cmpfloat (json_number (json->str, "\"velocity\"", 0), ==, 0);
  fill_position (position, 16000, 900000001, 0, 0);
  g_assert_false (push (state, 33, position, 28, TRUE, 1, 1, 10000000));
  fill_position (position, 16000, 0, 1800000001, 0);
  g_assert_false (push (state, 33, position, 28, TRUE, 1, 1, 10000000));
  g_string_free (json, TRUE);
  mav_sitl_state_free (state);
}

static void
test_pressure_and_freshness (void)
{
  MavSitlConfig config = { .imu_id = 256, .max_age_ms = 10000,
    .vertical_tau_s = 1, .max_climb_mps = 5, .trust_horizontal_velocity = TRUE,
    .trust_pressure_altitude = TRUE, .trust_pressure_timestamp = TRUE };
  MavSitlState *state = mav_sitl_state_new (&config);
  guint8 imu[63], position[28], attitude[32];
  GString *json = g_string_new (NULL);
  gboolean degraded;
  fill_imu (imu, 1000000, 100, 0x83f, 0);
  fill_position (position, 1000, 0, 0, 800000);
  fill_attitude (attitude);
  g_assert_true (push (state, 105, imu, 63, TRUE, 1, 1, 1000000));
  g_assert_true (push (state, 31, attitude, 32, FALSE, 1, 1, 1000000));
  g_assert_true (push (state, 33, position, 28, TRUE, 1, 1, 1000000));
  g_assert_false (get_json (state, 1000000, json, &degraded));
  fill_imu (imu, 2000000, 102, 0x800, 0);
  g_assert_true (push (state, 105, imu, 63, TRUE, 1, 1, 2000000));
  g_assert_true (get_json (state, 2000000, json, &degraded));
  g_assert_cmpfloat_with_epsilon (json_number (json->str, "\"altitude\"", 0), 102, 0.001);
  g_assert_cmpfloat_with_epsilon (json_number (json->str, "\"velocity\"", 2), -2, 0.001);
  fill_imu (imu, 3000000, 103, 0x800, 0);
  g_assert_true (push (state, 105, imu, 63, TRUE, 1, 1, 3000000));
  g_assert_true (get_json (state, 3000000, json, &degraded));
  g_assert_cmpfloat_with_epsilon (json_number (json->str, "\"velocity\"", 2), -1.5, 0.001);
  fill_imu (imu, 4000000, 500, 0x800, 0);
  g_assert_true (push (state, 105, imu, 63, TRUE, 1, 1, 4000000));
  g_assert_false (get_json (state, 4000000, json, &degraded));
  fill_imu (imu, 5000000, 501, 0x800, 0);
  g_assert_true (push (state, 105, imu, 63, TRUE, 1, 1, 5000000));
  g_assert_true (get_json (state, 5000000, json, &degraded));
  g_assert_cmpfloat_with_epsilon (json_number (json->str, "\"velocity\"", 2), -1, 0.001);
  fill_imu (imu, 4000000, 501, 0x800, 0);
  g_assert_true (push (state, 105, imu, 63, TRUE, 1, 1, 6000000));
  g_assert_false (get_json (state, 6000000, json, &degraded));
  fill_imu (imu, 5000000, 502, 0x800, 0);
  g_assert_true (push (state, 105, imu, 63, TRUE, 1, 1, 7000000));
  g_assert_true (get_json (state, 7000000, json, &degraded));
  g_assert_false (get_json (state, 11000001, json, &degraded));
  g_string_free (json, TRUE);
  mav_sitl_state_free (state);

  config.trust_pressure_timestamp = FALSE;
  config.stationary_fallback = TRUE;
  state = mav_sitl_state_new (&config);
  json = g_string_new (NULL);
  fill_imu (imu, 1000000, 100, 0x83f, 0);
  g_assert_true (push (state, 105, imu, 63, TRUE, 1, 1, 1000000));
  g_assert_true (push (state, 31, attitude, 32, TRUE, 1, 1, 1000000));
  g_assert_true (push (state, 33, position, 28, TRUE, 1, 1, 1000000));
  fill_imu (imu, 2000000, 101, 0x800, 0);
  g_assert_true (push (state, 105, imu, 63, TRUE, 1, 1, 2000000));
  g_assert_true (get_json (state, 2000000, json, &degraded));
  g_assert_true (degraded);
  g_assert_cmpfloat (json_number (json->str, "\"velocity\"", 2), ==, 0);
  fill_imu (imu, 3000000, NAN, 0x800, 0);
  g_assert_false (push (state, 105, imu, 63, TRUE, 1, 1, 3000000));
  fill_imu (imu, 3000000, 100, 0x3f, 0);
  put_float (imu + 8, NAN);
  g_assert_true (push (state, 105, imu, 63, TRUE, 1, 1, 3000000));
  g_assert_false (get_json (state, 11000001, json, &degraded));
  g_string_free (json, TRUE);
  mav_sitl_state_free (state);
}

static void
test_partial_updates (void)
{
  MavSitlConfig config = { .imu_id = 256, .max_age_ms = 1000,
    .stationary_fallback = TRUE, .trust_position_alt = TRUE,
    .trust_horizontal_velocity = TRUE };
  MavSitlState *state = mav_sitl_state_new (&config);
  guint8 imu[63], position[28], attitude[32];
  GString *json = g_string_new (NULL);
  gboolean degraded;
  fill_imu (imu, 1, 200, 0x3e, 0);
  fill_position (position, 1, 100000000, -200000000, 123000);
  fill_attitude (attitude);
  g_assert_true (push (state, 105, imu, 63, TRUE, 1, 1, 1000000));
  g_assert_true (push (state, 31, attitude, 8, TRUE, 1, 1, 1000000));
  g_assert_true (push (state, 33, position, 28, TRUE, 1, 1, 1000000));
  g_assert_false (get_json (state, 1000000, json, &degraded));
  fill_imu (imu, 2, 200, 0x01, 0);
  g_assert_true (push (state, 105, imu, 61, TRUE, 1, 1, 1500000));
  g_assert_true (get_json (state, 1500000, json, &degraded));
  g_assert_true (degraded);
  g_assert_cmpfloat (json_number (json->str, "\"timestamp\"", 0), ==, 1.5);
  g_assert_cmpfloat (json_number (json->str, "\"altitude\"", 0), ==, 123);
  fill_imu (imu, 3, 0, 0x3f, 0);
  put_float (imu + 8, NAN);
  put_float (imu + 12, INFINITY);
  g_assert_true (push (state, 105, imu, 62, TRUE, 1, 1, 1900000));
  g_assert_true (push (state, 31, attitude, 8, TRUE, 1, 1, 1900000));
  g_assert_true (push (state, 33, position, 28, TRUE, 1, 1, 1900000));
  g_assert_true (get_json (state, 2000000, json, &degraded));
  g_assert_false (get_json (state, 2000001, json, &degraded));
  g_assert_false (get_json (state, 0, json, &degraded));
  g_string_free (json, TRUE);
  mav_sitl_state_free (state);
}

static void
test_duplicate_and_clock_reset (void)
{
  MavSitlConfig config = { .imu_id = 256, .max_age_ms = 2000,
    .trust_horizontal_velocity = TRUE, .trust_pressure_altitude = TRUE,
    .trust_pressure_timestamp = TRUE };
  MavSitlState *state = mav_sitl_state_new (&config);
  guint8 imu[63], position[28], attitude[32];
  GString *json = g_string_new (NULL);
  fill_imu (imu, 1000000, 100, 0x83f, 0);
  fill_position (position, 1000, 0, 0, 0);
  fill_attitude (attitude);
  g_assert_true (push (state, 105, imu, 63, TRUE, 1, 1, 1000000));
  g_assert_true (push (state, 31, attitude, 8, TRUE, 1, 1, 1000000));
  g_assert_true (push (state, 33, position, 28, TRUE, 1, 1, 1000000));
  fill_imu (imu, 2000000, 101, 0x800, 0);
  g_assert_true (push (state, 105, imu, 63, TRUE, 1, 1, 2000000));
  g_assert_true (get_json (state, 2000000, json, NULL));
  fill_imu (imu, 2000000, 101, 0x800, 0);
  g_assert_true (push (state, 105, imu, 63, TRUE, 1, 1, 2500000));
  fill_imu (imu, 3000000, 102, 0x83f, 0);
  g_assert_true (push (state, 105, imu, 63, TRUE, 1, 1, 3000000));
  g_assert_true (get_json (state, 3000000, json, NULL));
  g_assert_cmpfloat_with_epsilon (json_number (json->str, "\"velocity\"", 2), -1, 0.001);
  fill_position (position, 1100, 0, 0, 0);
  g_assert_true (push (state, 33, position, 28, TRUE, 1, 1, 1500000));
  g_assert_false (get_json (state, 3000000, json, NULL));
  g_assert_true (push (state, 31, attitude, 8, TRUE, 9, 9, 1600000));
  g_assert_false (get_json (state, 1600000, json, NULL));
  g_string_free (json, TRUE);
  mav_sitl_state_free (state);
}

static void
test_duplicate_position_freshness (void)
{
  MavSitlConfig config = { .imu_id = 256, .max_age_ms = 1000,
    .stationary_fallback = TRUE, .trust_position_alt = TRUE,
    .trust_horizontal_velocity = TRUE };
  MavSitlState *state = mav_sitl_state_new (&config);
  guint8 imu[63], position[28], attitude[32];
  GString *json = g_string_new (NULL);
  gboolean degraded;

  fill_imu (imu, 1, 0, 0x3f, 0);
  fill_attitude (attitude);
  fill_position (position, 1000, 100000000, -200000000, 123000);
  g_assert_true (push (state, 105, imu, 63, TRUE, 1, 1, 1000000));
  g_assert_true (push (state, 31, attitude, 8, TRUE, 1, 1, 1000000));
  g_assert_true (push (state, 33, position, 28, TRUE, 1, 1, 1000000));
  fill_position (position, 1100, 100000010, -200000010, 124000);
  g_assert_true (push (state, 33, position, 28, TRUE, 1, 1, 1100000));
  g_assert_true (get_json (state, 1100000, json, &degraded));
  g_assert_false (degraded);

  fill_position (position, 1100, 300000000, 400000000, 999000);
  position[20] = 42; position[22] = 43; position[23] = 0;
  g_assert_true (push (state, 33, position, 28, TRUE, 1, 1, 1900000));
  g_assert_true (get_json (state, 1500000, json, &degraded));
  g_assert_false (degraded);
  g_assert_cmpfloat (json_number (json->str, "\"altitude\"", 0), ==, 124);
  g_assert_cmpfloat_with_epsilon (json_number (json->str, "\"velocity\"", 0), 1.23, 0.001);
  g_assert_cmpfloat_with_epsilon (json_number (json->str, "\"velocity\"", 1), -2, 0.001);

  fill_imu (imu, 2, 0, 0x3f, 0);
  g_assert_true (push (state, 105, imu, 63, TRUE, 1, 1, 1900000));
  g_assert_true (push (state, 31, attitude, 8, TRUE, 1, 1, 1900000));
  g_assert_true (get_json (state, 2100000, json, &degraded));
  g_assert_false (degraded);
  g_assert_cmpfloat_with_epsilon (json_number (json->str, "\"latitude\"", 0), 10.000001, 0.00000001);
  g_assert_cmpfloat_with_epsilon (json_number (json->str, "\"longitude\"", 0), -20.000001, 0.00000001);
  g_assert_cmpfloat (json_number (json->str, "\"altitude\"", 0), ==, 124);
  g_assert_cmpfloat_with_epsilon (json_number (json->str, "\"velocity\"", 0), 1.23, 0.001);
  g_assert_cmpfloat_with_epsilon (json_number (json->str, "\"velocity\"", 1), -2, 0.001);
  g_assert_cmpfloat_with_epsilon (json_number (json->str, "\"velocity\"", 2), -10, 0.001);
  g_assert_false (get_json (state, 2100001, json, &degraded));

  fill_position (position, 1200, 100000020, -200000020, 125000);
  position[20] = 45; position[22] = 67; position[23] = 0;
  g_assert_true (push (state, 33, position, 28, TRUE, 1, 1, 2200000));
  g_assert_true (get_json (state, 2200000, json, &degraded));
  g_assert_true (degraded);
  g_assert_cmpfloat_with_epsilon (json_number (json->str, "\"latitude\"", 0), 10.000002, 0.00000001);
  g_assert_cmpfloat_with_epsilon (json_number (json->str, "\"longitude\"", 0), -20.000002, 0.00000001);
  g_assert_cmpfloat (json_number (json->str, "\"altitude\"", 0), ==, 125);
  g_assert_cmpfloat_with_epsilon (json_number (json->str, "\"velocity\"", 0), 0.45, 0.001);
  g_assert_cmpfloat_with_epsilon (json_number (json->str, "\"velocity\"", 1), 0.67, 0.001);
  g_assert_cmpfloat (json_number (json->str, "\"velocity\"", 2), ==, 0);
  g_string_free (json, TRUE);
  mav_sitl_state_free (state);
}

static void
test_duplicate_position_independent_freshness (void)
{
  MavSitlConfig config = { .imu_id = 256, .max_age_ms = 1000,
    .stationary_fallback = TRUE, .trust_position_alt = TRUE,
    .trust_horizontal_velocity = TRUE, .trust_pressure_altitude = TRUE };
  MavSitlState *state = mav_sitl_state_new (&config);
  guint8 imu[63], position[28], attitude[32];
  GString *json = g_string_new (NULL);
  gboolean degraded;

  fill_imu (imu, 1, 200, 0x83f, 0);
  fill_attitude (attitude);
  fill_position (position, 1000, 100000000, -200000000, 123000);
  g_assert_true (push (state, 105, imu, 63, TRUE, 1, 1, 1000000));
  g_assert_true (push (state, 31, attitude, 8, TRUE, 1, 1, 1000000));
  g_assert_true (push (state, 33, position, 28, TRUE, 1, 1, 1000000));
  fill_imu (imu, 2, 200, 0x83f, 0);
  g_assert_true (push (state, 105, imu, 63, TRUE, 1, 1, 1900000));
  g_assert_true (push (state, 31, attitude, 8, TRUE, 1, 1, 1900000));
  g_assert_true (push (state, 33, position, 28, TRUE, 1, 1, 1900000));
  g_assert_false (get_json (state, 2000001, json, &degraded));

  fill_position (position, 1100, 100000010, -200000010, 2000000000);
  g_assert_true (push (state, 33, position, 28, TRUE, 1, 1, 2000001));
  g_assert_true (get_json (state, 2000001, json, &degraded));
  g_assert_cmpfloat (json_number (json->str, "\"altitude\"", 0), ==, 200);
  fill_position (position, 1200, 100000020, -200000020, 125000);
  g_assert_true (push (state, 33, position, 28, TRUE, 1, 1, 2100000));
  g_assert_true (get_json (state, 2100000, json, &degraded));
  g_assert_cmpfloat (json_number (json->str, "\"altitude\"", 0), ==, 125);
  g_string_free (json, TRUE);
  mav_sitl_state_free (state);
}

static void
test_wire_and_safety (void)
{
  MavSitlConfig config = { .imu_id = 256, .max_age_ms = 5000,
    .trust_horizontal_velocity = TRUE, .trust_pressure_altitude = TRUE };
  MavSitlState *state = mav_sitl_state_new (&config);
  guint8 imu[63], position[28], attitude[32], bytes[280], extra;
  guint16 crc;
  GstBuffer *buffer;
  GString *json = g_string_new (NULL);
  fill_imu (imu, 1000000, 10, 0x3f, 0);
  fill_position (position, 1, 0, 0, 123000);
  fill_attitude (attitude);
  buffer = frame (105, imu, 62, TRUE, 1, 1);
  g_assert_cmpuint (gst_buffer_extract (buffer, 0, bytes, 74), ==, 74);
  gst_buffer_unref (buffer);
  bytes[2] = 1;
  g_assert_true (gst_mav_frame_parser_lookup_crc_extra (105, &extra));
  crc = gst_mav_frame_parser_crc_calculate (bytes + 1, 71);
  crc = gst_mav_frame_parser_crc_accumulate (crc, extra);
  bytes[72] = crc; bytes[73] = crc >> 8;
  memset (bytes + 74, 0, 13);
  buffer = gst_buffer_new_memdup (bytes, 87);
  g_assert_true (mav_sitl_state_push (state, buffer, 1000000));
  gst_buffer_unref (buffer);
  buffer = gst_buffer_new_memdup (bytes, 86);
  g_assert_false (mav_sitl_state_push (state, buffer, 1000000));
  gst_buffer_unref (buffer);
  g_assert_true (push (state, 31, attitude, 8, TRUE, 1, 1, 1000000));
  g_assert_true (push (state, 33, position, 28, FALSE, 1, 1, 1000000));
  g_assert_false (get_json (state, 1000000, json, NULL));
  fill_imu (imu, 2000000, 42, 0x800, 0);
  g_assert_true (push (state, 105, imu, 62, TRUE, 1, 1, 2000000));
  g_assert_false (get_json (state, 2000000, json, NULL));
  memset (attitude + 4, 0, 16);
  g_assert_false (push (state, 31, attitude, 20, TRUE, 1, 1, 2000000));
  put_float (attitude + 4, NAN);
  g_assert_false (push (state, 31, attitude, 20, TRUE, 1, 1, 2000000));
  g_string_free (json, TRUE);
  mav_sitl_state_free (state);
}

static void
test_initial_assembly (void)
{
  MavSitlConfig config = { .imu_id = 256, .stationary_fallback = TRUE,
    .trust_position_alt = TRUE, .trust_horizontal_velocity = TRUE };
  MavSitlState *state = mav_sitl_state_new (&config);
  guint8 imu[63] = { 0 }, position[28] = { 0 }, attitude[32] = { 0 };
  GString *json = g_string_new (NULL);
  gboolean degraded = FALSE;
  put_float (imu + 8, 1); put_float (imu + 12, 2); put_float (imu + 16, -3);
  put_float (imu + 20, 0.5); imu[60] = 0x3f;
  put_u32 (position + 4, 512345678); put_u32 (position + 8, (guint32) -12345678);
  put_u32 (position + 12, 123450); position[20] = 123; position[22] = 0x38; position[23] = 0xff;
  put_float (attitude + 4, 2);
  g_assert_true (push (state, 105, imu, 62, FALSE, 1, 2, 1000000));
  g_assert_true (push (state, 33, position, 28, TRUE, 3, 4, 1000000));
  g_assert_true (push (state, 31, attitude, 8, TRUE, 5, 6, 1000000));
  g_assert_true (mav_sitl_state_json (state, 1000000, json, &degraded));
  g_assert_true (degraded);
  g_assert_nonnull (strstr (json->str, "\"latitude\":51.234567"));
  g_assert_nonnull (strstr (json->str, "\"altitude\":123.45"));
  g_assert_nonnull (strstr (json->str, "\"quaternion\":[1,0,0,0]"));
  g_assert_nonnull (strstr (json->str, "\"velocity\":[1.23,-2,0]"));
  g_string_free (json, TRUE);
  mav_sitl_state_free (state);
}

int
main (int argc, char **argv)
{
  gst_init (&argc, &argv);
  g_test_init (&argc, &argv, NULL);
  g_test_add_func ("/mavsitlstate/initial", test_initial_assembly);
  g_test_add_func ("/mavsitlstate/validation-sources", test_validation_and_sources);
  g_test_add_func ("/mavsitlstate/position-estimates", test_position_estimates);
  g_test_add_func ("/mavsitlstate/pressure-freshness", test_pressure_and_freshness);
  g_test_add_func ("/mavsitlstate/partial-updates", test_partial_updates);
  g_test_add_func ("/mavsitlstate/duplicate-clock-reset", test_duplicate_and_clock_reset);
  g_test_add_func ("/mavsitlstate/duplicate-position-freshness", test_duplicate_position_freshness);
  g_test_add_func ("/mavsitlstate/duplicate-position-independent-freshness", test_duplicate_position_independent_freshness);
  g_test_add_func ("/mavsitlstate/wire-safety", test_wire_and_safety);
  return g_test_run ();
}