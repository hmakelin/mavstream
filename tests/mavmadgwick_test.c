#include <gst/app/gstappsink.h>
#include <gst/app/gstappsrc.h>
#include <gst/gst.h>
#include <math.h>
#include <string.h>

#include "gstmavframeparser.h"

#define ACCEL 0x007
#define GYRO 0x038
#define MAG 0x1c0
#define ALL (ACCEL | GYRO | MAG)
#define PULL_TIMEOUT (2 * GST_SECOND)
#define EMPTY_TIMEOUT (30 * GST_MSECOND)

typedef struct {
  GstElement *pipeline;
  GstAppSrc *src;
  GstAppSink *sink;
} Fixture;

typedef struct {
  guint version;
  guint8 system, component;
  guint8 sensor_id;
  guint64 time;
  guint16 mask;
  float accel[3], gyro[3], mag[3];
  GstClockTime pts;
  gboolean discont, bad_crc;
} Imu;

typedef struct {
  float quaternion[4], gyro[3];
  guint32 time_ms;
  guint8 system, component, sequence;
} Attitude;

static Imu
imu (guint64 time, guint16 mask)
{
  Imu result = { 0 };
  result.version = 2;
  result.system = 42;
  result.component = 7;
  result.time = time;
  result.mask = mask;
  result.accel[2] = -9.81f;
  result.mag[0] = 1;
  result.pts = time * GST_USECOND;
  return result;
}

static void
put_float (guint8 *data, float value)
{
  guint32 bits;
  memcpy (&bits, &value, sizeof bits);
  GST_WRITE_UINT32_LE (data, bits);
}

static float
get_float (const guint8 *data)
{
  guint32 bits = GST_READ_UINT32_LE (data);
  float value;
  memcpy (&value, &bits, sizeof value);
  return value;
}

static GstBuffer *
build_imu (const Imu *input)
{
  guint8 frame[75] = { 0 };
  guint header = input->version == 1 ? 6 : 10;
  guint length = input->version == 2 && input->sensor_id != 0 ? 63 : 62;
  guint8 *payload = frame + header;
  guint16 crc;
  guint index;
  GstBuffer *buffer;

  frame[0] = input->version == 1 ? 0xfe : 0xfd;
  frame[1] = length;
  frame[input->version == 1 ? 3 : 5] = input->system;
  frame[input->version == 1 ? 4 : 6] = input->component;
  frame[input->version == 1 ? 5 : 7] = 105;
  GST_WRITE_UINT64_LE (payload, input->time);
  for (index = 0; index < 3; index++) {
    put_float (payload + 8 + index * 4, input->accel[index]);
    put_float (payload + 20 + index * 4, input->gyro[index]);
    put_float (payload + 32 + index * 4, input->mag[index]);
  }
  GST_WRITE_UINT16_LE (payload + 60, input->mask);
  if (length == 63)
    payload[62] = input->sensor_id;
  crc = gst_mav_frame_parser_crc_calculate (frame + 1, header - 1 + length);
  crc = gst_mav_frame_parser_crc_accumulate (crc, 93);
  GST_WRITE_UINT16_LE (payload + length, crc ^ (input->bad_crc ? 1 : 0));
  buffer = gst_buffer_new_allocate (NULL, header + length + 2, NULL);
  gst_buffer_fill (buffer, 0, frame, header + length + 2);
  GST_BUFFER_PTS (buffer) = input->pts;
  GST_BUFFER_DTS (buffer) = input->pts - GST_MSECOND;
  GST_BUFFER_DURATION (buffer) = 5 * GST_MSECOND;
  if (input->discont)
    GST_BUFFER_FLAG_SET (buffer, GST_BUFFER_FLAG_DISCONT);
  return buffer;
}

static Fixture
fixture_new (const gchar *properties)
{
  Fixture fixture;
  GError *error = NULL;
  gchar *description = g_strdup_printf (
      "appsrc name=src caps=application/x-mavlink format=time ! "
      "mavmadgwick %s ! appsink name=sink sync=false async=false",
      properties ? properties : "");
  fixture.pipeline = gst_parse_launch (description, &error);
  g_free (description);
  g_assert_no_error (error);
  g_assert_nonnull (fixture.pipeline);
  fixture.src = GST_APP_SRC (gst_bin_get_by_name (GST_BIN (fixture.pipeline), "src"));
  fixture.sink = GST_APP_SINK (gst_bin_get_by_name (GST_BIN (fixture.pipeline), "sink"));
  g_assert_nonnull (fixture.src);
  g_assert_nonnull (fixture.sink);
  g_assert_cmpint (gst_element_set_state (fixture.pipeline, GST_STATE_PLAYING), !=,
      GST_STATE_CHANGE_FAILURE);
  return fixture;
}

static void
fixture_free (Fixture *fixture)
{
  gst_element_set_state (fixture->pipeline, GST_STATE_NULL);
  gst_object_unref (fixture->src);
  gst_object_unref (fixture->sink);
  gst_object_unref (fixture->pipeline);
}

static Attitude
send_imu (Fixture *fixture, const Imu *input, gboolean expect_attitude)
{
  GstBuffer *buffer = build_imu (input), *received;
  GstSample *sample;
  GstMapInfo expected_map, actual_map;
  Attitude attitude = { { 0 }, { 0 }, 0, 0, 0, 0 };
  guint16 crc;
  guint index;
  double norm = 0;

  g_assert_true (gst_buffer_map (buffer, &expected_map, GST_MAP_READ));
  g_assert_cmpint (gst_app_src_push_buffer (fixture->src, gst_buffer_ref (buffer)), ==,
      GST_FLOW_OK);
  sample = gst_app_sink_try_pull_sample (fixture->sink, PULL_TIMEOUT);
  g_assert_nonnull (sample);
  received = gst_sample_get_buffer (sample);
  g_assert_true (gst_buffer_map (received, &actual_map, GST_MAP_READ));
  g_assert_cmpmem (actual_map.data, actual_map.size, expected_map.data, expected_map.size);
  g_assert_cmpuint (GST_BUFFER_PTS (received), ==, input->pts);
  gst_buffer_unmap (received, &actual_map);
  gst_buffer_unmap (buffer, &expected_map);
  gst_sample_unref (sample);
  gst_buffer_unref (buffer);

  sample = gst_app_sink_try_pull_sample (fixture->sink,
      expect_attitude ? PULL_TIMEOUT : EMPTY_TIMEOUT);
  if (!expect_attitude) {
    g_assert_null (sample);
    return attitude;
  }
  g_assert_nonnull (sample);
  received = gst_sample_get_buffer (sample);
  g_assert_cmpuint (GST_BUFFER_PTS (received), ==, input->pts);
  g_assert_cmpuint (GST_BUFFER_DTS (received), ==, input->pts - GST_MSECOND);
  g_assert_cmpuint (GST_BUFFER_DURATION (received), ==, 5 * GST_MSECOND);
  g_assert_true (gst_buffer_map (received, &actual_map, GST_MAP_READ));
  g_assert_cmpuint (actual_map.size, ==, 44);
  g_assert_cmpuint (actual_map.data[0], ==, 0xfd);
  g_assert_cmpuint (actual_map.data[1], ==, 32);
  g_assert_cmpuint (actual_map.data[2], ==, 0);
  g_assert_cmpuint (actual_map.data[3], ==, 0);
  g_assert_cmpuint (actual_map.data[7], ==, 31);
  g_assert_cmpuint (actual_map.data[8], ==, 0);
  g_assert_cmpuint (actual_map.data[9], ==, 0);
  crc = gst_mav_frame_parser_crc_calculate (actual_map.data + 1, 41);
  crc = gst_mav_frame_parser_crc_accumulate (crc, 246);
  g_assert_cmpuint (GST_READ_UINT16_LE (actual_map.data + 42), ==, crc);
  attitude.sequence = actual_map.data[4];
  attitude.system = actual_map.data[5];
  attitude.component = actual_map.data[6];
  attitude.time_ms = GST_READ_UINT32_LE (actual_map.data + 10);
  for (index = 0; index < 4; index++) {
    attitude.quaternion[index] = get_float (actual_map.data + 14 + index * 4);
    g_assert_true (isfinite (attitude.quaternion[index]));
    norm += attitude.quaternion[index] * attitude.quaternion[index];
  }
  g_assert_cmpfloat (fabs (norm - 1), <, 1e-5);
  for (index = 0; index < 3; index++) {
    attitude.gyro[index] = get_float (actual_map.data + 30 + index * 4);
    g_assert_cmpfloat (attitude.gyro[index], ==, input->gyro[index]);
  }
  gst_buffer_unmap (received, &actual_map);
  gst_sample_unref (sample);
  return attitude;
}

static void
assert_identity (Attitude attitude)
{
  guint index;
  g_assert_cmpfloat (fabs (attitude.quaternion[0] - 1), <, 1e-5);
  for (index = 1; index < 4; index++)
    g_assert_cmpfloat (fabs (attitude.quaternion[index]), <, 1e-5);
}

static void
test_frames_and_declination (void)
{
  guint version;
  for (version = 1; version <= 2; version++) {
    Fixture fixture = fixture_new ("declination-deg=30 system-id=99 component-id=17");
    Imu input = imu (1000000, ALL);
    Attitude attitude;
    input.version = version;
    attitude = send_imu (&fixture, &input, TRUE);
    g_assert_cmpuint (attitude.system, ==, 99);
    g_assert_cmpuint (attitude.component, ==, 17);
    g_assert_cmpuint (attitude.sequence, ==, 0);
    g_assert_cmpuint (attitude.time_ms, ==, 1000);
    g_assert_cmpfloat (fabs (attitude.quaternion[0] - cos (G_PI / 12)), <, 1e-5);
    g_assert_cmpfloat (fabs (attitude.quaternion[3] - sin (G_PI / 12)), <, 1e-5);
    input.time += 10000;
    input.pts += 10 * GST_MSECOND;
    attitude = send_imu (&fixture, &input, TRUE);
    g_assert_cmpuint (attitude.sequence, ==, 1);
    g_assert_cmpfloat (fabs (attitude.quaternion[3] - sin (G_PI / 12)), <, 1e-5);
    fixture_free (&fixture);
  }
  {
    Fixture fixture = fixture_new ("declination-deg=-30");
    Imu input = imu (1000000, ALL);
    Attitude attitude = send_imu (&fixture, &input, TRUE);
    g_assert_cmpuint (attitude.system, ==, 42);
    g_assert_cmpuint (attitude.component, ==, 191);
    g_assert_cmpfloat (fabs (attitude.quaternion[3] + sin (G_PI / 12)), <, 1e-5);
    fixture_free (&fixture);
  }
}

static void
test_gyro_axes (void)
{
  guint axis, component;
  for (axis = 0; axis < 3; axis++) {
    Fixture fixture = fixture_new ("beta=0");
    Imu input = imu (1000000, ALL);
    Attitude attitude = send_imu (&fixture, &input, TRUE);
    assert_identity (attitude);
    input.time += 100000;
    input.pts += 100 * GST_MSECOND;
    input.gyro[axis] = 1;
    attitude = send_imu (&fixture, &input, TRUE);
    g_assert_cmpfloat (fabs (attitude.quaternion[0] - 1 / sqrt (1.0025)), <, 1e-5);
    for (component = 1; component < 4; component++)
      g_assert_cmpfloat (fabs (attitude.quaternion[component] -
          (component == axis + 1 ? 0.05 / sqrt (1.0025) : 0)), <, 1e-5);
    fixture_free (&fixture);
  }
}

static void
test_masks_and_duplicates (void)
{
  Fixture fixture = fixture_new (NULL);
  Imu input = imu (1000000, GYRO);
  Attitude attitude;
  send_imu (&fixture, &input, FALSE);
  input.time += 1000; input.pts += GST_MSECOND; input.mask = ALL;
  input.accel[2] = 0;
  send_imu (&fixture, &input, FALSE);
  input.accel[2] = -9.81f;
  input.time += 10000; input.pts += 10 * GST_MSECOND; input.mask = ACCEL & ~1;
  send_imu (&fixture, &input, FALSE);
  input.time += 10000; input.pts += 10 * GST_MSECOND; input.mask = GYRO;
  send_imu (&fixture, &input, FALSE);
  input.time += 10000; input.pts += 10 * GST_MSECOND; input.mask = ACCEL;
  send_imu (&fixture, &input, FALSE);
  input.time += 10000; input.pts += 10 * GST_MSECOND; input.mask = GYRO & ~8;
  send_imu (&fixture, &input, FALSE);
  input.time += 10000; input.pts += 10 * GST_MSECOND; input.mask = GYRO;
  attitude = send_imu (&fixture, &input, TRUE);
  assert_identity (attitude);
  input.mask = ALL; input.accel[0] = 1; input.accel[2] = 0;
  send_imu (&fixture, &input, FALSE);
  input.time += 10000; input.pts += 10 * GST_MSECOND; input.mask = GYRO;
  attitude = send_imu (&fixture, &input, TRUE);
  assert_identity (attitude);
  fixture_free (&fixture);
}

static void
test_resets (void)
{
  Fixture fixture = fixture_new ("beta=0 max-gap-ms=100");
  Imu input = imu (1000000, ALL);
  Attitude attitude = send_imu (&fixture, &input, TRUE);
  assert_identity (attitude);
  input.time += 50000; input.pts += 50 * GST_MSECOND; input.gyro[2] = 1;
  attitude = send_imu (&fixture, &input, TRUE);
  g_assert_cmpfloat (attitude.quaternion[3], >, 0.02);
  input.time -= 10000; input.pts += GST_MSECOND; input.mask = GYRO;
  send_imu (&fixture, &input, FALSE);
  input.time += 10000; input.pts += GST_MSECOND;
  send_imu (&fixture, &input, FALSE);
  input.time += 10000; input.pts += GST_MSECOND; input.mask = ACCEL;
  send_imu (&fixture, &input, FALSE);
  input.time += 10000; input.pts += GST_MSECOND; input.mask = GYRO;
  attitude = send_imu (&fixture, &input, TRUE);
  assert_identity (attitude);
  input.time += 101000; input.pts += GST_MSECOND;
  send_imu (&fixture, &input, FALSE);
  input.time += 10000; input.pts += GST_MSECOND; input.mask = ALL;
  attitude = send_imu (&fixture, &input, TRUE);
  assert_identity (attitude);
  input.time += 10000; input.pts += GST_MSECOND;
  attitude = send_imu (&fixture, &input, TRUE);
  g_assert_cmpfloat (attitude.quaternion[3], >, 0);
  input.time += 10000; input.pts += GST_MSECOND; input.discont = TRUE; input.mask = GYRO;
  send_imu (&fixture, &input, FALSE);
  input.time += 10000; input.pts += GST_MSECOND; input.discont = FALSE; input.mask = ALL;
  attitude = send_imu (&fixture, &input, TRUE);
  assert_identity (attitude);
  g_assert_cmpuint (attitude.sequence, ==, 0);
  fixture_free (&fixture);
}

static void
test_source_and_crc (void)
{
  Fixture fixture = fixture_new ("input-system-id=42 input-component-id=7 beta=0");
  Imu input = imu (1000000, ALL);
  Attitude attitude;
  input.bad_crc = TRUE;
  send_imu (&fixture, &input, FALSE);
  input.bad_crc = FALSE; input.system = 43;
  send_imu (&fixture, &input, FALSE);
  input.system = 42; input.component = 8;
  send_imu (&fixture, &input, FALSE);
  input.component = 7;
  attitude = send_imu (&fixture, &input, TRUE);
  assert_identity (attitude);
  input.time += 5000; input.pts += GST_MSECOND; input.bad_crc = TRUE;
  input.gyro[2] = 10;
  send_imu (&fixture, &input, FALSE);
  input.bad_crc = FALSE;
  input.time += 10000; input.pts += GST_MSECOND; input.system = 43;
  input.gyro[2] = 10;
  send_imu (&fixture, &input, FALSE);
  input.system = 42; input.gyro[2] = 0;
  attitude = send_imu (&fixture, &input, TRUE);
  assert_identity (attitude);
  fixture_free (&fixture);

  fixture = fixture_new ("beta=0");
  input = imu (1000000, ALL);
  send_imu (&fixture, &input, TRUE);
  input.time += 10000; input.pts += GST_MSECOND; input.system = 43;
  input.gyro[2] = 10;
  send_imu (&fixture, &input, FALSE);
  input.system = 42; input.component = 8;
  send_imu (&fixture, &input, FALSE);
  input.component = 7; input.gyro[2] = 0;
  attitude = send_imu (&fixture, &input, TRUE);
  assert_identity (attitude);
  fixture_free (&fixture);
}

static void
test_imu_selection (void)
{
  Fixture fixture = fixture_new ("input-imu-id=2 beta=0");
  Imu input = imu (1000000, ALL);
  Attitude attitude;

  send_imu (&fixture, &input, FALSE);
  input.sensor_id = 2;
  attitude = send_imu (&fixture, &input, TRUE);
  assert_identity (attitude);
  input.time += 10000; input.pts += 10 * GST_MSECOND;
  input.sensor_id = 3; input.gyro[2] = 10;
  send_imu (&fixture, &input, FALSE);
  input.sensor_id = 2; input.gyro[2] = 0;
  attitude = send_imu (&fixture, &input, TRUE);
  assert_identity (attitude);
  fixture_free (&fixture);
}

static void
test_cached_samples (void)
{
  Fixture fixture = fixture_new ("max-sample-age-ms=50");
  Imu input = imu (1000000, ACCEL | MAG);
  Attitude attitude;
  input.mag[0] = 0; input.mag[1] = -1;
  send_imu (&fixture, &input, FALSE);
  input.time += 50000; input.pts += 50 * GST_MSECOND; input.mask = GYRO;
  attitude = send_imu (&fixture, &input, TRUE);
  g_assert_cmpfloat (fabs (attitude.quaternion[3] - G_SQRT2 / 2), <, 1e-5);
  fixture_free (&fixture);

  fixture = fixture_new ("max-sample-age-ms=50");
  input = imu (1000000, ACCEL | MAG);
  input.mag[0] = 0; input.mag[1] = -1;
  send_imu (&fixture, &input, FALSE);
  input.time += 51000; input.pts += 51 * GST_MSECOND; input.mask = GYRO;
  send_imu (&fixture, &input, FALSE);
  input.time += 1000; input.pts += GST_MSECOND; input.mask = ACCEL;
  send_imu (&fixture, &input, FALSE);
  input.time += 1000; input.pts += GST_MSECOND; input.mask = GYRO;
  attitude = send_imu (&fixture, &input, TRUE);
  assert_identity (attitude);
  fixture_free (&fixture);
}

int
main (int argc, char **argv)
{
  GstPlugin *plugin;
  GError *error = NULL;
  int result;
  gst_init (&argc, &argv);
  plugin = gst_plugin_load_file (MAVSTREAM_PLUGIN_FILE, &error);
  g_assert_no_error (error);
  g_assert_nonnull (plugin);
  g_test_init (&argc, &argv, NULL);
  g_test_add_func ("/mavmadgwick/frames-declination", test_frames_and_declination);
  g_test_add_func ("/mavmadgwick/gyro-axes", test_gyro_axes);
  g_test_add_func ("/mavmadgwick/masks-duplicates", test_masks_and_duplicates);
  g_test_add_func ("/mavmadgwick/resets", test_resets);
  g_test_add_func ("/mavmadgwick/source-crc", test_source_and_crc);
  g_test_add_func ("/mavmadgwick/imu-selection", test_imu_selection);
  g_test_add_func ("/mavmadgwick/cached-samples", test_cached_samples);
  result = g_test_run ();
  gst_object_unref (plugin);
  return result;
}