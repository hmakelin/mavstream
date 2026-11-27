#define _GNU_SOURCE

#include <errno.h>
#include <fcntl.h>
#include <gst/app/gstappsink.h>
#include <gst/gst.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#ifndef MAVSTREAM_PLUGIN_FILE
#error "MAVSTREAM_PLUGIN_FILE must be defined by the build"
#endif

#define TEST_TIMEOUT_US (2 * G_USEC_PER_SEC)

typedef struct {
  gint master_fd;
  gchar *slave_path;
} TestPtyPair;

static guint16
mavlink_crc_accumulate (guint16 crc, guint8 value)
{
  guint8 tmp;

  tmp = value ^ (crc & 0xff);
  tmp ^= tmp << 4;

  return (crc >> 8) ^ ((guint16) tmp << 8) ^ ((guint16) tmp << 3)
      ^ ((guint16) tmp >> 4);
}

static guint16
mavlink_crc_calculate (const guint8 *data, gsize size)
{
  guint16 crc = 0xffff;
  gsize index;

  for (index = 0; index < size; index++) {
    crc = mavlink_crc_accumulate (crc, data[index]);
  }

  return crc;
}

static GBytes *
build_heartbeat_v1_packet (gboolean corrupt_checksum)
{
  guint8 frame[17] = {
    0xFE,
    9,
    7,
    42,
    1,
    0,
    0, 0, 0, 0, 0, 0, 0, 0, 3,
    0,
    0,
  };
  guint16 crc;

  crc = mavlink_crc_calculate (&frame[1], 14);
  crc = mavlink_crc_accumulate (crc, 50);

  if (corrupt_checksum) {
    crc ^= 0x00ff;
  }

  frame[15] = crc & 0xff;
  frame[16] = (crc >> 8) & 0xff;

  return g_bytes_new (frame, sizeof (frame));
}

static TestPtyPair
open_test_pty_pair (void)
{
  TestPtyPair pair = {-1, NULL};
  char path_buffer[128];

  pair.master_fd = posix_openpt (O_RDWR | O_NOCTTY);
  g_assert_cmpint (pair.master_fd, >=, 0);
  g_assert_cmpint (grantpt (pair.master_fd), ==, 0);
  g_assert_cmpint (unlockpt (pair.master_fd), ==, 0);
  g_assert_cmpint (ptsname_r (pair.master_fd, path_buffer, sizeof (path_buffer)), ==, 0);
  pair.slave_path = g_strdup (path_buffer);

  return pair;
}

static void
close_test_pty_pair (TestPtyPair *pair)
{
  if (pair->master_fd >= 0) {
    close (pair->master_fd);
    pair->master_fd = -1;
  }

  g_clear_pointer (&pair->slave_path, g_free);
}

static void
write_all_or_fail (gint fd, const guint8 *data, gsize size)
{
  gsize total_written = 0;

  while (total_written < size) {
    ssize_t written;

    written = write (fd, data + total_written, size - total_written);
    if (written < 0) {
      if (errno == EINTR) {
        continue;
      }
      g_error ("write failed: %s", g_strerror (errno));
    }

    total_written += written;
  }
}

static GstElement *
create_serial_pipeline (const gchar *device, guint baudrate)
{
  GstElement *pipeline;
  gchar *description;
  GError *error = NULL;

  description = g_strdup_printf (
      "mavsrc transport=serial device=%s baudrate=%u ! appsink name=sink emit-signals=false sync=false async=false max-buffers=8 drop=false",
      device,
      baudrate);
  pipeline = gst_parse_launch (description, &error);
  g_free (description);

  g_assert_no_error (error);
  g_assert_nonnull (pipeline);

  return pipeline;
}

static void
start_pipeline (GstElement *pipeline)
{
  GstStateChangeReturn state_change;

  state_change = gst_element_set_state (pipeline, GST_STATE_PLAYING);
  g_assert_true (
      state_change == GST_STATE_CHANGE_SUCCESS
      || state_change == GST_STATE_CHANGE_ASYNC
      || state_change == GST_STATE_CHANGE_NO_PREROLL);
  g_assert_cmpint (
      gst_element_get_state (pipeline, NULL, NULL, GST_SECOND),
      ==,
      GST_STATE_CHANGE_SUCCESS);
}

static GstAppSink *
get_appsink (GstElement *pipeline)
{
  GstElement *sink;

  sink = gst_bin_get_by_name (GST_BIN (pipeline), "sink");
  g_assert_nonnull (sink);

  return GST_APP_SINK (sink);
}

static void
stop_pipeline (GstElement *pipeline)
{
  gst_element_set_state (pipeline, GST_STATE_NULL);
  gst_object_unref (pipeline);
}

static void
assert_sample_available (GstAppSink *sink)
{
  GstSample *sample;

  sample = gst_app_sink_try_pull_sample (sink, TEST_TIMEOUT_US);
  g_assert_nonnull (sample);
  gst_sample_unref (sample);
}

static void
test_mavsrc_serial_accepts_valid_heartbeat (void)
{
  TestPtyPair pair;
  GstElement *pipeline;
  GstAppSink *sink;
  GBytes *packet;
  gconstpointer data;
  gsize size;

  pair = open_test_pty_pair ();
  pipeline = create_serial_pipeline (pair.slave_path, 115200);
  sink = get_appsink (pipeline);
  start_pipeline (pipeline);

  packet = build_heartbeat_v1_packet (FALSE);
  data = g_bytes_get_data (packet, &size);
  write_all_or_fail (pair.master_fd, data, size);
  assert_sample_available (sink);

  g_bytes_unref (packet);
  gst_object_unref (sink);
  stop_pipeline (pipeline);
  close_test_pty_pair (&pair);
}

static void
test_mavsrc_serial_accepts_split_frame (void)
{
  TestPtyPair pair;
  GstElement *pipeline;
  GstAppSink *sink;
  GBytes *packet;
  gconstpointer data;
  gsize size;

  pair = open_test_pty_pair ();
  pipeline = create_serial_pipeline (pair.slave_path, 115200);
  sink = get_appsink (pipeline);
  start_pipeline (pipeline);

  packet = build_heartbeat_v1_packet (FALSE);
  data = g_bytes_get_data (packet, &size);
  write_all_or_fail (pair.master_fd, data, 5);
  g_usleep (100 * 1000);
  write_all_or_fail (pair.master_fd, ((const guint8 *) data) + 5, size - 5);
  assert_sample_available (sink);

  g_bytes_unref (packet);
  gst_object_unref (sink);
  stop_pipeline (pipeline);
  close_test_pty_pair (&pair);
}

static void
test_mavsrc_serial_drops_invalid_checksum (void)
{
  TestPtyPair pair;
  GstElement *pipeline;
  GstAppSink *sink;
  GstSample *sample;
  GBytes *packet;
  gconstpointer data;
  gsize size;

  pair = open_test_pty_pair ();
  pipeline = create_serial_pipeline (pair.slave_path, 115200);
  sink = get_appsink (pipeline);
  start_pipeline (pipeline);

  packet = build_heartbeat_v1_packet (TRUE);
  data = g_bytes_get_data (packet, &size);
  write_all_or_fail (pair.master_fd, data, size);
  sample = gst_app_sink_try_pull_sample (sink, 500 * GST_MSECOND);

  g_assert_null (sample);

  g_bytes_unref (packet);
  gst_object_unref (sink);
  stop_pipeline (pipeline);
  close_test_pty_pair (&pair);
}

int
main (int argc, char **argv)
{
  GstPlugin *plugin;
  GError *error = NULL;

  gst_init (&argc, &argv);
  plugin = gst_plugin_load_file (MAVSTREAM_PLUGIN_FILE, &error);
  g_assert_no_error (error);
  g_assert_nonnull (plugin);
  g_assert_nonnull (gst_element_factory_find ("mavsrc"));

  g_test_init (&argc, &argv, NULL);

  g_test_add_func (
      "/mavstream/mavsrc/serial/accepts-valid-heartbeat",
      test_mavsrc_serial_accepts_valid_heartbeat);
  g_test_add_func (
      "/mavstream/mavsrc/serial/split-frame",
      test_mavsrc_serial_accepts_split_frame);
    g_test_add_func (
      "/mavstream/mavsrc/serial/drops-invalid-checksum",
      test_mavsrc_serial_drops_invalid_checksum);

  argc = g_test_run ();
  gst_object_unref (plugin);

  return argc;
}