#define _GNU_SOURCE

#include <errno.h>
#include <fcntl.h>
#include <gst/app/gstappsrc.h>
#include <gst/gst.h>
#include <poll.h>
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
build_heartbeat_v1_packet (void)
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

static GstElement *
create_pipeline (const gchar *device, guint baudrate)
{
  GstElement *pipeline;
  gchar *description;
  GError *error = NULL;

  description = g_strdup_printf (
      "appsrc name=src caps=application/x-mavlink format=time ! mavsink transport=serial device=%s baudrate=%u",
      device,
      baudrate);
  pipeline = gst_parse_launch (description, &error);
  g_free (description);

  g_assert_no_error (error);
  g_assert_nonnull (pipeline);

  return pipeline;
}

static GstAppSrc *
get_appsrc (GstElement *pipeline)
{
  GstElement *src;

  src = gst_bin_get_by_name (GST_BIN (pipeline), "src");
  g_assert_nonnull (src);

  return GST_APP_SRC (src);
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

static void
stop_pipeline (GstElement *pipeline)
{
  gst_element_set_state (pipeline, GST_STATE_NULL);
  gst_object_unref (pipeline);
}

static void
push_frame (GstAppSrc *src, GBytes *frame)
{
  GstBuffer *buffer;
  gconstpointer data;
  gsize size;

  data = g_bytes_get_data (frame, &size);
  buffer = gst_buffer_new_allocate (NULL, size, NULL);
  gst_buffer_fill (buffer, 0, data, size);

  g_assert_cmpint (gst_app_src_push_buffer (src, buffer), ==, GST_FLOW_OK);
}

static GBytes *
read_serial_bytes (gint fd, gsize expected_size)
{
  guint8 *buffer;
  gsize total_read = 0;

  buffer = g_malloc (expected_size);

  while (total_read < expected_size) {
    struct pollfd poll_fd = {0};
    gint ready;
    ssize_t bytes_read;

    poll_fd.fd = fd;
    poll_fd.events = POLLIN | POLLERR | POLLHUP;

    ready = poll (&poll_fd, 1, TEST_TIMEOUT_US / 1000);
    if (ready < 0) {
      if (errno == EINTR) {
        continue;
      }
      g_error ("poll failed: %s", g_strerror (errno));
    }

    g_assert_cmpint (ready, >, 0);
    g_assert_cmpint (poll_fd.revents & (POLLERR | POLLNVAL), ==, 0);

    bytes_read = read (fd, buffer + total_read, expected_size - total_read);
    if (bytes_read < 0) {
      if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK) {
        continue;
      }
      g_error ("read failed: %s", g_strerror (errno));
    }

    total_read += bytes_read;
  }

  return g_bytes_new_take (buffer, expected_size);
}

static void
test_mavsink_serial_writes_frame (void)
{
  TestPtyPair pair;
  GstElement *pipeline;
  GstAppSrc *src;
  GBytes *packet;
  GBytes *received;

  pair = open_test_pty_pair ();
  pipeline = create_pipeline (pair.slave_path, 115200);
  src = get_appsrc (pipeline);
  start_pipeline (pipeline);

  packet = build_heartbeat_v1_packet ();
  push_frame (src, packet);
  received = read_serial_bytes (pair.master_fd, g_bytes_get_size (packet));

  g_assert_true (g_bytes_equal (packet, received));

  g_bytes_unref (received);
  g_bytes_unref (packet);
  gst_object_unref (src);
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
  g_assert_nonnull (gst_element_factory_find ("mavsink"));

  g_test_init (&argc, &argv, NULL);

  g_test_add_func (
      "/mavstream/mavsink/serial/writes-frame",
      test_mavsink_serial_writes_frame);

  argc = g_test_run ();
  gst_object_unref (plugin);

  return argc;
}