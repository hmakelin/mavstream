#include <gio/gio.h>
#include <gst/app/gstappsink.h>
#include <gst/gst.h>

#ifndef MAVSTREAM_PLUGIN_FILE
#error "MAVSTREAM_PLUGIN_FILE must be defined by the build"
#endif

#define TEST_TIMEOUT_US (2 * G_USEC_PER_SEC)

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

static guint16
reserve_udp_port (void)
{
  GSocket *socket;
  GSocketAddress *address;
  guint16 port;
  GError *error = NULL;

  socket = g_socket_new (
      G_SOCKET_FAMILY_IPV4,
      G_SOCKET_TYPE_DATAGRAM,
      G_SOCKET_PROTOCOL_UDP,
      &error);
  g_assert_no_error (error);
  g_assert_nonnull (socket);

  address = g_inet_socket_address_new_from_string ("127.0.0.1", 0);
  g_assert_true (g_socket_bind (socket, address, TRUE, &error));
  g_assert_no_error (error);
  g_object_unref (address);

  address = g_socket_get_local_address (socket, &error);
  g_assert_no_error (error);
  g_assert_nonnull (address);
  port = g_inet_socket_address_get_port (G_INET_SOCKET_ADDRESS (address));

  g_object_unref (address);
  g_object_unref (socket);

  return port;
}

static GstElement *
create_pipeline (guint16 port)
{
  GstElement *pipeline;
  gchar *description;
  GError *error = NULL;

  description = g_strdup_printf (
      "mavsrc address=127.0.0.1 port=%u ! appsink name=sink emit-signals=false sync=false async=false max-buffers=4 drop=false",
      port);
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

  g_usleep (100 * 1000);
}

static void
send_udp_packet (guint16 port, GBytes *packet)
{
  GSocket *socket;
  GSocketAddress *address;
  GError *error = NULL;
  gconstpointer data;
  gsize size;
  gssize written;

  socket = g_socket_new (
      G_SOCKET_FAMILY_IPV4,
      G_SOCKET_TYPE_DATAGRAM,
      G_SOCKET_PROTOCOL_UDP,
      &error);
  g_assert_no_error (error);
  g_assert_nonnull (socket);

  address = g_inet_socket_address_new_from_string ("127.0.0.1", port);
  data = g_bytes_get_data (packet, &size);
  written = g_socket_send_to (socket, address, data, size, NULL, &error);
  g_assert_no_error (error);
  g_assert_cmpint (written, ==, (gssize) size);

  g_object_unref (address);
  g_object_unref (socket);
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
test_mavsrc_udp_accepts_valid_heartbeat (void)
{
  guint16 port;
  GstElement *pipeline;
  GstAppSink *sink;
  GstSample *sample;
  GstCaps *caps;
  GstCaps *expected_caps;
  GBytes *packet;

  port = reserve_udp_port ();
  pipeline = create_pipeline (port);
  sink = get_appsink (pipeline);

  start_pipeline (pipeline);

  packet = build_heartbeat_v1_packet (FALSE);
  send_udp_packet (port, packet);
  sample = gst_app_sink_try_pull_sample (sink, TEST_TIMEOUT_US);

  g_assert_nonnull (sample);
  caps = gst_sample_get_caps (sample);
  expected_caps = gst_caps_new_empty_simple ("application/x-mavlink");
  g_assert_nonnull (caps);
  g_assert_true (gst_caps_is_equal (caps, expected_caps));

  gst_caps_unref (expected_caps);
  gst_sample_unref (sample);
  g_bytes_unref (packet);
  gst_object_unref (sink);
  stop_pipeline (pipeline);
}

static void
test_mavsrc_udp_drops_invalid_checksum (void)
{
  guint16 port;
  GstElement *pipeline;
  GstAppSink *sink;
  GstSample *sample;
  GBytes *packet;

  port = reserve_udp_port ();
  pipeline = create_pipeline (port);
  sink = get_appsink (pipeline);

  start_pipeline (pipeline);

  packet = build_heartbeat_v1_packet (TRUE);
  send_udp_packet (port, packet);
  sample = gst_app_sink_try_pull_sample (sink, 500 * GST_MSECOND);

  g_assert_null (sample);

  g_bytes_unref (packet);
  gst_object_unref (sink);
  stop_pipeline (pipeline);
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
      "/mavstream/mavsrc/udp/accepts-valid-heartbeat",
      test_mavsrc_udp_accepts_valid_heartbeat);
  g_test_add_func (
      "/mavstream/mavsrc/udp/drops-invalid-checksum",
      test_mavsrc_udp_drops_invalid_checksum);

  argc = g_test_run ();
  gst_object_unref (plugin);

  return argc;
}