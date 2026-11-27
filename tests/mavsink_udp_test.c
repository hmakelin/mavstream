#include <gio/gio.h>
#include <gst/app/gstappsrc.h>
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

static GSocket *
create_udp_receiver (guint16 *port_out)
{
  GSocket *socket;
  GSocketAddress *address;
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
  *port_out = g_inet_socket_address_get_port (G_INET_SOCKET_ADDRESS (address));
  g_object_unref (address);

  return socket;
}

static GstElement *
create_pipeline (guint16 port)
{
  GstElement *pipeline;
  gchar *description;
  GError *error = NULL;

  description = g_strdup_printf (
      "appsrc name=src caps=application/x-mavlink format=time ! mavsink host=127.0.0.1 port=%u",
      port);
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
receive_udp_packet (GSocket *socket)
{
  guint8 buffer[512];
  GError *error = NULL;
  gssize bytes_read;

  g_assert_true (
      g_socket_condition_timed_wait (socket, G_IO_IN, TEST_TIMEOUT_US, NULL, &error));
  g_assert_no_error (error);

  bytes_read = g_socket_receive (socket, (gchar *) buffer, sizeof (buffer), NULL, &error);
  g_assert_no_error (error);
  g_assert_cmpint (bytes_read, >, 0);

  return g_bytes_new (buffer, bytes_read);
}

static void
test_mavsink_udp_writes_frame (void)
{
  guint16 port;
  GSocket *receiver;
  GstElement *pipeline;
  GstAppSrc *src;
  GBytes *packet;
  GBytes *received;

  receiver = create_udp_receiver (&port);
  pipeline = create_pipeline (port);
  src = get_appsrc (pipeline);
  start_pipeline (pipeline);

  packet = build_heartbeat_v1_packet ();
  push_frame (src, packet);
  received = receive_udp_packet (receiver);

  g_assert_true (g_bytes_equal (packet, received));

  g_bytes_unref (received);
  g_bytes_unref (packet);
  gst_object_unref (src);
  stop_pipeline (pipeline);
  g_object_unref (receiver);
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
      "/mavstream/mavsink/udp/writes-frame",
      test_mavsink_udp_writes_frame);

  argc = g_test_run ();
  gst_object_unref (plugin);

  return argc;
}