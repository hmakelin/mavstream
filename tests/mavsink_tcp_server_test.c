#include <gio/gio.h>
#include <gst/app/gstappsrc.h>
#include <gst/gst.h>

#ifndef MAVSTREAM_PLUGIN_FILE
#error "MAVSTREAM_PLUGIN_FILE must be defined by the build"
#endif

#define TEST_TIMEOUT_US (5 * G_USEC_PER_SEC)
#define CONNECT_RETRY_LIMIT 40
#define CONNECT_RETRY_DELAY_US (50 * 1000)
#define CLIENT_SETTLE_DELAY_US (100 * 1000)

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

static guint16
reserve_tcp_port (void)
{
  GSocketListener *listener;
  GError *error = NULL;
  guint16 port;

  listener = g_socket_listener_new ();
  port = g_socket_listener_add_any_inet_port (listener, NULL, &error);
  g_assert_no_error (error);
  g_assert_cmpuint (port, >, 0);
  g_object_unref (listener);

  return port;
}

static GSocketConnection *
connect_test_client (guint16 port)
{
  GSocketClient *client;
  GSocketConnection *connection = NULL;
  guint attempt;

  client = g_socket_client_new ();

  for (attempt = 0; attempt < CONNECT_RETRY_LIMIT; attempt++) {
    GError *error = NULL;

    connection = g_socket_client_connect_to_host (
        client,
        "127.0.0.1",
        port,
        NULL,
        &error);
    if (connection != NULL) {
      g_assert_no_error (error);
      break;
    }

    g_clear_error (&error);
    g_usleep (CONNECT_RETRY_DELAY_US);
  }

  g_object_unref (client);
  g_assert_nonnull (connection);

  return connection;
}

static GBytes *
read_exact_bytes (GSocketConnection *connection, gsize expected_size)
{
  GInputStream *input;
  GError *error = NULL;
  guint8 *buffer;
  gsize bytes_read = 0;

  input = g_io_stream_get_input_stream (G_IO_STREAM (connection));
  g_assert_nonnull (input);

  buffer = g_malloc (expected_size);
  g_assert_true (g_input_stream_read_all (
      input,
      buffer,
      expected_size,
      &bytes_read,
      NULL,
      &error));
  g_assert_no_error (error);
  g_assert_cmpuint (bytes_read, ==, expected_size);

  return g_bytes_new_take (buffer, expected_size);
}

static GstElement *
create_pipeline (guint16 port)
{
  GstElement *pipeline;
  gchar *description;
  GError *error = NULL;

  description = g_strdup_printf (
      "appsrc name=src caps=application/x-mavlink format=time ! mavsink transport=tcp-server address=127.0.0.1 port=%u",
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

  g_usleep (100 * 1000);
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

static void
test_mavsink_tcp_server_writes_frame (void)
{
  guint16 port;
  GstElement *pipeline;
  GstAppSrc *src;
  GSocketConnection *client;
  GBytes *packet;
  GBytes *received;

  port = reserve_tcp_port ();
  pipeline = create_pipeline (port);
  src = get_appsrc (pipeline);
  start_pipeline (pipeline);

  client = connect_test_client (port);
  g_usleep (CLIENT_SETTLE_DELAY_US);
  packet = build_heartbeat_v1_packet ();
  push_frame (src, packet);
  received = read_exact_bytes (client, g_bytes_get_size (packet));

  g_assert_true (g_bytes_equal (packet, received));

  g_bytes_unref (received);
  g_bytes_unref (packet);
  g_assert_true (g_io_stream_close (G_IO_STREAM (client), NULL, NULL));
  g_object_unref (client);
  gst_object_unref (src);
  stop_pipeline (pipeline);
}

static void
test_mavsink_tcp_server_accepts_reconnect (void)
{
  guint16 port;
  GstElement *pipeline;
  GstAppSrc *src;
  GSocketConnection *first_client;
  GSocketConnection *second_client;
  GBytes *packet;
  GBytes *received;

  port = reserve_tcp_port ();
  pipeline = create_pipeline (port);
  src = get_appsrc (pipeline);
  start_pipeline (pipeline);

  packet = build_heartbeat_v1_packet ();

  first_client = connect_test_client (port);
  g_usleep (CLIENT_SETTLE_DELAY_US);
  push_frame (src, packet);
  received = read_exact_bytes (first_client, g_bytes_get_size (packet));
  g_assert_true (g_bytes_equal (packet, received));
  g_bytes_unref (received);
  g_assert_true (g_io_stream_close (G_IO_STREAM (first_client), NULL, NULL));
  g_object_unref (first_client);

  second_client = connect_test_client (port);
  g_usleep (CLIENT_SETTLE_DELAY_US);
  push_frame (src, packet);
  received = read_exact_bytes (second_client, g_bytes_get_size (packet));
  g_assert_true (g_bytes_equal (packet, received));

  g_bytes_unref (received);
  g_bytes_unref (packet);
  g_assert_true (g_io_stream_close (G_IO_STREAM (second_client), NULL, NULL));
  g_object_unref (second_client);
  gst_object_unref (src);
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
  g_assert_nonnull (gst_element_factory_find ("mavsink"));

  g_test_init (&argc, &argv, NULL);

  g_test_add_func (
      "/mavstream/mavsink/tcp-server/writes-frame",
      test_mavsink_tcp_server_writes_frame);
  g_test_add_func (
      "/mavstream/mavsink/tcp-server/reconnect",
      test_mavsink_tcp_server_accepts_reconnect);

  argc = g_test_run ();
  gst_object_unref (plugin);

  return argc;
}