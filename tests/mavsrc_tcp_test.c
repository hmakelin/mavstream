#include <gio/gio.h>
#include <gst/app/gstappsink.h>
#include <gst/gst.h>

#ifndef MAVSTREAM_PLUGIN_FILE
#error "MAVSTREAM_PLUGIN_FILE must be defined by the build"
#endif

#define TEST_TIMEOUT_US (2 * G_USEC_PER_SEC)

typedef struct {
  GSocketListener *listener;
  GBytes *first_chunk;
  GBytes *second_chunk;
} TestTcpServer;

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

static GBytes *
concat_bytes (GBytes *first, GBytes *second)
{
  GByteArray *bytes;
  gconstpointer first_data;
  gconstpointer second_data;
  gsize first_size;
  gsize second_size;

  bytes = g_byte_array_new ();
  first_data = g_bytes_get_data (first, &first_size);
  second_data = g_bytes_get_data (second, &second_size);
  g_byte_array_append (bytes, first_data, first_size);
  g_byte_array_append (bytes, second_data, second_size);

  return g_byte_array_free_to_bytes (bytes);
}

static gpointer
run_tcp_server (gpointer user_data)
{
  TestTcpServer *server = user_data;
  GSocketConnection *connection;
  GOutputStream *output;
  GError *error = NULL;
  gconstpointer data;
  gsize size;
  gsize written = 0;

  connection = g_socket_listener_accept (server->listener, NULL, NULL, &error);
  g_assert_no_error (error);
  g_assert_nonnull (connection);

  output = g_io_stream_get_output_stream (G_IO_STREAM (connection));
  g_assert_nonnull (output);

  data = g_bytes_get_data (server->first_chunk, &size);
  g_assert_true (g_output_stream_write_all (output, data, size, &written, NULL, &error));
  g_assert_no_error (error);
  g_assert_cmpuint (written, ==, size);
  g_assert_true (g_output_stream_flush (output, NULL, &error));
  g_assert_no_error (error);

  if (server->second_chunk != NULL) {
    g_usleep (100 * 1000);
    data = g_bytes_get_data (server->second_chunk, &size);
    g_assert_true (g_output_stream_write_all (output, data, size, &written, NULL, &error));
    g_assert_no_error (error);
    g_assert_cmpuint (written, ==, size);
    g_assert_true (g_output_stream_flush (output, NULL, &error));
    g_assert_no_error (error);
  }

  g_assert_true (g_io_stream_close (G_IO_STREAM (connection), NULL, &error));
  g_assert_no_error (error);
  g_object_unref (connection);

  return NULL;
}

static guint16
start_tcp_server (TestTcpServer *server)
{
  GError *error = NULL;
  guint16 port;

  server->listener = g_socket_listener_new ();
  port = g_socket_listener_add_any_inet_port (server->listener, NULL, &error);
  g_assert_no_error (error);
  g_assert_cmpuint (port, >, 0);

  return port;
}

static GstElement *
create_tcp_pipeline (guint16 port)
{
  GstElement *pipeline;
  gchar *description;
  GError *error = NULL;

  description = g_strdup_printf (
      "mavsrc transport=tcp-client host=127.0.0.1 port=%u ! appsink name=sink emit-signals=false sync=false async=false max-buffers=8 drop=false",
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
test_mavsrc_tcp_accepts_valid_heartbeat (void)
{
  TestTcpServer server = {0};
  guint16 port;
  GThread *thread;
  GstElement *pipeline;
  GstAppSink *sink;
  GstSample *sample;
  GBytes *packet;

  packet = build_heartbeat_v1_packet ();
  server.first_chunk = g_bytes_ref (packet);
  server.second_chunk = NULL;
  port = start_tcp_server (&server);
  thread = g_thread_new ("tcp-server", run_tcp_server, &server);

  pipeline = create_tcp_pipeline (port);
  sink = get_appsink (pipeline);
  start_pipeline (pipeline);

  sample = gst_app_sink_try_pull_sample (sink, TEST_TIMEOUT_US);
  g_assert_nonnull (sample);

  gst_sample_unref (sample);
  gst_object_unref (sink);
  stop_pipeline (pipeline);
  g_thread_join (thread);
  g_object_unref (server.listener);
  g_bytes_unref (server.first_chunk);
  g_bytes_unref (packet);
}

static void
test_mavsrc_tcp_emits_packed_frames (void)
{
  TestTcpServer server = {0};
  guint16 port;
  GThread *thread;
  GstElement *pipeline;
  GstAppSink *sink;
  GstSample *sample;
  GBytes *packet;

  packet = build_heartbeat_v1_packet ();
  server.first_chunk = concat_bytes (packet, packet);
  server.second_chunk = NULL;
  port = start_tcp_server (&server);
  thread = g_thread_new ("tcp-server", run_tcp_server, &server);

  pipeline = create_tcp_pipeline (port);
  sink = get_appsink (pipeline);
  start_pipeline (pipeline);

  sample = gst_app_sink_try_pull_sample (sink, TEST_TIMEOUT_US);
  g_assert_nonnull (sample);
  gst_sample_unref (sample);

  sample = gst_app_sink_try_pull_sample (sink, TEST_TIMEOUT_US);
  g_assert_nonnull (sample);
  gst_sample_unref (sample);

  gst_object_unref (sink);
  stop_pipeline (pipeline);
  g_thread_join (thread);
  g_object_unref (server.listener);
  g_bytes_unref (server.first_chunk);
  g_bytes_unref (packet);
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
      "/mavstream/mavsrc/tcp/accepts-valid-heartbeat",
      test_mavsrc_tcp_accepts_valid_heartbeat);
  g_test_add_func (
      "/mavstream/mavsrc/tcp/packed-frames",
      test_mavsrc_tcp_emits_packed_frames);

  argc = g_test_run ();
  gst_object_unref (plugin);

  return argc;
}