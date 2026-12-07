#include <gio/gio.h>
#include <gst/app/gstappsink.h>
#include <gst/gst.h>

#ifndef MAVSTREAM_PLUGIN_FILE
#error "MAVSTREAM_PLUGIN_FILE must be defined by the build"
#endif

#define TEST_TIMEOUT (5 * GST_SECOND)
#define CONNECT_RETRY_LIMIT 40
#define CONNECT_RETRY_DELAY_US (50 * 1000)

typedef struct {
  guint16 port;
  GBytes *first_chunk;
  GBytes *second_chunk;
  GAsyncQueue *release;
} TestTcpClient;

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

static gpointer
run_tcp_client (gpointer user_data)
{
  TestTcpClient *client = user_data;
  GSocketConnection *connection;
  GOutputStream *output;
  GError *error = NULL;
  gconstpointer data;
  gsize size;
  gsize written = 0;

  connection = connect_test_client (client->port);
  output = g_io_stream_get_output_stream (G_IO_STREAM (connection));
  g_assert_nonnull (output);

  data = g_bytes_get_data (client->first_chunk, &size);
  g_assert_true (g_output_stream_write_all (output, data, size, &written, NULL, &error));
  g_assert_no_error (error);
  g_assert_cmpuint (written, ==, size);
  g_assert_true (g_output_stream_flush (output, NULL, &error));
  g_assert_no_error (error);

  if (client->second_chunk != NULL) {
    g_usleep (100 * 1000);
    data = g_bytes_get_data (client->second_chunk, &size);
    g_assert_true (g_output_stream_write_all (output, data, size, &written, NULL, &error));
    g_assert_no_error (error);
    g_assert_cmpuint (written, ==, size);
    g_assert_true (g_output_stream_flush (output, NULL, &error));
    g_assert_no_error (error);
  }

  g_async_queue_pop (client->release);
  g_assert_true (g_io_stream_close (G_IO_STREAM (connection), NULL, &error));
  g_assert_no_error (error);
  g_object_unref (connection);
  return NULL;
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

static GstElement *
create_tcp_server_pipeline (guint16 port)
{
  GstElement *pipeline;
  gchar *description;
  GError *error = NULL;

  description = g_strdup_printf (
      "mavsrc name=source transport=tcp-server address=127.0.0.1 port=%u ! appsink name=sink emit-signals=false sync=false async=false max-buffers=8 drop=false",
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

  sample = gst_app_sink_try_pull_sample (sink, TEST_TIMEOUT);
  g_assert_nonnull (sample);
  gst_sample_unref (sample);
}

static void
test_mavsrc_tcp_server_accepts_valid_heartbeat (void)
{
  TestTcpClient client = {0};
  guint16 port;
  GstElement *pipeline;
  GstAppSink *sink;
  GBytes *packet;
  GThread *thread;

  packet = build_heartbeat_v1_packet ();
  client.first_chunk = g_bytes_ref (packet);
  client.second_chunk = NULL;
  client.release = g_async_queue_new ();
  port = reserve_tcp_port ();
  client.port = port;

  pipeline = create_tcp_server_pipeline (port);
  sink = get_appsink (pipeline);
  start_pipeline (pipeline);

  thread = g_thread_new ("tcp-client", run_tcp_client, &client);
  assert_sample_available (sink);
  g_async_queue_push (client.release, client.release);
  g_thread_join (thread);

  gst_object_unref (sink);
  stop_pipeline (pipeline);
  g_async_queue_unref (client.release);
  g_bytes_unref (client.first_chunk);
  g_bytes_unref (packet);
}

static void
source_removed (GstBin *bin, GstElement *element, gpointer user_data)
{
  GAsyncQueue *removed = user_data;

  (void) bin;
  (void) element;
  g_async_queue_push (removed, removed);
}

static void
test_mavsrc_tcp_server_accepts_reconnect (void)
{
  TestTcpClient first_client = {0};
  TestTcpClient second_client = {0};
  guint16 port;
  GstElement *pipeline;
  GstElement *source;
  GstAppSink *sink;
  GBytes *packet;
  GAsyncQueue *removed;
  gulong handler;
  GThread *thread;

  packet = build_heartbeat_v1_packet ();
  first_client.first_chunk = g_bytes_ref (packet);
  second_client.first_chunk = g_bytes_ref (packet);
  first_client.release = g_async_queue_new ();
  second_client.release = g_async_queue_new ();
  port = reserve_tcp_port ();
  first_client.port = port;
  second_client.port = port;

  pipeline = create_tcp_server_pipeline (port);
  source = gst_bin_get_by_name (GST_BIN (pipeline), "source");
  g_assert_nonnull (source);
  removed = g_async_queue_new ();
  handler = g_signal_connect (source, "element-removed", G_CALLBACK (source_removed), removed);
  sink = get_appsink (pipeline);
  start_pipeline (pipeline);

  thread = g_thread_new ("tcp-client", run_tcp_client, &first_client);
  assert_sample_available (sink);
  g_async_queue_push (first_client.release, first_client.release);
  g_thread_join (thread);
  g_assert_nonnull (g_async_queue_timeout_pop (removed, 5 * G_USEC_PER_SEC));

  thread = g_thread_new ("tcp-client", run_tcp_client, &second_client);
  assert_sample_available (sink);
  g_async_queue_push (second_client.release, second_client.release);
  g_thread_join (thread);

  g_signal_handler_disconnect (source, handler);
  gst_object_unref (sink);
  stop_pipeline (pipeline);
  gst_object_unref (source);
  g_async_queue_unref (removed);
  g_async_queue_unref (first_client.release);
  g_async_queue_unref (second_client.release);
  g_bytes_unref (first_client.first_chunk);
  g_bytes_unref (second_client.first_chunk);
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
      "/mavstream/mavsrc/tcp-server/accepts-valid-heartbeat",
      test_mavsrc_tcp_server_accepts_valid_heartbeat);
  g_test_add_func (
      "/mavstream/mavsrc/tcp-server/reconnect",
      test_mavsrc_tcp_server_accepts_reconnect);

  argc = g_test_run ();
  gst_object_unref (plugin);

  return argc;
}
