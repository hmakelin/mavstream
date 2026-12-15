#include <gio/gio.h>
#include <gst/app/gstappsink.h>
#include <gst/app/gstappsrc.h>
#include <gst/gst.h>
#include <math.h>
#include <string.h>

#include "gstmavframeparser.h"

#define PRESSURE_UPDATED (1u << 9)
#define ALTITUDE_UPDATED (1u << 11)
#define PULL_TIMEOUT (2 * GST_SECOND)
#define WAIT_US (3 * G_USEC_PER_SEC)

typedef struct {
  GSocketListener *listener;
  GCancellable *cancel;
  GThread *thread;
  gchar *url;
  gboolean bad_json, stall;
  gint requests, responses;
  GMutex lock;
  gchar *request_line;
} MockServer;

typedef struct {
  GstElement *pipeline, *weather;
  GstAppSrc *imu, *position;
  GstAppSink *imu_out, *position_out;
} Fixture;

static gpointer
server_worker (gpointer data)
{
  MockServer *server = data;

  while (!g_cancellable_is_cancelled (server->cancel)) {
    GSocketConnection *connection = g_socket_listener_accept (server->listener,
        NULL, server->cancel, NULL);
    GDataInputStream *input;
    GOutputStream *output;
    gchar *line, *body, *response;
    gsize written;

    if (connection == NULL)
      break;
    input = g_data_input_stream_new (g_io_stream_get_input_stream (G_IO_STREAM (connection)));
    output = g_io_stream_get_output_stream (G_IO_STREAM (connection));
    line = g_data_input_stream_read_line (input, NULL, server->cancel, NULL);
    if (line != NULL) {
      g_mutex_lock (&server->lock);
      g_free (server->request_line);
      server->request_line = line;
      g_mutex_unlock (&server->lock);
      while ((line = g_data_input_stream_read_line (input, NULL, server->cancel, NULL)) != NULL) {
        gboolean end = line[0] == '\0' || (line[0] == '\r' && line[1] == '\0');
        g_free (line);
        if (end)
          break;
      }
      g_atomic_int_inc (&server->requests);
      while (server->stall && !g_cancellable_is_cancelled (server->cancel))
        g_usleep (10000);
      body = server->bad_json ? g_strdup ("{invalid json") :
          g_strdup_printf ("{\"current\":{\"time\":%" G_GINT64_FORMAT
              ",\"pressure_msl\":1000}}", g_get_real_time () / G_USEC_PER_SEC);
      response = g_strdup_printf ("HTTP/1.1 200 OK\r\nContent-Type: application/json\r\n"
          "Content-Length: %" G_GSIZE_FORMAT "\r\nConnection: close\r\n\r\n%s",
          strlen (body), body);
        if (g_output_stream_write_all (output, response, strlen (response), &written,
            server->cancel, NULL))
          g_atomic_int_inc (&server->responses);
      g_free (response);
      g_free (body);
    }
    g_object_unref (input);
    g_io_stream_close (G_IO_STREAM (connection), NULL, NULL);
    g_object_unref (connection);
  }
  return NULL;
}

static MockServer *
server_new (gboolean bad_json, gboolean stall)
{
  MockServer *server = g_new0 (MockServer, 1);
  GInetAddress *loopback = g_inet_address_new_loopback (G_SOCKET_FAMILY_IPV4);
  GSocketAddress *address = g_inet_socket_address_new (loopback, 0), *bound = NULL;
  GError *error = NULL;

  server->listener = g_socket_listener_new ();
  server->cancel = g_cancellable_new ();
  server->bad_json = bad_json;
  server->stall = stall;
  g_mutex_init (&server->lock);
  g_assert_true (g_socket_listener_add_address (server->listener, address,
      G_SOCKET_TYPE_STREAM, G_SOCKET_PROTOCOL_TCP, NULL, &bound, &error));
  g_assert_no_error (error);
  server->url = g_strdup_printf ("http://127.0.0.1:%u/forecast",
      g_inet_socket_address_get_port (G_INET_SOCKET_ADDRESS (bound)));
  g_object_unref (bound);
  g_object_unref (address);
  g_object_unref (loopback);
  server->thread = g_thread_new ("mock-weather", server_worker, server);
  return server;
}

static void
server_free (MockServer *server)
{
  g_cancellable_cancel (server->cancel);
  g_thread_join (server->thread);
  g_socket_listener_close (server->listener);
  g_object_unref (server->listener);
  g_object_unref (server->cancel);
  g_mutex_clear (&server->lock);
  g_free (server->request_line);
  g_free (server->url);
  g_free (server);
}

static Fixture
fixture_new (const gchar *url, gboolean position_output)
{
  Fixture fixture = { 0 };
  GstCaps *caps = gst_caps_from_string ("application/x-mavlink");
  GstElement *imu = gst_element_factory_make ("appsrc", NULL);
  GstElement *position = gst_element_factory_make ("appsrc", NULL);
  GstElement *imu_out = gst_element_factory_make ("appsink", NULL);
  GstElement *position_out = position_output ? gst_element_factory_make ("appsink", NULL) : NULL;

  fixture.pipeline = gst_pipeline_new (NULL);
  fixture.weather = gst_element_factory_make ("mavweather", NULL);
  g_assert_nonnull (fixture.pipeline);
  g_assert_nonnull (fixture.weather);
  g_assert_nonnull (imu);
  g_assert_nonnull (position);
  g_assert_nonnull (imu_out);
  g_object_set (fixture.weather, "api-url", url, "refresh-interval-s", 60u,
      "max-weather-age-s", 60u, NULL);
  g_object_set (imu, "caps", caps, "format", GST_FORMAT_TIME, NULL);
  g_object_set (position, "caps", caps, "format", GST_FORMAT_TIME, NULL);
  g_object_set (imu_out, "sync", FALSE, "async", FALSE, NULL);
  gst_caps_unref (caps);
  gst_bin_add_many (GST_BIN (fixture.pipeline), imu, position, fixture.weather, imu_out, NULL);
  g_assert_true (gst_element_link_pads (imu, "src", fixture.weather, "imu"));
  g_assert_true (gst_element_link_pads (fixture.weather, "imu_src", imu_out, "sink"));
  g_assert_true (gst_element_link_pads (position, "src", fixture.weather, "position"));
  if (position_output) {
    g_assert_nonnull (position_out);
    g_object_set (position_out, "sync", FALSE, "async", FALSE, NULL);
    gst_bin_add (GST_BIN (fixture.pipeline), position_out);
    g_assert_true (gst_element_link_pads (fixture.weather, "position_src", position_out, "sink"));
  }
  fixture.imu = GST_APP_SRC (imu);
  fixture.position = GST_APP_SRC (position);
  fixture.imu_out = GST_APP_SINK (imu_out);
  fixture.position_out = GST_APP_SINK (position_out);
  g_assert_cmpint (gst_element_set_state (fixture.pipeline, GST_STATE_PLAYING), !=,
      GST_STATE_CHANGE_FAILURE);
  return fixture;
}

static void
fixture_free (Fixture *fixture)
{
  gint64 start = g_get_monotonic_time ();
  g_assert_cmpint (gst_element_set_state (fixture->pipeline, GST_STATE_NULL), !=,
      GST_STATE_CHANGE_FAILURE);
  g_assert_cmpint (g_get_monotonic_time () - start, <, WAIT_US);
  gst_object_unref (fixture->pipeline);
}

static void
put_float (guint8 *data, float value)
{
  guint32 bits;
  memcpy (&bits, &value, sizeof bits);
  GST_WRITE_UINT32_LE (data, bits);
}

static GstBuffer *
make_frame (guint version, guint msgid, guint length, guint8 extra,
    guint16 flags, float pressure, gboolean signed_frame, gboolean bad_crc)
{
  guint8 frame[128] = { 0 };
  guint header = version == 1 ? 6 : 10;
  guint size = header + length + 2 + (signed_frame ? 13 : 0);
  guint16 crc;
  GstBuffer *buffer;

  g_assert_cmpuint (size, <=, sizeof frame);
  frame[0] = version == 1 ? 0xfe : 0xfd;
  frame[1] = length;
  if (version == 2 && signed_frame)
    frame[2] = 1;
  frame[version == 1 ? 2 : 4] = 17;
  frame[version == 1 ? 3 : 5] = 42;
  frame[version == 1 ? 4 : 6] = 7;
  frame[version == 1 ? 5 : 7] = msgid;
  if (msgid == 105) {
    if (length >= 48)
      put_float (frame + header + 44, pressure);
    if (length >= 56)
      put_float (frame + header + 52, 123.0f);
    if (length >= 61)
      frame[header + 60] = flags & 0xff;
    if (length >= 62)
      frame[header + 61] = flags >> 8;
    if (length >= 63)
      frame[header + 62] = 9;
  } else {
    GST_WRITE_UINT32_LE (frame + header + 4, 601234567);
    GST_WRITE_UINT32_LE (frame + header + 8, 249876543);
  }
  crc = gst_mav_frame_parser_crc_calculate (frame + 1, header - 1 + length);
  crc = gst_mav_frame_parser_crc_accumulate (crc, extra);
  GST_WRITE_UINT16_LE (frame + header + length, crc ^ (bad_crc ? 1 : 0));
  if (signed_frame)
    memset (frame + header + length + 2, 0xa5, 13);
  buffer = gst_buffer_new_allocate (NULL, size, NULL);
  gst_buffer_fill (buffer, 0, frame, size);
  GST_BUFFER_PTS (buffer) = 1234 * GST_MSECOND;
  GST_BUFFER_DTS (buffer) = 1233 * GST_MSECOND;
  GST_BUFFER_DURATION (buffer) = 20 * GST_MSECOND;
  GST_BUFFER_FLAG_SET (buffer, GST_BUFFER_FLAG_DISCONT);
  GST_BUFFER_FLAG_SET (buffer, GST_BUFFER_FLAG_DELTA_UNIT);
  return buffer;
}

static void
assert_valid_frame (GstBuffer *buffer, guint expected_id, guint expected_version)
{
  GstMavFrameParser *parser = gst_mav_frame_parser_new ();
  GstBuffer *parsed = NULL;
  guint32 msgid = 0;
  guint8 version = 0;

  gst_mav_frame_parser_push_buffer (parser, gst_buffer_copy (buffer));
  g_assert_cmpint (gst_mav_frame_parser_next (parser, &parsed, &msgid, &version,
      NULL, NULL), ==, GST_MAV_FRAME_PARSER_HAVE_FRAME);
  g_assert_cmpuint (msgid, ==, expected_id);
  g_assert_cmpuint (version, ==, expected_version);
  gst_buffer_unref (parsed);
  gst_mav_frame_parser_free (parser);
}

static void
check_imu (Fixture *fixture, GstBuffer *input, gboolean enriched, double reference)
{
  GstSample *sample;
  GstBuffer *output;
  GstMapInfo in_map, out_map;
  guint8 expected[128];
  guint header, length;
  guint16 crc, flags;
  guint32 bits;
  float pressure, altitude;

  g_assert_cmpint (gst_app_src_push_buffer (fixture->imu, gst_buffer_ref (input)), ==, GST_FLOW_OK);
  sample = gst_app_sink_try_pull_sample (fixture->imu_out, PULL_TIMEOUT);
  g_assert_nonnull (sample);
  output = gst_sample_get_buffer (sample);
  g_assert_cmpuint (GST_BUFFER_PTS (output), ==, GST_BUFFER_PTS (input));
  g_assert_cmpuint (GST_BUFFER_DTS (output), ==, GST_BUFFER_DTS (input));
  g_assert_cmpuint (GST_BUFFER_DURATION (output), ==, GST_BUFFER_DURATION (input));
  g_assert_true (GST_BUFFER_FLAG_IS_SET (output, GST_BUFFER_FLAG_DISCONT));
  g_assert_true (GST_BUFFER_FLAG_IS_SET (output, GST_BUFFER_FLAG_DELTA_UNIT));
  g_assert_true (gst_buffer_map (input, &in_map, GST_MAP_READ));
  g_assert_true (gst_buffer_map (output, &out_map, GST_MAP_READ));
  g_assert_cmpuint (in_map.size, <=, sizeof expected);
  memcpy (expected, in_map.data, in_map.size);
  header = expected[0] == 0xfe ? 6 : 10;
  length = expected[1];
  if (enriched) {
    bits = GST_READ_UINT32_LE (expected + header + 44);
    memcpy (&pressure, &bits, sizeof pressure);
    altitude = (float) (44330.0 * (1.0 - pow ((double) pressure / reference, 0.1903)));
    put_float (expected + header + 52, altitude);
    flags = GST_READ_UINT16_LE (expected + header + 60);
    GST_WRITE_UINT16_LE (expected + header + 60, flags | ALTITUDE_UPDATED);
    crc = gst_mav_frame_parser_crc_calculate (expected + 1, header - 1 + length);
    crc = gst_mav_frame_parser_crc_accumulate (crc, 93);
    GST_WRITE_UINT16_LE (expected + header + length, crc);
  }
  g_assert_cmpmem (out_map.data, out_map.size, expected, in_map.size);
  gst_buffer_unmap (output, &out_map);
  gst_buffer_unmap (input, &in_map);
  if (enriched)
    assert_valid_frame (output, 105, header == 6 ? 1 : 2);
  gst_sample_unref (sample);
  gst_buffer_unref (input);
}

static gboolean
weather_available (Fixture *fixture)
{
  gboolean available = FALSE;
  g_object_get (fixture->weather, "weather-available", &available, NULL);
  return available;
}

static void
send_position (Fixture *fixture, gint32 latitude, gint32 longitude)
{
  GstBuffer *buffer = make_frame (2, 33, 28, 104, 0, 0, FALSE, FALSE);
  GstSample *sample;
  GstMapInfo expected, actual;
  guint16 crc;

  g_assert_true (gst_buffer_map (buffer, &expected, GST_MAP_WRITE));
  GST_WRITE_UINT32_LE (expected.data + 14, (guint32) latitude);
  GST_WRITE_UINT32_LE (expected.data + 18, (guint32) longitude);
  crc = gst_mav_frame_parser_crc_calculate (expected.data + 1, 37);
  crc = gst_mav_frame_parser_crc_accumulate (crc, 104);
  GST_WRITE_UINT16_LE (expected.data + 38, crc);
  gst_buffer_unmap (buffer, &expected);
  assert_valid_frame (buffer, 33, 2);
  g_assert_cmpint (gst_app_src_push_buffer (fixture->position, gst_buffer_ref (buffer)), ==,
      GST_FLOW_OK);
  if (fixture->position_out != NULL) {
    sample = gst_app_sink_try_pull_sample (fixture->position_out, PULL_TIMEOUT);
    g_assert_nonnull (sample);
    g_assert_true (gst_buffer_map (buffer, &expected, GST_MAP_READ));
    g_assert_true (gst_buffer_map (gst_sample_get_buffer (sample), &actual, GST_MAP_READ));
    g_assert_cmpmem (expected.data, expected.size, actual.data, actual.size);
    gst_buffer_unmap (gst_sample_get_buffer (sample), &actual);
    gst_buffer_unmap (buffer, &expected);
    gst_sample_unref (sample);
  }
  gst_buffer_unref (buffer);
}

static void
test_fallback_and_frames (void)
{
  Fixture fixture = fixture_new ("http://127.0.0.1:0/forecast", FALSE);
  guint version;

  g_assert_false (weather_available (&fixture));
  send_position (&fixture, 601234567, 249876543);
  for (version = 1; version <= 2; version++) {
    check_imu (&fixture, make_frame (version, 105, 62, 93,
        PRESSURE_UPDATED | 0x41, 950, FALSE, FALSE), TRUE, 1013.25);
    check_imu (&fixture, make_frame (version, 105, 61, 93,
        PRESSURE_UPDATED | 0x41, 950, FALSE, FALSE), FALSE, 0);
    check_imu (&fixture, make_frame (version, 105, 62, 93,
        0x41, 950, FALSE, FALSE), FALSE, 0);
    check_imu (&fixture, make_frame (version, 105, 62, 93,
        PRESSURE_UPDATED, 950, FALSE, TRUE), FALSE, 0);
    check_imu (&fixture, make_frame (version, 105, 62, 93,
        PRESSURE_UPDATED, NAN, FALSE, FALSE), FALSE, 0);
    check_imu (&fixture, make_frame (version, 105, 62, 93,
        PRESSURE_UPDATED, 99, FALSE, FALSE), FALSE, 0);
    check_imu (&fixture, make_frame (version, 105, 62, 93,
        PRESSURE_UPDATED, 1201, FALSE, FALSE), FALSE, 0);
  }
  check_imu (&fixture, make_frame (2, 105, 63, 93,
      PRESSURE_UPDATED | 0x41, 950, FALSE, FALSE), TRUE, 1013.25);
  check_imu (&fixture, make_frame (2, 105, 62, 93,
      PRESSURE_UPDATED, 950, TRUE, FALSE), FALSE, 0);
  fixture_free (&fixture);
}

static void
test_weather_and_burst (void)
{
  MockServer *server = server_new (FALSE, FALSE);
  Fixture fixture = fixture_new (server->url, TRUE);
  gint64 deadline;
  guint index;

  send_position (&fixture, 601234567, 249876543);
  deadline = g_get_monotonic_time () + WAIT_US;
  while (!weather_available (&fixture) && g_get_monotonic_time () < deadline)
    g_usleep (10000);
  g_assert_true (weather_available (&fixture));
  check_imu (&fixture, make_frame (2, 105, 62, 93,
      PRESSURE_UPDATED | 0x41, 950, FALSE, FALSE), TRUE, 1000);
  for (index = 0; index < 30; index++) {
    send_position (&fixture, 601234567, 249876543);
    check_imu (&fixture, make_frame (2, 105, 62, 93,
        PRESSURE_UPDATED, 950, FALSE, FALSE), TRUE, 1000);
  }
  g_assert_cmpint (g_atomic_int_get (&server->requests), ==, 1);
  g_mutex_lock (&server->lock);
  g_assert_nonnull (server->request_line);
  g_assert_nonnull (strstr (server->request_line, "GET /forecast?"));
  g_assert_nonnull (strstr (server->request_line, "latitude="));
  g_assert_nonnull (strstr (server->request_line, "longitude="));
  g_assert_nonnull (strstr (server->request_line, "current=pressure_msl"));
  g_assert_nonnull (strstr (server->request_line, "timeformat=unixtime"));
  g_assert_null (strstr (server->request_line, "apikey="));
  g_mutex_unlock (&server->lock);
  send_position (&fixture, -300000000, 249876543);
  g_assert_false (weather_available (&fixture));
  check_imu (&fixture, make_frame (2, 105, 62, 93,
      PRESSURE_UPDATED, 950, FALSE, FALSE), TRUE, 1013.25);
  g_assert_cmpint (g_atomic_int_get (&server->requests), ==, 1);
  fixture_free (&fixture);
  server_free (server);
}

static void
test_bad_json (void)
{
  MockServer *server = server_new (TRUE, FALSE);
  Fixture fixture = fixture_new (server->url, FALSE);
  gint64 deadline;

  send_position (&fixture, 601234567, 249876543);
  deadline = g_get_monotonic_time () + WAIT_US;
  while (g_atomic_int_get (&server->responses) == 0 && g_get_monotonic_time () < deadline)
    g_usleep (10000);
  g_assert_cmpint (g_atomic_int_get (&server->requests), ==, 1);
  g_assert_cmpint (g_atomic_int_get (&server->responses), ==, 1);
  deadline = g_get_monotonic_time () + 200 * G_TIME_SPAN_MILLISECOND;
  while (g_get_monotonic_time () < deadline) {
    g_assert_false (weather_available (&fixture));
    g_usleep (10000);
  }
  check_imu (&fixture, make_frame (2, 105, 62, 93,
      PRESSURE_UPDATED, 950, FALSE, FALSE), TRUE, 1013.25);
  fixture_free (&fixture);
  server_free (server);
}

static void
test_stalled_request (void)
{
  MockServer *server = server_new (FALSE, TRUE);
  Fixture fixture = fixture_new (server->url, FALSE);
  gint64 deadline;

  send_position (&fixture, 601234567, 249876543);
  deadline = g_get_monotonic_time () + WAIT_US;
  while (g_atomic_int_get (&server->requests) == 0 && g_get_monotonic_time () < deadline)
    g_usleep (10000);
  g_assert_cmpint (g_atomic_int_get (&server->requests), ==, 1);
  g_assert_false (weather_available (&fixture));
  check_imu (&fixture, make_frame (2, 105, 62, 93,
      PRESSURE_UPDATED, 950, FALSE, FALSE), TRUE, 1013.25);
  fixture_free (&fixture);
  server_free (server);
}

int
main (int argc, char **argv)
{
  GstPlugin *plugin;
  GError *error = NULL;
  int result;

  g_unsetenv ("OPEN_METEO_API_KEY");
  g_setenv ("NO_PROXY", "*", TRUE);
  g_setenv ("no_proxy", "*", TRUE);
  gst_init (&argc, &argv);
  plugin = gst_plugin_load_file (MAVSTREAM_PLUGIN_FILE, &error);
  g_assert_no_error (error);
  g_assert_nonnull (plugin);
  g_test_init (&argc, &argv, NULL);
  g_test_add_func ("/mavweather/fallback-frames", test_fallback_and_frames);
  g_test_add_func ("/mavweather/weather-burst", test_weather_and_burst);
  g_test_add_func ("/mavweather/bad-json", test_bad_json);
  g_test_add_func ("/mavweather/stalled-request", test_stalled_request);
  result = g_test_run ();
  gst_object_unref (plugin);
  return result;
}