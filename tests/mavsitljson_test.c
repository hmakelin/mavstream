#include <gio/gio.h>
#include <gst/app/gstappsrc.h>
#include <gst/gst.h>
#include <json-c/json.h>
#include <math.h>
#include <string.h>

#include "gstmavframeparser.h"

typedef struct {
  GstElement *pipeline, *sink;
  GstAppSrc *src;
  GSocket *peer;
  GSocketAddress *destination;
} Fixture;

static void
put_float (guint8 *data, float value)
{
  guint32 bits;
  memcpy (&bits, &value, sizeof bits);
  GST_WRITE_UINT32_LE (data, bits);
}

static GstBuffer *
frame (guint message, const guint8 *payload, guint length, gboolean v2)
{
  guint8 bytes[280] = { 0 }, extra;
  guint header = v2 ? 10 : 6;
  guint16 crc;
  bytes[0] = v2 ? 0xfd : 0xfe;
  bytes[1] = length;
  bytes[v2 ? 5 : 3] = 1;
  bytes[v2 ? 6 : 4] = 2;
  bytes[v2 ? 7 : 5] = message;
  memcpy (bytes + header, payload, length);
  g_assert_true (gst_mav_frame_parser_lookup_crc_extra (message, &extra));
  crc = gst_mav_frame_parser_crc_calculate (bytes + 1, header - 1 + length);
  crc = gst_mav_frame_parser_crc_accumulate (crc, extra);
  GST_WRITE_UINT16_LE (bytes + header + length, crc);
  return gst_buffer_new_memdup (bytes, header + length + 2);
}

static GSocket *
new_peer_at (const gchar *host)
{
  GError *error = NULL;
  GSocket *socket = g_socket_new (G_SOCKET_FAMILY_IPV4, G_SOCKET_TYPE_DATAGRAM,
      G_SOCKET_PROTOCOL_UDP, &error);
  GInetAddress *ip = g_inet_address_new_from_string (host);
  GSocketAddress *address = g_inet_socket_address_new (ip, 0);
  g_assert_no_error (error);
  g_assert_true (g_socket_bind (socket, address, FALSE, &error));
  g_assert_no_error (error);
  g_socket_set_blocking (socket, FALSE);
  g_object_unref (address);
  g_object_unref (ip);
  return socket;
}

static GSocket *
new_peer (void)
{
  return new_peer_at ("127.0.0.1");
}

static Fixture
fixture_new (guint age_ms, guint rate)
{
  Fixture fixture = { 0 };
  GstCaps *caps = gst_caps_new_empty_simple ("application/x-mavlink");
  GInetAddress *ip;
  guint port = 0;
  fixture.pipeline = gst_pipeline_new (NULL);
  fixture.src = GST_APP_SRC (gst_element_factory_make ("appsrc", NULL));
  fixture.sink = gst_element_factory_make ("mavsitljson", NULL);
  g_assert_nonnull (fixture.pipeline);
  g_assert_nonnull (fixture.src);
  g_assert_nonnull (fixture.sink);
  g_object_set (fixture.src, "caps", caps, "format", GST_FORMAT_TIME, NULL);
  gst_caps_unref (caps);
  g_object_set (fixture.sink, "listen-address", "127.0.0.1", "port", 0u,
      "max-age-ms", age_ms, "output-rate-hz", rate,
      "trust-position-alt", TRUE, "trust-horizontal-velocity", TRUE,
      "stationary-fallback", TRUE, NULL);
  gst_bin_add_many (GST_BIN (fixture.pipeline), GST_ELEMENT (fixture.src), fixture.sink, NULL);
  g_assert_true (gst_element_link (GST_ELEMENT (fixture.src), fixture.sink));
  g_assert_cmpint (gst_element_set_state (fixture.pipeline, GST_STATE_PLAYING), !=,
      GST_STATE_CHANGE_FAILURE);
  g_object_get (fixture.sink, "bound-port", &port, NULL);
  g_assert_cmpuint (port, >, 0);
  ip = g_inet_address_new_from_string ("127.0.0.1");
  fixture.destination = g_inet_socket_address_new (ip, port);
  g_object_unref (ip);
  fixture.peer = new_peer ();
  return fixture;
}

static void
fixture_free (Fixture *fixture)
{
  g_assert_cmpint (gst_element_set_state (fixture->pipeline, GST_STATE_NULL), !=,
      GST_STATE_CHANGE_FAILURE);
  g_object_unref (fixture->peer);
  g_object_unref (fixture->destination);
  gst_object_unref (fixture->pipeline);
}

static void
send_packet (Fixture *fixture, GSocket *peer, guint size, guint magic, guint rate)
{
  guint8 packet[80] = { 0 };
  GError *error = NULL;
  g_assert_cmpuint (size, <=, sizeof packet);
  GST_WRITE_UINT16_LE (packet, magic);
  GST_WRITE_UINT16_LE (packet + 2, rate);
  g_assert_cmpint (g_socket_send_to (peer, fixture->destination, (gchar *) packet,
      size, NULL, &error), ==, size);
  g_assert_no_error (error);
}

static gssize
receive (GSocket *socket, gchar *buffer, gsize size, gint64 timeout_us)
{
  GError *error = NULL;
  gssize length;
  if (!g_socket_condition_timed_wait (socket, G_IO_IN, timeout_us, NULL, &error)) {
    g_assert_error (error, G_IO_ERROR, G_IO_ERROR_TIMED_OUT);
    g_clear_error (&error);
    return -1;
  }
  length = g_socket_receive (socket, buffer, size, NULL, &error);
  g_assert_no_error (error);
  return length;
}

static void
push (Fixture *fixture, GstBuffer *buffer)
{
  g_assert_cmpint (gst_app_src_push_buffer (fixture->src, buffer), ==, GST_FLOW_OK);
}

static void
push_state (Fixture *fixture)
{
  guint8 imu[62] = { 0 }, position[28] = { 0 }, attitude[32] = { 0 };
  GST_WRITE_UINT64_LE (imu, 1000000);
  put_float (imu + 8, 1); put_float (imu + 12, 2); put_float (imu + 16, -3);
  put_float (imu + 20, 0.1f); put_float (imu + 24, 0.2f); put_float (imu + 28, 0.3f);
  GST_WRITE_UINT16_LE (imu + 60, 0x3f);
  GST_WRITE_UINT32_LE (position, 1000);
  GST_WRITE_UINT32_LE (position + 4, 512345678);
  GST_WRITE_UINT32_LE (position + 8, (guint32) -12345678);
  GST_WRITE_UINT32_LE (position + 12, 123450);
  GST_WRITE_UINT16_LE (position + 20, 123);
  GST_WRITE_UINT16_LE (position + 22, (guint16) -200);
  put_float (attitude + 4, 2);
  push (fixture, frame (105, imu, sizeof imu, FALSE));
  push (fixture, frame (33, position, sizeof position, TRUE));
  push (fixture, frame (31, attitude, 8, TRUE));
}

static struct json_object *
member (struct json_object *object, const gchar *name)
{
  struct json_object *result = NULL;
  g_assert_true (json_object_object_get_ex (object, name, &result));
  g_assert_nonnull (result);
  return result;
}

static void
assert_number (struct json_object *object, const gchar *name, double expected)
{
  struct json_object *value = member (object, name);
  g_assert_true (json_object_is_type (value, json_type_double) ||
      json_object_is_type (value, json_type_int));
  g_assert_cmpfloat_with_epsilon (json_object_get_double (value), expected, 0.00001);
}

static void
assert_array (struct json_object *object, const gchar *name,
    const double *expected, guint count)
{
  struct json_object *array = member (object, name);
  guint index;
  g_assert_true (json_object_is_type (array, json_type_array));
  g_assert_cmpuint (json_object_array_length (array), ==, count);
  for (index = 0; index < count; index++) {
    struct json_object *value = json_object_array_get_idx (array, index);
    g_assert_true (json_object_is_type (value, json_type_double) ||
        json_object_is_type (value, json_type_int));
    g_assert_cmpfloat_with_epsilon (json_object_get_double (value), expected[index], 0.00001);
  }
}

static void
test_json_exchange (void)
{
  Fixture fixture = fixture_new (2000, 50);
  gchar bytes[2048], *status = NULL;
  gssize length;
  struct json_object *json, *imu, *lockstep;
  struct json_tokener *tokener;
  const double gyro[] = { 0.1, 0.2, 0.3 }, accel[] = { 1, 2, -3 };
  const double quaternion[] = { 1, 0, 0, 0 }, velocity[] = { 1.23, -2, 0 };
  gint64 before = g_get_monotonic_time ();
  push_state (&fixture);
  send_packet (&fixture, fixture.peer, 40, 18458, 50);
  length = receive (fixture.peer, bytes, sizeof bytes - 1, G_USEC_PER_SEC);
  g_assert_cmpint (length, >, 2);
  g_assert_cmpint (bytes[0], ==, '\n');
  g_assert_cmpint (bytes[length - 1], ==, '\n');
  bytes[length] = 0;
  tokener = json_tokener_new ();
  json_tokener_set_flags (tokener, JSON_TOKENER_STRICT);
  json = json_tokener_parse_ex (tokener, bytes, length);
  g_assert_cmpint (json_tokener_get_error (tokener), ==, json_tokener_success);
  g_assert_cmpuint (json_tokener_get_parse_end (tokener), ==, length);
  g_assert_nonnull (json);
  g_assert_true (json_object_is_type (json, json_type_object));
  g_assert_cmpfloat (json_object_get_double (member (json, "timestamp")), >=, before / 1000000.0);
  g_assert_cmpfloat (json_object_get_double (member (json, "timestamp")), <=, g_get_monotonic_time () / 1000000.0);
  assert_number (json, "latitude", 51.2345678);
  assert_number (json, "longitude", -1.2345678);
  assert_number (json, "altitude", 123.45);
  imu = member (json, "imu");
  assert_array (imu, "gyro", gyro, 3);
  assert_array (imu, "accel_body", accel, 3);
  assert_array (json, "quaternion", quaternion, 4);
  assert_array (json, "velocity", velocity, 3);
  lockstep = member (json, "no_lockstep");
  g_assert_true (json_object_is_type (lockstep, json_type_boolean));
  g_assert_true (json_object_get_boolean (lockstep));
  g_object_get (fixture.sink, "status", &status, NULL);
  g_assert_cmpstr (status, ==, "degraded");
  g_free (status);
  json_object_put (json);
  json_tokener_free (tokener);
  fixture_free (&fixture);
}

static void
wait_status (Fixture *fixture, const gchar *expected, gint64 timeout_us)
{
  gint64 deadline = g_get_monotonic_time () + timeout_us;
  gchar *status = NULL;
  do {
    g_free (status);
    g_object_get (fixture->sink, "status", &status, NULL);
    if (g_strcmp0 (status, expected) == 0) {
      g_free (status);
      return;
    }
    g_usleep (5000);
  } while (g_get_monotonic_time () < deadline);
  g_error ("Expected status %s, got %s", expected, status);
}

static void
drain (GSocket *socket)
{
  gchar bytes[2048];
  while (receive (socket, bytes, sizeof bytes, 1000) >= 0)
    ;
}

static void
assert_empty (GSocket *socket, gint64 timeout_us)
{
  gchar bytes[2048];
  g_assert_cmpint (receive (socket, bytes, sizeof bytes, timeout_us), ==, -1);
}

static void
assert_output (GSocket *socket)
{
  gchar bytes[2048];
  g_assert_cmpint (receive (socket, bytes, sizeof bytes, 1500000), >, 2);
}

static void
test_packets_and_peer (void)
{
  Fixture fixture = fixture_new (10000, 50);
  GSocket *other = new_peer ();
  GSocket *unapproved = new_peer_at ("127.0.0.2");
  guint index;
  const struct { guint size, magic, rate; } invalid[] = {
    { 39, 18458, 50 }, { 41, 18458, 50 }, { 73, 29569, 50 },
    { 40, 29569, 50 }, { 72, 18458, 50 }, { 40, 18458, 0 },
    { 40, 18458, 2001 }, { 40, 0x1a48, 50 }, { 72, 29569, 0 }
  };
  push_state (&fixture);
  assert_empty (fixture.peer, 100000);
  send_packet (&fixture, unapproved, 40, 18458, 50);
  assert_empty (unapproved, 150000);
  for (index = 0; index < G_N_ELEMENTS (invalid); index++) {
    send_packet (&fixture, fixture.peer, invalid[index].size,
        invalid[index].magic, invalid[index].rate);
    assert_empty (fixture.peer, 60000);
  }
  wait_status (&fixture, "waiting", G_USEC_PER_SEC);
  send_packet (&fixture, fixture.peer, 72, 29569, 2000);
  assert_output (fixture.peer);
  send_packet (&fixture, other, 40, 18458, 1);
  assert_empty (other, 200000);
  assert_output (fixture.peer);
  g_usleep (5100000);
  drain (fixture.peer);
  send_packet (&fixture, other, 40, 18458, 1);
  assert_output (other);
  assert_empty (fixture.peer, 150000);
  g_object_unref (unapproved);
  g_object_unref (other);
  fixture_free (&fixture);
}

static void
test_invalid_frames (void)
{
  Fixture fixture = fixture_new (2000, 50);
  guint8 imu[62] = { 0 }, position[28] = { 0 }, attitude[32] = { 0 }, byte;
  GstBuffer *buffer;
  send_packet (&fixture, fixture.peer, 40, 18458, 50);
  GST_WRITE_UINT16_LE (imu + 60, 0x3f);
  put_float (attitude + 4, 1);
  buffer = frame (105, imu, sizeof imu, FALSE);
  gst_buffer_extract (buffer, 10, &byte, 1);
  byte ^= 1;
  gst_buffer_fill (buffer, 10, &byte, 1);
  push (&fixture, buffer);
  push (&fixture, frame (33, position, sizeof position, TRUE));
  push (&fixture, frame (31, attitude, 8, TRUE));
  assert_empty (fixture.peer, 200000);
  push (&fixture, frame (105, imu, 61, FALSE));
  assert_empty (fixture.peer, 200000);
  push_state (&fixture);
  assert_output (fixture.peer);
  fixture_free (&fixture);
}

static void
test_freshness_and_reset (void)
{
  Fixture fixture = fixture_new (500, 50);
  guint8 position[28] = { 0 }, imu[62] = { 0 };
  GstBuffer *buffer;
  send_packet (&fixture, fixture.peer, 40, 18458, 50);
  push_state (&fixture);
  assert_output (fixture.peer);
  wait_status (&fixture, "degraded", G_USEC_PER_SEC);
  GST_WRITE_UINT32_LE (position, 1001);
  GST_WRITE_UINT32_LE (position + 4, 512345678);
  GST_WRITE_UINT32_LE (position + 8, (guint32) -12345678);
  GST_WRITE_UINT32_LE (position + 12, 123450);
  GST_WRITE_UINT16_LE (position + 20, 123);
  GST_WRITE_UINT16_LE (position + 22, (guint16) -200);
  push (&fixture, frame (33, position, sizeof position, TRUE));
  wait_status (&fixture, "healthy", G_USEC_PER_SEC);
  wait_status (&fixture, "waiting", 1500000);
  drain (fixture.peer);
  assert_empty (fixture.peer, 150000);
  push (&fixture, frame (33, position, sizeof position, TRUE));
  {
    guint8 attitude[8] = { 0 };
    put_float (attitude + 4, 1);
    push (&fixture, frame (31, attitude, sizeof attitude, TRUE));
  }
  assert_empty (fixture.peer, 150000);
  push_state (&fixture);
  assert_output (fixture.peer);
  wait_status (&fixture, "degraded", G_USEC_PER_SEC);
  GST_WRITE_UINT16_LE (imu + 60, 0x3f);
  buffer = frame (105, imu, sizeof imu, FALSE);
  GST_BUFFER_FLAG_SET (buffer, GST_BUFFER_FLAG_DISCONT);
  push (&fixture, buffer);
  wait_status (&fixture, "waiting", G_USEC_PER_SEC);
  drain (fixture.peer);
  assert_empty (fixture.peer, 100000);
  push_state (&fixture);
  assert_output (fixture.peer);
  fixture_free (&fixture);
}

static void
test_eos_stops_output (void)
{
  Fixture fixture = fixture_new (10000, 1);
  GstBus *bus = gst_element_get_bus (fixture.pipeline);
  GstMessage *message;
  gchar *status = NULL;

  push_state (&fixture);
  send_packet (&fixture, fixture.peer, 40, 18458, 50);
  assert_output (fixture.peer);
  g_object_get (fixture.sink, "status", &status, NULL);
  g_assert_cmpstr (status, ==, "degraded");
  g_clear_pointer (&status, g_free);

  g_assert_cmpint (gst_app_src_end_of_stream (fixture.src), ==, GST_FLOW_OK);
  message = gst_bus_timed_pop_filtered (bus, GST_SECOND,
      GST_MESSAGE_EOS | GST_MESSAGE_ERROR);
  g_assert_nonnull (message);
  g_assert_cmpint (GST_MESSAGE_TYPE (message), ==, GST_MESSAGE_EOS);
  gst_message_unref (message);
  g_object_get (fixture.sink, "status", &status, NULL);
  g_assert_cmpstr (status, ==, "waiting");
  g_clear_pointer (&status, g_free);
  send_packet (&fixture, fixture.peer, 40, 18458, 50);
  assert_empty (fixture.peer, 1200000);
  g_object_get (fixture.sink, "status", &status, NULL);
  g_assert_cmpstr (status, ==, "waiting");
  g_free (status);
  gst_object_unref (bus);
  fixture_free (&fixture);
}

static void
test_pause_reset (void)
{
  Fixture fixture = fixture_new (3000, 50);
  send_packet (&fixture, fixture.peer, 40, 18458, 50);
  push_state (&fixture);
  assert_output (fixture.peer);
  g_assert_cmpint (gst_element_set_state (fixture.pipeline, GST_STATE_PAUSED), !=,
      GST_STATE_CHANGE_FAILURE);
  g_assert_cmpint (gst_element_get_state (fixture.pipeline, NULL, NULL, GST_SECOND), ==,
      GST_STATE_CHANGE_SUCCESS);
  wait_status (&fixture, "waiting", G_USEC_PER_SEC);
  drain (fixture.peer);
  assert_empty (fixture.peer, 100000);
  g_assert_cmpint (gst_element_set_state (fixture.pipeline, GST_STATE_PLAYING), !=,
      GST_STATE_CHANGE_FAILURE);
  assert_empty (fixture.peer, 150000);
  push_state (&fixture);
  assert_output (fixture.peer);
  fixture_free (&fixture);
}

static void
test_worker_rate (void)
{
  Fixture fixture = fixture_new (3000, 10);
  gchar bytes[2048];
  gint64 first, last;
  guint index;
  push_state (&fixture);
  send_packet (&fixture, fixture.peer, 40, 18458, 50);
  assert_output (fixture.peer);
  first = g_get_monotonic_time ();
  for (index = 0; index < 3; index++)
    g_assert_cmpint (receive (fixture.peer, bytes, sizeof bytes, 500000), >, 2);
  last = g_get_monotonic_time ();
  g_assert_cmpint (last - first, >=, 240000);
  g_assert_cmpint (last - first, <, 1200000);
  fixture_free (&fixture);
}

static void
test_lifecycle (void)
{
  Fixture fixture = fixture_new (5000, 1);
  GInetAddress *ip = g_inet_address_new_from_string ("127.0.0.1");
  guint iteration, port;
  gint64 start;
  for (iteration = 0; iteration < 3; iteration++) {
    start = g_get_monotonic_time ();
    g_assert_cmpint (gst_element_set_state (fixture.pipeline, GST_STATE_NULL), !=,
        GST_STATE_CHANGE_FAILURE);
    g_assert_cmpint (gst_element_get_state (fixture.pipeline, NULL, NULL, GST_SECOND), ==,
      GST_STATE_CHANGE_SUCCESS);
    g_assert_cmpint (g_get_monotonic_time () - start, <, 800000);
    g_object_get (fixture.sink, "bound-port", &port, NULL);
    g_assert_cmpuint (port, ==, 0);
    wait_status (&fixture, "waiting", G_USEC_PER_SEC);
    g_assert_cmpint (gst_element_set_state (fixture.pipeline, GST_STATE_PLAYING), !=,
        GST_STATE_CHANGE_FAILURE);
    g_assert_cmpint (gst_element_get_state (fixture.sink, NULL, NULL, GST_SECOND), !=,
      GST_STATE_CHANGE_FAILURE);
    g_object_get (fixture.sink, "bound-port", &port, NULL);
    g_assert_cmpuint (port, >, 0);
    g_clear_object (&fixture.destination);
    fixture.destination = g_inet_socket_address_new (ip, port);
    drain (fixture.peer);
    push_state (&fixture);
    send_packet (&fixture, fixture.peer, 40, 18458, 50);
    assert_output (fixture.peer);
  }
  g_object_unref (ip);
  fixture_free (&fixture);
}

static void
test_invalid_configuration (void)
{
  GstElement *sink = gst_element_factory_make ("mavsitljson", NULL);
  GstBus *bus = gst_bus_new ();
  GstMessage *message;
  guint port;
  g_assert_nonnull (sink);
  gst_element_set_bus (sink, bus);
  g_object_set (sink, "listen-address", "127.0.0.1",
      "allowed-sitl-address", "::1", "port", 0u, NULL);
  g_assert_cmpint (gst_element_set_state (sink, GST_STATE_PAUSED), ==,
      GST_STATE_CHANGE_FAILURE);
  g_object_get (sink, "bound-port", &port, NULL);
  g_assert_cmpuint (port, ==, 0);
  message = gst_bus_timed_pop_filtered (bus, GST_SECOND, GST_MESSAGE_ERROR);
  g_assert_nonnull (message);
  gst_message_unref (message);
  gst_element_set_state (sink, GST_STATE_NULL);
  gst_element_set_bus (sink, NULL);
  gst_object_unref (bus);
  gst_object_unref (sink);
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
  g_test_add_func ("/mavsitljson/json-exchange", test_json_exchange);
  g_test_add_func ("/mavsitljson/packets-peer", test_packets_and_peer);
  g_test_add_func ("/mavsitljson/invalid-frames", test_invalid_frames);
  g_test_add_func ("/mavsitljson/freshness-reset", test_freshness_and_reset);
  g_test_add_func ("/mavsitljson/eos-stops-output", test_eos_stops_output);
  g_test_add_func ("/mavsitljson/pause-reset", test_pause_reset);
  g_test_add_func ("/mavsitljson/worker-rate", test_worker_rate);
  g_test_add_func ("/mavsitljson/lifecycle", test_lifecycle);
  g_test_add_func ("/mavsitljson/invalid-configuration", test_invalid_configuration);
  result = g_test_run ();
  gst_object_unref (plugin);
  return result;
}