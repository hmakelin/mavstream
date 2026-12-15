#include <gio/gio.h>
#include <math.h>
#include <string.h>

#include "mavweatherclient.h"

#define WAIT_US (3 * G_USEC_PER_SEC)

typedef struct {
  guint status;
  const gchar *body;
  gint time_offset;
  double pressure;
  gboolean stall;
} Reply;

typedef struct {
  GSocketListener *listener;
  GCancellable *cancel;
  GThread *thread;
  gchar *url;
  GMutex lock;
  GCond cond;
  const Reply *replies;
  guint reply_count;
  guint requests;
  guint responses;
  gint64 request_times[32];
  gchar *request_lines[32];
} MockServer;

static gpointer
server_worker (gpointer data)
{
  MockServer *server = data;

  while (!g_cancellable_is_cancelled (server->cancel)) {
    GSocketConnection *connection = g_socket_listener_accept (server->listener,
        NULL, server->cancel, NULL);
    GDataInputStream *input;
    GOutputStream *output;
    gchar *line;
    Reply reply;

    if (connection == NULL)
      break;
    input = g_data_input_stream_new (g_io_stream_get_input_stream (G_IO_STREAM (connection)));
    output = g_io_stream_get_output_stream (G_IO_STREAM (connection));
    line = g_data_input_stream_read_line (input, NULL, server->cancel, NULL);
    if (line != NULL) {
      gchar *header;

      while ((header = g_data_input_stream_read_line (input, NULL,
                  server->cancel, NULL)) != NULL) {
        gboolean end = header[0] == '\0' || (header[0] == '\r' && header[1] == '\0');
        g_free (header);
        if (end)
          break;
      }
      g_mutex_lock (&server->lock);
      g_assert_cmpuint (server->requests, <, G_N_ELEMENTS (server->request_times));
      reply = server->replies[MIN (server->requests, server->reply_count - 1)];
      server->request_times[server->requests] = g_get_monotonic_time ();
      server->request_lines[server->requests] = line;
      server->requests++;
      g_cond_broadcast (&server->cond);
      g_mutex_unlock (&server->lock);

      while (reply.stall && !g_cancellable_is_cancelled (server->cancel))
        g_usleep (10000);
      if (!g_cancellable_is_cancelled (server->cancel)) {
        gchar *body = reply.body != NULL ? g_strdup (reply.body) :
            g_strdup_printf ("{\"current\":{\"time\":%" G_GINT64_FORMAT
                ",\"pressure_msl\":%.1f}}",
                g_get_real_time () / G_USEC_PER_SEC + reply.time_offset, reply.pressure);
        gchar *response = g_strdup_printf ("HTTP/1.1 %u Mock\r\n"
            "Content-Type: application/json\r\nContent-Length: %" G_GSIZE_FORMAT
            "\r\nConnection: close\r\n\r\n%s", reply.status, strlen (body), body);
        gsize written;

        g_output_stream_write_all (output, response, strlen (response), &written,
            server->cancel, NULL);
        g_mutex_lock (&server->lock);
        server->responses++;
        g_cond_broadcast (&server->cond);
        g_mutex_unlock (&server->lock);
        g_free (response);
        g_free (body);
      }
    }
    g_object_unref (input);
    g_io_stream_close (G_IO_STREAM (connection), NULL, NULL);
    g_object_unref (connection);
  }
  return NULL;
}

static MockServer *
server_new (const Reply *replies, guint reply_count)
{
  MockServer *server = g_new0 (MockServer, 1);
  GInetAddress *loopback = g_inet_address_new_loopback (G_SOCKET_FAMILY_IPV4);
  GSocketAddress *address = g_inet_socket_address_new (loopback, 0);
  GSocketAddress *bound = NULL;
  GError *error = NULL;

  g_assert_cmpuint (reply_count, >, 0);
  server->replies = replies;
  server->reply_count = reply_count;
  server->listener = g_socket_listener_new ();
  server->cancel = g_cancellable_new ();
  g_mutex_init (&server->lock);
  g_cond_init (&server->cond);
  g_assert_true (g_socket_listener_add_address (server->listener, address,
      G_SOCKET_TYPE_STREAM, G_SOCKET_PROTOCOL_TCP, NULL, &bound, &error));
  g_assert_no_error (error);
  server->url = g_strdup_printf ("http://127.0.0.1:%u/forecast?existing=yes",
      g_inet_socket_address_get_port (G_INET_SOCKET_ADDRESS (bound)));
  g_object_unref (bound);
  g_object_unref (address);
  g_object_unref (loopback);
  server->thread = g_thread_new ("weather-mock", server_worker, server);
  return server;
}

static void
server_free (MockServer *server)
{
  guint index;

  g_cancellable_cancel (server->cancel);
  g_thread_join (server->thread);
  g_socket_listener_close (server->listener);
  g_object_unref (server->listener);
  g_object_unref (server->cancel);
  for (index = 0; index < server->requests; index++)
    g_free (server->request_lines[index]);
  g_cond_clear (&server->cond);
  g_mutex_clear (&server->lock);
  g_free (server->url);
  g_free (server);
}

static void
wait_for_count (MockServer *server, guint count, gboolean responses)
{
  gint64 deadline = g_get_monotonic_time () + WAIT_US;

  g_mutex_lock (&server->lock);
  while ((responses ? server->responses : server->requests) < count &&
      g_cond_wait_until (&server->cond, &server->lock, deadline))
    ;
  g_assert_cmpuint (responses ? server->responses : server->requests, >=, count);
  g_mutex_unlock (&server->lock);
}

static void
wait_for_pressure (MavWeatherClient *client, double expected)
{
  gint64 deadline = g_get_monotonic_time () + WAIT_US;
  double pressure = 0;
  gboolean matched = FALSE;

  do {
    matched = mav_weather_client_get_pressure (client, &pressure) && pressure == expected;
    if (matched)
      break;
    g_usleep (10000);
  } while (g_get_monotonic_time () < deadline);
  g_assert_true (matched);
  g_assert_cmpfloat (pressure, ==, expected);
}

static void
assert_no_pressure_for (MavWeatherClient *client, gint64 duration)
{
  gint64 deadline = g_get_monotonic_time () + duration;
  double pressure = -1;

  do {
    g_assert_false (mav_weather_client_get_pressure (client, &pressure));
    g_assert_cmpfloat (pressure, ==, -1);
    g_usleep (10000);
  } while (g_get_monotonic_time () < deadline);
}

static void
test_success_and_locations (void)
{
  const Reply reply[] = { { 200, NULL, 0, 1002.5, FALSE } };
  const double invalid[][2] = {
    { NAN, 0 }, { 0, NAN }, { INFINITY, 0 }, { 0, -INFINITY },
    { 90.01, 0 }, { -90.01, 0 }, { 0, 180.01 }, { 0, -180.01 }
  };
  MockServer *server = server_new (reply, G_N_ELEMENTS (reply));
  MavWeatherClient *client = mav_weather_client_new (server->url, 60, 60);
  double pressure;
  guint index;

  g_assert_nonnull (client);
  for (index = 0; index < G_N_ELEMENTS (invalid); index++)
    mav_weather_client_set_location (client, invalid[index][0], invalid[index][1]);
  assert_no_pressure_for (client, 100 * G_TIME_SPAN_MILLISECOND);
  g_mutex_lock (&server->lock);
  g_assert_cmpuint (server->requests, ==, 0);
  g_mutex_unlock (&server->lock);
  mav_weather_client_set_location (client, 0, 179.9);
  wait_for_pressure (client, 1002.5);
  for (index = 0; index < G_N_ELEMENTS (invalid); index++)
    mav_weather_client_set_location (client, invalid[index][0], invalid[index][1]);
  g_assert_true (mav_weather_client_get_pressure (client, &pressure));
  mav_weather_client_set_location (client, 0, -179.9);
  g_assert_true (mav_weather_client_get_pressure (client, &pressure));
  g_assert_cmpfloat (pressure, ==, 1002.5);
  mav_weather_client_set_location (client, 0, -179.5);
  g_assert_false (mav_weather_client_get_pressure (client, &pressure));
  mav_weather_client_set_location (client, 0, 179.9);
  g_assert_true (mav_weather_client_get_pressure (client, &pressure));
  mav_weather_client_set_location (client, 0.46, 179.9);
  g_assert_false (mav_weather_client_get_pressure (client, &pressure));
  mav_weather_client_free (client);
  server_free (server);
}

static void
test_rejected_responses (void)
{
  const Reply replies[] = {
    { 200, NULL, -120, 1000, FALSE },
    { 200, NULL, 120, 1000, FALSE },
    { 200, "{bad json", 0, 0, FALSE },
    { 200, "{\"error\":true,\"reason\":\"invalid key\"}", 0, 0, FALSE },
    { 200, "{\"current\":{\"time\":\"now\",\"pressure_msl\":1000}}", 0, 0, FALSE },
    { 200, "{\"current\":{\"time\":1,\"pressure_msl\":null}}", 0, 0, FALSE },
    { 503, NULL, 0, 1000, FALSE }
  };
  guint index;

  for (index = 0; index < G_N_ELEMENTS (replies); index++) {
    MockServer *server = server_new (&replies[index], 1);
    MavWeatherClient *client = mav_weather_client_new (server->url, 60, 30);

    g_assert_nonnull (client);
    mav_weather_client_set_location (client, 1, 2);
    wait_for_count (server, 1, TRUE);
    assert_no_pressure_for (client, 150 * G_TIME_SPAN_MILLISECOND);
    mav_weather_client_free (client);
    server_free (server);
  }
}

static void
test_expiry (void)
{
  const Reply reply[] = { { 200, NULL, 30, 1010, FALSE } };
  const Reply older_reply[] = { { 200, NULL, -1, 1011, FALSE } };
  MockServer *server = server_new (reply, 1);
  MavWeatherClient *client = mav_weather_client_new (server->url, 60, 2);
  gint64 deadline;
  double pressure;

  g_assert_nonnull (client);
  mav_weather_client_set_location (client, 10, 20);
  wait_for_pressure (client, 1010);
  deadline = g_get_monotonic_time () + 3 * G_USEC_PER_SEC;
  while (mav_weather_client_get_pressure (client, &pressure) &&
      g_get_monotonic_time () < deadline) {
    mav_weather_client_set_location (client, 10, 20);
    g_usleep (10000);
  }
  g_assert_false (mav_weather_client_get_pressure (client, &pressure));
  mav_weather_client_free (client);
  server_free (server);

  server = server_new (older_reply, 1);
  client = mav_weather_client_new (server->url, 60, 3);
  g_assert_nonnull (client);
  mav_weather_client_set_location (client, 10, 20);
  wait_for_pressure (client, 1011);
  deadline = g_get_monotonic_time () + 2500 * G_TIME_SPAN_MILLISECOND;
  while (mav_weather_client_get_pressure (client, &pressure) &&
      g_get_monotonic_time () < deadline) {
    mav_weather_client_set_location (client, 10, 20);
    g_usleep (10000);
  }
  g_assert_cmpint (g_get_monotonic_time (), <, deadline);
  g_assert_false (mav_weather_client_get_pressure (client, &pressure));
  mav_weather_client_free (client);
  server_free (server);
}

static void
test_api_key (gconstpointer data)
{
  const Reply reply[] = { { 200, NULL, 0, 1000, FALSE } };
  const gchar *keys[] = { NULL, "", "a b+&/=?%" };
  guint index = GPOINTER_TO_UINT (data);
  MockServer *server;
  MavWeatherClient *client;
  gchar *lowercase;

  if (!g_test_subprocess ()) {
    g_test_trap_subprocess (NULL, 10 * G_USEC_PER_SEC, 0);
    g_test_trap_assert_passed ();
    return;
  }
  if (keys[index] == NULL)
    g_unsetenv ("OPEN_METEO_API_KEY");
  else
    g_setenv ("OPEN_METEO_API_KEY", keys[index], TRUE);
  server = server_new (reply, 1);
  client = mav_weather_client_new (server->url, 60, 60);
  g_assert_nonnull (client);
  mav_weather_client_set_location (client, 12.5, -45.25);
  wait_for_pressure (client, 1000);
  g_mutex_lock (&server->lock);
  g_assert_nonnull (strstr (server->request_lines[0],
      "GET /forecast?existing=yes&latitude=12.5&longitude=-45.25&current=pressure_msl&timeformat=unixtime"));
  lowercase = g_ascii_strdown (server->request_lines[0], -1);
  if (index == 2)
    g_assert_nonnull (strstr (lowercase, "&apikey=a%20b%2b%26%2f%3d%3f%25 http/"));
  else
    g_assert_null (strstr (lowercase, "apikey="));
  g_free (lowercase);
  g_mutex_unlock (&server->lock);
  mav_weather_client_free (client);
  server_free (server);
}

static void
test_rate_limit_and_error_retention (void)
{
  const Reply replies[] = {
    { 503, NULL, 0, 1000, FALSE },
    { 200, NULL, 0, 1015, FALSE },
    { 200, "{invalid", 0, 0, FALSE },
    { 503, NULL, 0, 999, FALSE },
    { 200, NULL, 0, 1022, FALSE }
  };
  MockServer *server = server_new (replies, G_N_ELEMENTS (replies));
  MavWeatherClient *client = mav_weather_client_new (server->url, 1, 30);
  guint index;
  double pressure;

  g_assert_nonnull (client);
  mav_weather_client_set_location (client, 30, 40);
  wait_for_count (server, 1, TRUE);
  for (index = 0; index < 20; index++) {
    mav_weather_client_set_location (client, 30, 40);
    g_usleep (10000);
  }
  g_mutex_lock (&server->lock);
  g_assert_cmpuint (server->requests, ==, 1);
  g_mutex_unlock (&server->lock);
  wait_for_count (server, 2, TRUE);
  wait_for_pressure (client, 1015);
  for (index = 0; index < 20; index++) {
    mav_weather_client_set_location (client, 30, 40);
    g_usleep (10000);
  }
  g_mutex_lock (&server->lock);
  g_assert_cmpuint (server->requests, ==, 2);
  g_mutex_unlock (&server->lock);
  wait_for_count (server, 3, TRUE);
  g_usleep (100000);
  g_assert_true (mav_weather_client_get_pressure (client, &pressure));
  g_assert_cmpfloat (pressure, ==, 1015);
  wait_for_count (server, 4, TRUE);
  g_usleep (100000);
  g_assert_true (mav_weather_client_get_pressure (client, &pressure));
  g_assert_cmpfloat (pressure, ==, 1015);
  wait_for_count (server, 5, TRUE);
  wait_for_pressure (client, 1022);
  g_mutex_lock (&server->lock);
  for (index = 1; index < G_N_ELEMENTS (replies); index++)
    g_assert_cmpint (server->request_times[index] - server->request_times[index - 1],
        >=, 900 * G_TIME_SPAN_MILLISECOND);
  g_mutex_unlock (&server->lock);
  mav_weather_client_free (client);
  server_free (server);
}

static void
test_stalled_shutdown (void)
{
  const Reply reply[] = { { 200, NULL, 0, 1000, TRUE } };
  MockServer *server = server_new (reply, 1);
  MavWeatherClient *client = mav_weather_client_new (server->url, 1, 30);
  gint64 start;

  g_assert_nonnull (client);
  mav_weather_client_set_location (client, 1, 2);
  wait_for_count (server, 1, FALSE);
  assert_no_pressure_for (client, 50 * G_TIME_SPAN_MILLISECOND);
  start = g_get_monotonic_time ();
  mav_weather_client_free (client);
  g_assert_cmpint (g_get_monotonic_time () - start, <, 3 * G_USEC_PER_SEC);
  server_free (server);
}

int
main (int argc, char **argv)
{
  g_unsetenv ("OPEN_METEO_API_KEY");
  g_setenv ("NO_PROXY", "*", TRUE);
  g_setenv ("no_proxy", "*", TRUE);
  g_test_init (&argc, &argv, NULL);
  g_test_add_func ("/mavweatherclient/success-locations", test_success_and_locations);
  g_test_add_func ("/mavweatherclient/rejected-responses", test_rejected_responses);
  g_test_add_func ("/mavweatherclient/expiry", test_expiry);
  g_test_add_data_func ("/mavweatherclient/api-key/unset", GUINT_TO_POINTER (0), test_api_key);
  g_test_add_data_func ("/mavweatherclient/api-key/empty", GUINT_TO_POINTER (1), test_api_key);
  g_test_add_data_func ("/mavweatherclient/api-key/encoded", GUINT_TO_POINTER (2), test_api_key);
  g_test_add_func ("/mavweatherclient/rate-limit-retention", test_rate_limit_and_error_retention);
  g_test_add_func ("/mavweatherclient/stalled-shutdown", test_stalled_shutdown);
  return g_test_run ();
}