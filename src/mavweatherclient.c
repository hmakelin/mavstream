#include "mavweatherclient.h"

#include <curl/curl.h>
#include <json-c/json.h>
#include <math.h>
#include <string.h>

#define MAX_RESPONSE_SIZE (64 * 1024)
#define MAX_DISTANCE_KM 50.0
#define EARTH_RADIUS_KM 6371.0

struct _MavWeatherClient {
  GMutex lock;
  GCond cond;
  GThread *thread;
  gint cancelled;
  gchar *endpoint;
  guint refresh_seconds;
  guint max_age_seconds;
  gboolean has_location;
  double latitude;
  double longitude;
  gint64 location_received_at;
  gboolean has_pressure;
  double pressure;
  double pressure_latitude;
  double pressure_longitude;
  double observation_time;
  gint64 acquired_at;
};

static gboolean
observation_is_fresh (double observation_time, guint max_age_seconds)
{
  double now = (double) g_get_real_time () / G_USEC_PER_SEC;

  return observation_time <= now + 60.0 &&
      now - observation_time <= (double) max_age_seconds;
}

static gboolean
locations_are_near (double lat1, double lon1, double lat2, double lon2)
{
  double latitude_delta = (lat2 - lat1) * G_PI / 180.0;
  double longitude_delta = (lon2 - lon1) * G_PI / 180.0;
  double first_latitude = lat1 * G_PI / 180.0;
  double second_latitude = lat2 * G_PI / 180.0;
  double latitude_sine = sin (latitude_delta / 2.0);
  double longitude_sine = sin (longitude_delta / 2.0);
  double haversine = latitude_sine * latitude_sine +
      cos (first_latitude) * cos (second_latitude) *
      longitude_sine * longitude_sine;

  haversine = CLAMP (haversine, 0.0, 1.0);
  return 2.0 * EARTH_RADIUS_KM * asin (sqrt (haversine)) <= MAX_DISTANCE_KM;
}

static size_t
receive_response (char *data, size_t size, size_t count, void *userdata)
{
  GString *response = userdata;
  size_t length;

  if (size != 0 && count > G_MAXSIZE / size)
    return 0;
  length = size * count;
  if (length > MAX_RESPONSE_SIZE - response->len)
    return 0;
  g_string_append_len (response, data, (gssize) length);
  return length;
}

static int
transfer_progress (void *userdata, curl_off_t download_total,
    curl_off_t download_now, curl_off_t upload_total, curl_off_t upload_now)
{
  MavWeatherClient *client = userdata;

  (void) download_total;
  (void) download_now;
  (void) upload_total;
  (void) upload_now;
  return g_atomic_int_get (&client->cancelled) != 0;
}

static gboolean
json_number (struct json_object *value, double *number)
{
  enum json_type type = json_object_get_type (value);

  if (type != json_type_int && type != json_type_double)
    return FALSE;
  *number = json_object_get_double (value);
  return isfinite (*number);
}

static gboolean
parse_response (GString *response, guint max_age_seconds, double *pressure,
    double *observation_time)
{
  struct json_tokener *tokener;
  struct json_object *root = NULL;
  struct json_object *current;
  struct json_object *value;
  gboolean valid = FALSE;

  tokener = json_tokener_new ();
  if (tokener == NULL)
    return FALSE;
  json_tokener_set_flags (tokener, JSON_TOKENER_STRICT | JSON_TOKENER_VALIDATE_UTF8);
  root = json_tokener_parse_ex (tokener, response->str, (int) response->len);
  if (json_tokener_get_error (tokener) != json_tokener_success ||
      json_tokener_get_parse_end (tokener) != response->len ||
      !json_object_is_type (root, json_type_object) ||
      !json_object_object_get_ex (root, "current", &current) ||
      !json_object_is_type (current, json_type_object) ||
      !json_object_object_get_ex (current, "pressure_msl", &value) ||
      !json_number (value, pressure) || *pressure < 300.0 || *pressure > 1200.0 ||
      !json_object_object_get_ex (current, "time", &value) ||
      !json_number (value, observation_time) ||
      floor (*observation_time) != *observation_time ||
      !observation_is_fresh (*observation_time, max_age_seconds))
    goto done;
  valid = TRUE;

done:
  if (root != NULL)
    json_object_put (root);
  json_tokener_free (tokener);
  return valid;
}

static gboolean
fetch_pressure (MavWeatherClient *client, double latitude, double longitude,
  double *pressure, double *observation_time, gint64 *request_started)
{
  CURL *curl = NULL;
  CURLU *url = NULL;
  GString *response = NULL;
  gchar latitude_text[G_ASCII_DTOSTR_BUF_SIZE];
  gchar longitude_text[G_ASCII_DTOSTR_BUF_SIZE];
  gchar *query = NULL;
  gchar *key_query = NULL;
  char *escaped_key = NULL;
  const gchar *key;
  long status = 0;
  gboolean valid = FALSE;

  curl = curl_easy_init ();
  url = curl_url ();
  if (curl == NULL || url == NULL)
    goto done;
  if (curl_url_set (url, CURLUPART_URL, client->endpoint, 0) != CURLUE_OK)
    goto done;
  g_ascii_dtostr (latitude_text, sizeof latitude_text, latitude);
  g_ascii_dtostr (longitude_text, sizeof longitude_text, longitude);
  query = g_strdup_printf ("latitude=%s&longitude=%s&current=pressure_msl&timeformat=unixtime",
      latitude_text, longitude_text);
  if (curl_url_set (url, CURLUPART_QUERY, query, CURLU_APPENDQUERY) != CURLUE_OK)
    goto done;
  key = g_getenv ("OPEN_METEO_API_KEY");
  if (key != NULL && *key != '\0') {
    escaped_key = curl_easy_escape (curl, key, 0);
    if (escaped_key == NULL)
      goto done;
    key_query = g_strdup_printf ("apikey=%s", escaped_key);
    if (curl_url_set (url, CURLUPART_QUERY, key_query, CURLU_APPENDQUERY) != CURLUE_OK)
      goto done;
  }
  response = g_string_sized_new (4096);

#define SET_OPTION(option, value) \
  G_STMT_START { if (curl_easy_setopt (curl, option, value) != CURLE_OK) goto done; } G_STMT_END
  SET_OPTION (CURLOPT_CURLU, url);
#if LIBCURL_VERSION_NUM >= 0x075500
  SET_OPTION (CURLOPT_PROTOCOLS_STR, "http,https");
#else
  SET_OPTION (CURLOPT_PROTOCOLS, (long) (CURLPROTO_HTTP | CURLPROTO_HTTPS));
#endif
  SET_OPTION (CURLOPT_FOLLOWLOCATION, 0L);
  SET_OPTION (CURLOPT_CONNECTTIMEOUT, 3L);
  SET_OPTION (CURLOPT_TIMEOUT, 6L);
  SET_OPTION (CURLOPT_NOSIGNAL, 1L);
  SET_OPTION (CURLOPT_WRITEFUNCTION, receive_response);
  SET_OPTION (CURLOPT_WRITEDATA, response);
  SET_OPTION (CURLOPT_NOPROGRESS, 0L);
  SET_OPTION (CURLOPT_XFERINFOFUNCTION, transfer_progress);
  SET_OPTION (CURLOPT_XFERINFODATA, client);
#undef SET_OPTION

  *request_started = g_get_monotonic_time ();
  if (curl_easy_perform (curl) != CURLE_OK ||
      curl_easy_getinfo (curl, CURLINFO_RESPONSE_CODE, &status) != CURLE_OK ||
      status < 200 || status >= 300)
    goto done;
  valid = parse_response (response, client->max_age_seconds, pressure,
      observation_time);

done:
  if (curl != NULL)
    curl_easy_cleanup (curl);
  if (url != NULL)
    curl_url_cleanup (url);
  if (response != NULL)
    g_string_free (response, TRUE);
  curl_free (escaped_key);
  g_free (key_query);
  g_free (query);
  return valid;
}

static gpointer
weather_worker (gpointer userdata)
{
  MavWeatherClient *client = userdata;
  gint64 next_request = 0;

  g_mutex_lock (&client->lock);
  while (!g_atomic_int_get (&client->cancelled)) {
    gint64 now = g_get_monotonic_time ();
    double latitude;
    double longitude;
    double pressure;
    double observation_time;
    gint64 request_started;
    gboolean valid;

    if (!client->has_location || now - client->location_received_at >
      (gint64) client->max_age_seconds * G_USEC_PER_SEC) {
      g_cond_wait (&client->cond, &client->lock);
      continue;
    }
    if (now < next_request) {
      g_cond_wait_until (&client->cond, &client->lock, next_request);
      continue;
    }
    latitude = client->latitude;
    longitude = client->longitude;
    request_started = now;
    g_mutex_unlock (&client->lock);
    valid = fetch_pressure (client, latitude, longitude, &pressure,
      &observation_time, &request_started);
    g_mutex_lock (&client->lock);
    next_request = request_started +
      (gint64) client->refresh_seconds * G_USEC_PER_SEC;
    if (valid && !g_atomic_int_get (&client->cancelled) && client->has_location &&
        locations_are_near (latitude, longitude, client->latitude, client->longitude) &&
        observation_is_fresh (observation_time, client->max_age_seconds)) {
      client->has_pressure = TRUE;
      client->pressure = pressure;
      client->pressure_latitude = latitude;
      client->pressure_longitude = longitude;
      client->observation_time = observation_time;
      client->acquired_at = g_get_monotonic_time ();
    }
  }
  g_mutex_unlock (&client->lock);
  return NULL;
}

MavWeatherClient *
mav_weather_client_new (const gchar *endpoint, guint refresh_seconds,
    guint max_age_seconds)
{
  static gsize curl_initialized = 0;
  MavWeatherClient *client;

  if (endpoint == NULL || *endpoint == '\0')
    return NULL;
  if (g_once_init_enter (&curl_initialized)) {
    gsize result = curl_global_init (CURL_GLOBAL_DEFAULT) == CURLE_OK ? 1 : 2;
    g_once_init_leave (&curl_initialized, result);
  }
  if (curl_initialized != 1)
    return NULL;
  client = g_new0 (MavWeatherClient, 1);
  g_mutex_init (&client->lock);
  g_cond_init (&client->cond);
  client->endpoint = g_strdup (endpoint);
  client->refresh_seconds = MAX (refresh_seconds, 1U);
  client->max_age_seconds = max_age_seconds;
  client->thread = g_thread_try_new ("mav-weather", weather_worker, client, NULL);
  if (client->thread == NULL) {
    g_free (client->endpoint);
    g_cond_clear (&client->cond);
    g_mutex_clear (&client->lock);
    g_free (client);
    return NULL;
  }
  return client;
}

void
mav_weather_client_set_location (MavWeatherClient *client, double lat, double lon)
{
  g_return_if_fail (client != NULL);
  if (!isfinite (lat) || !isfinite (lon) || lat < -90.0 || lat > 90.0 ||
      lon < -180.0 || lon > 180.0)
    return;
  g_mutex_lock (&client->lock);
  client->latitude = lat;
  client->longitude = lon;
  client->location_received_at = g_get_monotonic_time ();
  client->has_location = TRUE;
  g_cond_signal (&client->cond);
  g_mutex_unlock (&client->lock);
}

gboolean
mav_weather_client_get_pressure (MavWeatherClient *client, double *pressure_hpa)
{
  gboolean valid;

  g_return_val_if_fail (client != NULL, FALSE);
  g_return_val_if_fail (pressure_hpa != NULL, FALSE);
  g_mutex_lock (&client->lock);
  valid = client->has_pressure && client->has_location &&
      g_get_monotonic_time () - client->location_received_at <=
        (gint64) client->max_age_seconds * G_USEC_PER_SEC &&
      g_get_monotonic_time () - client->acquired_at <=
          (gint64) client->max_age_seconds * G_USEC_PER_SEC &&
      observation_is_fresh (client->observation_time, client->max_age_seconds) &&
      locations_are_near (client->latitude, client->longitude,
          client->pressure_latitude, client->pressure_longitude);
  if (valid)
    *pressure_hpa = client->pressure;
  g_mutex_unlock (&client->lock);
  return valid;
}

void
mav_weather_client_free (MavWeatherClient *client)
{
  if (client == NULL)
    return;
  g_atomic_int_set (&client->cancelled, 1);
  g_mutex_lock (&client->lock);
  g_cond_signal (&client->cond);
  g_mutex_unlock (&client->lock);
  g_thread_join (client->thread);
  g_cond_clear (&client->cond);
  g_mutex_clear (&client->lock);
  g_free (client->endpoint);
  g_free (client);
}