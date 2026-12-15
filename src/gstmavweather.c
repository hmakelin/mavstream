#include "gstmavweather.h"
#include "gstmavframeparser.h"
#include "mavweatherclient.h"

#include <math.h>
#include <string.h>

#define STANDARD_PRESSURE 1013.25
#define DEFAULT_ENDPOINT "https://api.open-meteo.com/v1/forecast"
#define CUSTOMER_ENDPOINT "https://customer-api.open-meteo.com/v1/forecast"

struct _GstMavWeather {
  GstElement parent;
  GstPad *imu_sink, *imu_src, *position_sink, *position_src;
  GMutex client_lock;
  MavWeatherClient *client;
  gchar *endpoint;
  guint refresh_seconds, max_age_seconds;
  gdouble fallback_pressure;
};

enum {
  PROP_0, PROP_ENDPOINT, PROP_REFRESH, PROP_MAX_AGE, PROP_FALLBACK,
  PROP_WEATHER_AVAILABLE
};

G_DEFINE_TYPE (GstMavWeather, gst_mav_weather, GST_TYPE_ELEMENT)
GST_ELEMENT_REGISTER_DEFINE (mavweather, "mavweather", GST_RANK_NONE, GST_TYPE_MAV_WEATHER)

static GstStaticPadTemplate imu_sink_template = GST_STATIC_PAD_TEMPLATE (
    "imu", GST_PAD_SINK, GST_PAD_ALWAYS, GST_STATIC_CAPS ("application/x-mavlink"));
static GstStaticPadTemplate imu_src_template = GST_STATIC_PAD_TEMPLATE (
    "imu_src", GST_PAD_SRC, GST_PAD_ALWAYS, GST_STATIC_CAPS ("application/x-mavlink"));
static GstStaticPadTemplate position_sink_template = GST_STATIC_PAD_TEMPLATE (
    "position", GST_PAD_SINK, GST_PAD_ALWAYS, GST_STATIC_CAPS ("application/x-mavlink"));
static GstStaticPadTemplate position_src_template = GST_STATIC_PAD_TEMPLATE (
    "position_src", GST_PAD_SRC, GST_PAD_ALWAYS, GST_STATIC_CAPS ("application/x-mavlink"));

static gboolean
valid_frame (const GstMapInfo *map, guint32 expected, guint8 extra,
    guint *header, guint *length, gboolean *signed_frame)
{
  guint32 msgid;
  guint16 crc;
  gboolean version2;
  if (map->size < 8 || (map->data[0] != 0xfe && map->data[0] != 0xfd))
    return FALSE;
  version2 = map->data[0] == 0xfd;
  *header = version2 ? 10 : 6;
  if (map->size < *header + 2)
    return FALSE;
  *length = map->data[1];
  *signed_frame = version2 && (map->data[2] & 1);
  if ((version2 && (map->data[2] & ~1)) ||
      map->size != *header + *length + 2 + (*signed_frame ? 13 : 0))
    return FALSE;
  msgid = version2 ? GST_READ_UINT24_LE (map->data + 7) : map->data[5];
  if (msgid != expected)
    return FALSE;
  crc = gst_mav_frame_parser_crc_calculate (map->data + 1, *header - 1 + *length);
  crc = gst_mav_frame_parser_crc_accumulate (crc, extra);
  return crc == GST_READ_UINT16_LE (map->data + *header + *length);
}

static GstBuffer *
enrich_imu (GstMavWeather *self, GstBuffer *input)
{
  GstMapInfo map, output_map;
  guint header, length, output_length;
  gboolean signed_frame;
  guint16 flags, crc;
  guint32 bits;
  float pressure, altitude;
  double reference = self->fallback_pressure;
  GstBuffer *output;

  if (!gst_buffer_map (input, &map, GST_MAP_READ))
    return input;
  if (!valid_frame (&map, 105, 93, &header, &length, &signed_frame) ||
      signed_frame || (header == 6 && length < 62) || length < 61)
    goto unchanged;
  flags = map.data[header + 60];
  if (length > 61)
    flags |= (guint16) map.data[header + 61] << 8;
  if (!(flags & (1 << 9)) || length < 48)
    goto unchanged;
  bits = GST_READ_UINT32_LE (map.data + header + 44);
  memcpy (&pressure, &bits, sizeof pressure);
  if (!isfinite (pressure) || pressure < 100.0f || pressure > 1200.0f)
    goto unchanged;
  g_mutex_lock (&self->client_lock);
  if (self->client != NULL)
    mav_weather_client_get_pressure (self->client, &reference);
  g_mutex_unlock (&self->client_lock);
  altitude = (float) (44330.0 * (1.0 - pow ((double) pressure / reference, 0.1903)));
  if (!isfinite (altitude))
    goto unchanged;
  output_length = MAX (length, 62u);
  output = gst_buffer_new_allocate (NULL, header + output_length + 2, NULL);
  if (output == NULL || !gst_buffer_map (output, &output_map, GST_MAP_WRITE)) {
    if (output != NULL)
      gst_buffer_unref (output);
    goto unchanged;
  }
  memset (output_map.data, 0, output_map.size);
  memcpy (output_map.data, map.data, header + length);
  output_map.data[1] = output_length;
  memcpy (&bits, &altitude, sizeof bits);
  GST_WRITE_UINT32_LE (output_map.data + header + 52, bits);
  GST_WRITE_UINT16_LE (output_map.data + header + 60, flags | (1 << 11));
  crc = gst_mav_frame_parser_crc_calculate (output_map.data + 1, header - 1 + output_length);
  crc = gst_mav_frame_parser_crc_accumulate (crc, 93);
  GST_WRITE_UINT16_LE (output_map.data + header + output_length, crc);
  gst_buffer_unmap (output, &output_map);
  gst_buffer_unmap (input, &map);
  gst_buffer_copy_into (output, input, GST_BUFFER_COPY_METADATA, 0, -1);
  gst_buffer_unref (input);
  return output;
unchanged:
  gst_buffer_unmap (input, &map);
  return input;
}

static void
update_position (GstMavWeather *self, GstBuffer *buffer)
{
  GstMapInfo map;
  guint header, length;
  gboolean signed_frame;
  gint32 latitude, longitude;
  if (!gst_buffer_map (buffer, &map, GST_MAP_READ))
    return;
  if (valid_frame (&map, 33, 104, &header, &length, &signed_frame) && length >= 12) {
    latitude = (gint32) GST_READ_UINT32_LE (map.data + header + 4);
    longitude = (gint32) GST_READ_UINT32_LE (map.data + header + 8);
    if (latitude >= -900000000 && latitude <= 900000000 &&
        longitude >= -1800000000 && longitude <= 1800000000) {
      g_mutex_lock (&self->client_lock);
      if (self->client != NULL)
        mav_weather_client_set_location (self->client, latitude / 1e7, longitude / 1e7);
      g_mutex_unlock (&self->client_lock);
    }
  }
  gst_buffer_unmap (buffer, &map);
}

static GstFlowReturn
chain (GstPad *pad, GstObject *parent, GstBuffer *buffer)
{
  GstMavWeather *self = GST_MAV_WEATHER (parent);
  GstPad *output;
  if (pad == self->imu_sink) {
    buffer = enrich_imu (self, buffer);
    output = self->imu_src;
  } else {
    update_position (self, buffer);
    output = self->position_src;
    if (!gst_pad_is_linked (output)) {
      gst_buffer_unref (buffer);
      return GST_FLOW_OK;
    }
  }
  return gst_pad_push (output, buffer);
}

static gboolean
sink_event (GstPad *pad, GstObject *parent, GstEvent *event)
{
  GstMavWeather *self = GST_MAV_WEATHER (parent);
  GstPad *output = pad == self->imu_sink ? self->imu_src : self->position_src;
  if (pad == self->position_sink && !gst_pad_is_linked (output)) {
    gst_event_unref (event);
    return TRUE;
  }
  return gst_pad_push_event (output, event);
}

static GstStateChangeReturn
change_state (GstElement *element, GstStateChange transition)
{
  GstMavWeather *self = GST_MAV_WEATHER (element);
  GstStateChangeReturn result;
  MavWeatherClient *client;
  if (transition == GST_STATE_CHANGE_READY_TO_PAUSED) {
    const gchar *key = g_getenv ("OPEN_METEO_API_KEY");
    const gchar *endpoint = self->endpoint != NULL && *self->endpoint ? self->endpoint :
        key != NULL && *key ? CUSTOMER_ENDPOINT : DEFAULT_ENDPOINT;
    client = mav_weather_client_new (endpoint, self->refresh_seconds, self->max_age_seconds);
    g_mutex_lock (&self->client_lock);
    self->client = client;
    g_mutex_unlock (&self->client_lock);
    if (client == NULL)
      GST_WARNING_OBJECT (self, "Weather worker unavailable; using fallback pressure");
  }
  result = GST_ELEMENT_CLASS (gst_mav_weather_parent_class)->change_state (element, transition);
  if (transition == GST_STATE_CHANGE_PAUSED_TO_READY ||
      (transition == GST_STATE_CHANGE_READY_TO_PAUSED && result == GST_STATE_CHANGE_FAILURE)) {
    g_mutex_lock (&self->client_lock);
    client = self->client;
    self->client = NULL;
    g_mutex_unlock (&self->client_lock);
    mav_weather_client_free (client);
  }
  return result;
}

static void
set_property (GObject *object, guint prop, const GValue *value, GParamSpec *spec)
{
  GstMavWeather *self = GST_MAV_WEATHER (object);
  switch (prop) {
    case PROP_ENDPOINT: g_free (self->endpoint); self->endpoint = g_value_dup_string (value); break;
    case PROP_REFRESH: self->refresh_seconds = g_value_get_uint (value); break;
    case PROP_MAX_AGE: self->max_age_seconds = g_value_get_uint (value); break;
    case PROP_FALLBACK: self->fallback_pressure = g_value_get_double (value); break;
    default: G_OBJECT_WARN_INVALID_PROPERTY_ID (object, prop, spec);
  }
}

static void
get_property (GObject *object, guint prop, GValue *value, GParamSpec *spec)
{
  GstMavWeather *self = GST_MAV_WEATHER (object);
  double pressure;
  switch (prop) {
    case PROP_ENDPOINT: g_value_set_string (value, self->endpoint); break;
    case PROP_REFRESH: g_value_set_uint (value, self->refresh_seconds); break;
    case PROP_MAX_AGE: g_value_set_uint (value, self->max_age_seconds); break;
    case PROP_FALLBACK: g_value_set_double (value, self->fallback_pressure); break;
    case PROP_WEATHER_AVAILABLE:
      g_mutex_lock (&self->client_lock);
      g_value_set_boolean (value, self->client != NULL && mav_weather_client_get_pressure (self->client, &pressure));
      g_mutex_unlock (&self->client_lock);
      break;
    default: G_OBJECT_WARN_INVALID_PROPERTY_ID (object, prop, spec);
  }
}

static void
finalize (GObject *object)
{
  GstMavWeather *self = GST_MAV_WEATHER (object);
  g_free (self->endpoint);
  g_mutex_clear (&self->client_lock);
  G_OBJECT_CLASS (gst_mav_weather_parent_class)->finalize (object);
}

static void
gst_mav_weather_class_init (GstMavWeatherClass *klass)
{
  GObjectClass *object = G_OBJECT_CLASS (klass);
  GstElementClass *element = GST_ELEMENT_CLASS (klass);
  GParamFlags flags = G_PARAM_READWRITE | G_PARAM_STATIC_STRINGS | GST_PARAM_MUTABLE_READY;
  object->set_property = set_property;
  object->get_property = get_property;
  object->finalize = finalize;
  element->change_state = change_state;
  g_object_class_install_property (object, PROP_ENDPOINT, g_param_spec_string ("api-url", "API URL", "Open-Meteo compatible endpoint; empty selects the default", NULL, flags));
  g_object_class_install_property (object, PROP_REFRESH, g_param_spec_uint ("refresh-interval-s", "Refresh interval", "Minimum interval between weather requests in seconds", 60, G_MAXUINT, 1800, flags));
  g_object_class_install_property (object, PROP_MAX_AGE, g_param_spec_uint ("max-weather-age-s", "Maximum weather age", "Maximum age of a cached weather observation in seconds", 60, G_MAXUINT, 7200, flags));
  g_object_class_install_property (object, PROP_FALLBACK, g_param_spec_double ("fallback-pressure-hpa", "Fallback pressure", "Sea-level reference pressure when weather is unavailable", 300, 1200, STANDARD_PRESSURE, flags));
  g_object_class_install_property (object, PROP_WEATHER_AVAILABLE, g_param_spec_boolean ("weather-available", "Weather available", "Whether a fresh nearby weather reference is cached", FALSE, G_PARAM_READABLE | G_PARAM_STATIC_STRINGS));
  gst_element_class_add_static_pad_template (element, &imu_sink_template);
  gst_element_class_add_static_pad_template (element, &imu_src_template);
  gst_element_class_add_static_pad_template (element, &position_sink_template);
  gst_element_class_add_static_pad_template (element, &position_src_template);
  gst_element_class_set_static_metadata (element, "MAVLink weather altitude", "Filter/Sensor", "Enrich IMU pressure with weather-referenced altitude", "mavstream contributors");
}

static void
gst_mav_weather_init (GstMavWeather *self)
{
  g_mutex_init (&self->client_lock);
  self->refresh_seconds = 1800;
  self->max_age_seconds = 7200;
  self->fallback_pressure = STANDARD_PRESSURE;
  self->imu_sink = gst_pad_new_from_static_template (&imu_sink_template, "imu");
  self->imu_src = gst_pad_new_from_static_template (&imu_src_template, "imu_src");
  self->position_sink = gst_pad_new_from_static_template (&position_sink_template, "position");
  self->position_src = gst_pad_new_from_static_template (&position_src_template, "position_src");
  gst_pad_set_chain_function (self->imu_sink, chain);
  gst_pad_set_chain_function (self->position_sink, chain);
  gst_pad_set_event_function (self->imu_sink, sink_event);
  gst_pad_set_event_function (self->position_sink, sink_event);
  gst_element_add_pad (GST_ELEMENT (self), self->imu_sink);
  gst_element_add_pad (GST_ELEMENT (self), self->imu_src);
  gst_element_add_pad (GST_ELEMENT (self), self->position_sink);
  gst_element_add_pad (GST_ELEMENT (self), self->position_src);
}