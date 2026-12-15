#include "gstmavsitljson.h"
#include "mavsitlstate.h"

#include <gio/gio.h>
#include <math.h>

#define PEER_TIMEOUT_US (5 * G_USEC_PER_SEC)
#define WARNING_INTERVAL_US (5 * G_USEC_PER_SEC)

struct _GstMavSitlJson {
  GstBaseSink parent;
  GMutex lock;
  MavSitlConfig config;
  MavSitlState *state;
  gchar *listen_address, *allowed_address;
  guint port, bound_port, output_rate;
  GSocket *socket;
  GInetAddress *allowed;
  GCancellable *cancel;
  GThread *worker;
  gboolean running, playing, flushing;
  const gchar *status;
};

enum {
  PROP_0, PROP_LISTEN_ADDRESS, PROP_PORT, PROP_BOUND_PORT,
  PROP_ALLOWED_ADDRESS, PROP_OUTPUT_RATE, PROP_IMU_SYSTEM,
  PROP_IMU_COMPONENT, PROP_IMU_ID, PROP_POSITION_SYSTEM,
  PROP_POSITION_COMPONENT, PROP_ATTITUDE_SYSTEM, PROP_ATTITUDE_COMPONENT,
  PROP_MAX_AGE, PROP_VELOCITY_TAU, PROP_MAX_CLIMB,
  PROP_TRUST_POSITION_ALT, PROP_TRUST_HORIZONTAL_VELOCITY,
  PROP_TRUST_PRESSURE_ALTITUDE, PROP_TRUST_PRESSURE_TIMESTAMP,
  PROP_STATIONARY_FALLBACK, PROP_STATUS, N_PROPERTIES
};

static GParamSpec *properties[N_PROPERTIES];

static GstStaticPadTemplate sink_template = GST_STATIC_PAD_TEMPLATE (
    "sink", GST_PAD_SINK, GST_PAD_ALWAYS,
    GST_STATIC_CAPS ("application/x-mavlink"));

G_DEFINE_TYPE (GstMavSitlJson, gst_mav_sitl_json, GST_TYPE_BASE_SINK)
GST_ELEMENT_REGISTER_DEFINE (mavsitljson, "mavsitljson", GST_RANK_NONE,
    GST_TYPE_MAV_SITL_JSON)

static guint16
read_u16 (const guint8 *data)
{
  return (guint16) data[0] | ((guint16) data[1] << 8);
}

static gboolean
valid_servo_packet (const guint8 *data, gssize size)
{
  guint16 magic, rate;

  if (size != 40 && size != 72)
    return FALSE;
  magic = read_u16 (data);
  rate = read_u16 (data + 2);
  return ((size == 40 && magic == 18458) ||
      (size == 72 && magic == 29569)) && rate >= 1 && rate <= 2000;
}

static gboolean
valid_v1_payload_length (GstBuffer *buffer)
{
  guint8 header[6];

  if (gst_buffer_extract (buffer, 0, header, sizeof (header)) != sizeof (header) ||
      header[0] != 0xfe)
    return TRUE;
  switch (header[5]) {
    case 31: return header[1] == 32;
    case 33: return header[1] == 28;
    case 105: return header[1] == 62;
    default: return TRUE;
  }
}

static void
reset_state_locked (GstMavSitlJson *self)
{
  if (self->state)
    mav_sitl_state_reset (self->state);
  self->status = "waiting";
}

static gpointer
gst_mav_sitl_json_worker (gpointer data)
{
  GstMavSitlJson *self = GST_MAV_SITL_JSON (data);
  GSocketAddress *peer = NULL;
  gint64 peer_time = 0, next_output = g_get_monotonic_time ();
  gint64 last_warning = 0;
  gint64 interval = G_USEC_PER_SEC / self->output_rate;

  while (!g_cancellable_is_cancelled (self->cancel)) {
    gint64 now = g_get_monotonic_time ();
    GError *error = NULL;

    if (peer && now - peer_time >= PEER_TIMEOUT_US)
      g_clear_object (&peer);

    if (now >= next_output) {
      GString *json = g_string_new ("\n");
      gboolean degraded = FALSE, available = FALSE;

      g_mutex_lock (&self->lock);
      if (self->playing && !self->flushing && peer && self->state)
        available = mav_sitl_state_json (self->state, now, json, &degraded);
      if (available) {
        gssize sent;
        g_string_append_c (json, '\n');
        sent = g_socket_send_to (self->socket, peer, json->str, json->len,
            self->cancel, &error);
        if (sent != (gssize) json->len) {
          self->status = "degraded";
          if (!g_cancellable_is_cancelled (self->cancel) &&
              (!last_warning || now - last_warning >= WARNING_INTERVAL_US)) {
            GST_WARNING_OBJECT (self, "SITL UDP send failed: %s",
                error ? error->message : "short datagram send");
            last_warning = now;
          }
        } else {
          self->status = degraded ? "degraded" : "healthy";
        }
      } else {
        self->status = "waiting";
      }
      g_mutex_unlock (&self->lock);
      g_clear_error (&error);
      g_string_free (json, TRUE);
      next_output = now + interval;
    }

    now = g_get_monotonic_time ();
    if (next_output <= now)
      continue;
    if (g_socket_condition_timed_wait (self->socket, G_IO_IN,
            ((next_output - now + 999) / 1000) * 1000, self->cancel, &error)) {
      guint8 packet[73];
      GSocketAddress *sender = NULL;
      gssize size = g_socket_receive_from (self->socket, &sender,
          (gchar *) packet, sizeof (packet), self->cancel, &error);
      now = g_get_monotonic_time ();
      if (size >= 0 && G_IS_INET_SOCKET_ADDRESS (sender) &&
          valid_servo_packet (packet, size) &&
          g_inet_address_equal (self->allowed,
              g_inet_socket_address_get_address (G_INET_SOCKET_ADDRESS (sender)))) {
        if (!peer || now - peer_time >= PEER_TIMEOUT_US ||
            g_inet_socket_address_get_port (G_INET_SOCKET_ADDRESS (peer)) ==
            g_inet_socket_address_get_port (G_INET_SOCKET_ADDRESS (sender))) {
          g_set_object (&peer, sender);
          peer_time = now;
        }
      }
      g_clear_object (&sender);
    }
    if (error && !g_error_matches (error, G_IO_ERROR, G_IO_ERROR_TIMED_OUT) &&
        !g_error_matches (error, G_IO_ERROR, G_IO_ERROR_WOULD_BLOCK) &&
        !g_error_matches (error, G_IO_ERROR, G_IO_ERROR_CANCELLED)) {
      now = g_get_monotonic_time ();
      if (!last_warning || now - last_warning >= WARNING_INTERVAL_US) {
        GST_WARNING_OBJECT (self, "SITL UDP receive or wait failed: %s", error->message);
        last_warning = now;
      }
      g_clear_error (&error);
      break;
    }
    g_clear_error (&error);
  }
  g_clear_object (&peer);
  g_mutex_lock (&self->lock);
  self->status = "waiting";
  g_mutex_unlock (&self->lock);
  return NULL;
}

static gboolean
gst_mav_sitl_json_start (GstBaseSink *sink)
{
  GstMavSitlJson *self = GST_MAV_SITL_JSON (sink);
  GInetAddress *listen = NULL;
  GSocketAddress *address = NULL, *local = NULL;
  GError *error = NULL;
  gboolean success = FALSE;

  g_mutex_lock (&self->lock);
  self->running = TRUE;
  self->playing = self->flushing = FALSE;
  self->status = "waiting";
  self->state = mav_sitl_state_new (&self->config);
  listen = g_inet_address_new_from_string (self->listen_address);
  self->allowed = g_inet_address_new_from_string (self->allowed_address);
  if (!self->state || !listen || !self->allowed ||
      g_inet_address_get_family (listen) != g_inet_address_get_family (self->allowed) ||
      g_inet_address_get_is_any (self->allowed) ||
      g_inet_address_get_is_multicast (self->allowed)) {
    GST_ELEMENT_ERROR (self, RESOURCE, SETTINGS,
        ("Invalid SITL configuration or numeric IP addresses"), (NULL));
    goto done;
  }
  self->socket = g_socket_new (g_inet_address_get_family (listen),
      G_SOCKET_TYPE_DATAGRAM, G_SOCKET_PROTOCOL_UDP, &error);
  if (!self->socket)
    goto socket_error;
  g_socket_set_blocking (self->socket, FALSE);
  address = g_inet_socket_address_new (listen, self->port);
  if (!g_socket_bind (self->socket, address, FALSE, &error))
    goto socket_error;
  local = g_socket_get_local_address (self->socket, &error);
  if (!local)
    goto socket_error;
  self->bound_port = g_inet_socket_address_get_port (G_INET_SOCKET_ADDRESS (local));
  self->cancel = g_cancellable_new ();
  self->worker = g_thread_new ("mavsitljson", gst_mav_sitl_json_worker, self);
  success = TRUE;
  goto done;

socket_error:
  GST_ELEMENT_ERROR (self, RESOURCE, OPEN_WRITE,
      ("Could not open SITL UDP socket"), ("%s", error->message));
done:
  g_clear_error (&error);
  g_clear_object (&local);
  g_clear_object (&address);
  g_clear_object (&listen);
  if (!success) {
    g_clear_object (&self->socket);
    g_clear_object (&self->allowed);
    g_clear_pointer (&self->state, mav_sitl_state_free);
    self->bound_port = 0;
    self->running = FALSE;
  }
  g_mutex_unlock (&self->lock);
  return success;
}

static gboolean
gst_mav_sitl_json_stop (GstBaseSink *sink)
{
  GstMavSitlJson *self = GST_MAV_SITL_JSON (sink);

  g_cancellable_cancel (self->cancel);
  g_thread_join (self->worker);
  g_mutex_lock (&self->lock);
  self->worker = NULL;
  g_clear_object (&self->cancel);
  g_clear_object (&self->socket);
  g_clear_object (&self->allowed);
  g_clear_pointer (&self->state, mav_sitl_state_free);
  self->bound_port = 0;
  self->running = self->playing = self->flushing = FALSE;
  self->status = "waiting";
  g_mutex_unlock (&self->lock);
  return TRUE;
}

static GstFlowReturn
gst_mav_sitl_json_render (GstBaseSink *sink, GstBuffer *buffer)
{
  GstMavSitlJson *self = GST_MAV_SITL_JSON (sink);

  g_mutex_lock (&self->lock);
  if (self->state && !self->flushing) {
    if (GST_BUFFER_FLAG_IS_SET (buffer, GST_BUFFER_FLAG_DISCONT))
      reset_state_locked (self);
    if (valid_v1_payload_length (buffer))
      mav_sitl_state_push (self->state, buffer, g_get_monotonic_time ());
  }
  g_mutex_unlock (&self->lock);
  return GST_FLOW_OK;
}

static gboolean
gst_mav_sitl_json_event (GstBaseSink *sink, GstEvent *event)
{
  GstMavSitlJson *self = GST_MAV_SITL_JSON (sink);

  switch (GST_EVENT_TYPE (event)) {
    case GST_EVENT_FLUSH_START:
    case GST_EVENT_FLUSH_STOP:
    case GST_EVENT_SEGMENT:
    case GST_EVENT_STREAM_START:
    case GST_EVENT_EOS:
      g_mutex_lock (&self->lock);
      if (GST_EVENT_TYPE (event) == GST_EVENT_FLUSH_START)
        self->flushing = TRUE;
      else if (GST_EVENT_TYPE (event) == GST_EVENT_FLUSH_STOP)
        self->flushing = FALSE;
      reset_state_locked (self);
      g_mutex_unlock (&self->lock);
      break;
    default:
      break;
  }
  return GST_BASE_SINK_CLASS (gst_mav_sitl_json_parent_class)->event (sink, event);
}

static GstStateChangeReturn
gst_mav_sitl_json_change_state (GstElement *element, GstStateChange transition)
{
  GstMavSitlJson *self = GST_MAV_SITL_JSON (element);
  GstStateChangeReturn result;

  if (transition == GST_STATE_CHANGE_PAUSED_TO_PLAYING ||
      transition == GST_STATE_CHANGE_PLAYING_TO_PAUSED) {
    g_mutex_lock (&self->lock);
    self->playing = transition == GST_STATE_CHANGE_PAUSED_TO_PLAYING;
    if (!self->playing)
      reset_state_locked (self);
    g_mutex_unlock (&self->lock);
  }
  result = GST_ELEMENT_CLASS (gst_mav_sitl_json_parent_class)->change_state (element, transition);
  if (result == GST_STATE_CHANGE_FAILURE && transition == GST_STATE_CHANGE_PAUSED_TO_PLAYING) {
    g_mutex_lock (&self->lock);
    self->playing = FALSE;
    reset_state_locked (self);
    g_mutex_unlock (&self->lock);
  }
  return result;
}

static void
gst_mav_sitl_json_set_property (GObject *object, guint prop_id,
    const GValue *value, GParamSpec *pspec)
{
  GstMavSitlJson *self = GST_MAV_SITL_JSON (object);

  g_mutex_lock (&self->lock);
  if (self->running) {
    GST_WARNING_OBJECT (self, "Property %s can only be changed through READY", pspec->name);
    g_mutex_unlock (&self->lock);
    return;
  }
  switch (prop_id) {
    case PROP_LISTEN_ADDRESS:
    case PROP_ALLOWED_ADDRESS: {
      const gchar *text = g_value_get_string (value);
      GInetAddress *address = text ? g_inet_address_new_from_string (text) : NULL;
      gchar **target = prop_id == PROP_LISTEN_ADDRESS ? &self->listen_address : &self->allowed_address;
      if (!address || (prop_id == PROP_ALLOWED_ADDRESS &&
              (g_inet_address_get_is_any (address) || g_inet_address_get_is_multicast (address)))) {
        GST_WARNING_OBJECT (self, "Property %s requires a valid numeric unicast IP address", pspec->name);
      } else {
        g_free (*target);
        *target = g_strdup (text);
      }
      g_clear_object (&address);
      break;
    }
    case PROP_PORT: self->port = g_value_get_uint (value); break;
    case PROP_OUTPUT_RATE: self->output_rate = g_value_get_uint (value); break;
    case PROP_IMU_SYSTEM: self->config.imu_system = g_value_get_uint (value); break;
    case PROP_IMU_COMPONENT: self->config.imu_component = g_value_get_uint (value); break;
    case PROP_IMU_ID: self->config.imu_id = g_value_get_int (value) < 0 ? 256 : (guint) g_value_get_int (value); break;
    case PROP_POSITION_SYSTEM: self->config.position_system = g_value_get_uint (value); break;
    case PROP_POSITION_COMPONENT: self->config.position_component = g_value_get_uint (value); break;
    case PROP_ATTITUDE_SYSTEM: self->config.attitude_system = g_value_get_uint (value); break;
    case PROP_ATTITUDE_COMPONENT: self->config.attitude_component = g_value_get_uint (value); break;
    case PROP_MAX_AGE: self->config.max_age_ms = g_value_get_uint (value); break;
    case PROP_VELOCITY_TAU:
      if (isfinite (g_value_get_double (value))) self->config.vertical_tau_s = g_value_get_double (value);
      break;
    case PROP_MAX_CLIMB:
      if (isfinite (g_value_get_double (value))) self->config.max_climb_mps = g_value_get_double (value);
      break;
    case PROP_TRUST_POSITION_ALT: self->config.trust_position_alt = g_value_get_boolean (value); break;
    case PROP_TRUST_HORIZONTAL_VELOCITY: self->config.trust_horizontal_velocity = g_value_get_boolean (value); break;
    case PROP_TRUST_PRESSURE_ALTITUDE: self->config.trust_pressure_altitude = g_value_get_boolean (value); break;
    case PROP_TRUST_PRESSURE_TIMESTAMP: self->config.trust_pressure_timestamp = g_value_get_boolean (value); break;
    case PROP_STATIONARY_FALLBACK: self->config.stationary_fallback = g_value_get_boolean (value); break;
    default: G_OBJECT_WARN_INVALID_PROPERTY_ID (object, prop_id, pspec); break;
  }
  g_mutex_unlock (&self->lock);
}

static void
gst_mav_sitl_json_get_property (GObject *object, guint prop_id,
    GValue *value, GParamSpec *pspec)
{
  GstMavSitlJson *self = GST_MAV_SITL_JSON (object);

  g_mutex_lock (&self->lock);
  switch (prop_id) {
    case PROP_LISTEN_ADDRESS: g_value_set_string (value, self->listen_address); break;
    case PROP_ALLOWED_ADDRESS: g_value_set_string (value, self->allowed_address); break;
    case PROP_PORT: g_value_set_uint (value, self->port); break;
    case PROP_BOUND_PORT: g_value_set_uint (value, self->bound_port); break;
    case PROP_OUTPUT_RATE: g_value_set_uint (value, self->output_rate); break;
    case PROP_IMU_SYSTEM: g_value_set_uint (value, self->config.imu_system); break;
    case PROP_IMU_COMPONENT: g_value_set_uint (value, self->config.imu_component); break;
    case PROP_IMU_ID: g_value_set_int (value, self->config.imu_id == 256 ? -1 : (gint) self->config.imu_id); break;
    case PROP_POSITION_SYSTEM: g_value_set_uint (value, self->config.position_system); break;
    case PROP_POSITION_COMPONENT: g_value_set_uint (value, self->config.position_component); break;
    case PROP_ATTITUDE_SYSTEM: g_value_set_uint (value, self->config.attitude_system); break;
    case PROP_ATTITUDE_COMPONENT: g_value_set_uint (value, self->config.attitude_component); break;
    case PROP_MAX_AGE: g_value_set_uint (value, self->config.max_age_ms); break;
    case PROP_VELOCITY_TAU: g_value_set_double (value, self->config.vertical_tau_s); break;
    case PROP_MAX_CLIMB: g_value_set_double (value, self->config.max_climb_mps); break;
    case PROP_TRUST_POSITION_ALT: g_value_set_boolean (value, self->config.trust_position_alt); break;
    case PROP_TRUST_HORIZONTAL_VELOCITY: g_value_set_boolean (value, self->config.trust_horizontal_velocity); break;
    case PROP_TRUST_PRESSURE_ALTITUDE: g_value_set_boolean (value, self->config.trust_pressure_altitude); break;
    case PROP_TRUST_PRESSURE_TIMESTAMP: g_value_set_boolean (value, self->config.trust_pressure_timestamp); break;
    case PROP_STATIONARY_FALLBACK: g_value_set_boolean (value, self->config.stationary_fallback); break;
    case PROP_STATUS: g_value_set_string (value, self->status); break;
    default: G_OBJECT_WARN_INVALID_PROPERTY_ID (object, prop_id, pspec); break;
  }
  g_mutex_unlock (&self->lock);
}

static void
gst_mav_sitl_json_finalize (GObject *object)
{
  GstMavSitlJson *self = GST_MAV_SITL_JSON (object);

  g_free (self->listen_address);
  g_free (self->allowed_address);
  g_mutex_clear (&self->lock);
  G_OBJECT_CLASS (gst_mav_sitl_json_parent_class)->finalize (object);
}

static void
gst_mav_sitl_json_init (GstMavSitlJson *self)
{
  g_mutex_init (&self->lock);
  self->listen_address = g_strdup ("0.0.0.0");
  self->allowed_address = g_strdup ("127.0.0.1");
  self->port = 9002;
  self->output_rate = 50;
  self->config.imu_id = 256;
  self->config.max_age_ms = 1000;
  self->config.vertical_tau_s = 1.0;
  self->config.max_climb_mps = 10.0;
  self->status = "waiting";
  gst_base_sink_set_sync (GST_BASE_SINK (self), FALSE);
  gst_base_sink_set_async_enabled (GST_BASE_SINK (self), FALSE);
  gst_base_sink_set_last_sample_enabled (GST_BASE_SINK (self), FALSE);
}

static void
gst_mav_sitl_json_class_init (GstMavSitlJsonClass *klass)
{
  GObjectClass *object_class = G_OBJECT_CLASS (klass);
  GstElementClass *element_class = GST_ELEMENT_CLASS (klass);
  GstBaseSinkClass *sink_class = GST_BASE_SINK_CLASS (klass);
  GParamFlags flags = G_PARAM_READWRITE | G_PARAM_STATIC_STRINGS | GST_PARAM_MUTABLE_READY;

  object_class->set_property = gst_mav_sitl_json_set_property;
  object_class->get_property = gst_mav_sitl_json_get_property;
  object_class->finalize = gst_mav_sitl_json_finalize;
  element_class->change_state = gst_mav_sitl_json_change_state;
  sink_class->start = gst_mav_sitl_json_start;
  sink_class->stop = gst_mav_sitl_json_stop;
  sink_class->render = gst_mav_sitl_json_render;
  sink_class->event = gst_mav_sitl_json_event;

  properties[PROP_LISTEN_ADDRESS] = g_param_spec_string ("listen-address", "Listen address", "Numeric local IP address", "0.0.0.0", flags);
  properties[PROP_ALLOWED_ADDRESS] = g_param_spec_string ("allowed-sitl-address", "Allowed SITL address", "Only accept servo packets from this numeric unicast IP; not authentication", "127.0.0.1", flags);
  properties[PROP_PORT] = g_param_spec_uint ("port", "Port", "Local UDP port, or zero for an ephemeral port", 0, 65535, 9002, flags);
  properties[PROP_BOUND_PORT] = g_param_spec_uint ("bound-port", "Bound port", "Bound UDP port, or zero when stopped", 0, 65535, 0, G_PARAM_READABLE | G_PARAM_STATIC_STRINGS);
  properties[PROP_OUTPUT_RATE] = g_param_spec_uint ("output-rate-hz", "Output rate", "Maximum state output rate in Hz", 1, 1000, 50, flags);
  properties[PROP_IMU_SYSTEM] = g_param_spec_uint ("input-imu-system-id", "IMU system", "MAVLink system ID, zero selects the first source", 0, 255, 0, flags);
  properties[PROP_IMU_COMPONENT] = g_param_spec_uint ("input-imu-component-id", "IMU component", "MAVLink component ID, zero selects the first source", 0, 255, 0, flags);
  properties[PROP_IMU_ID] = g_param_spec_int ("input-imu-id", "IMU ID", "IMU ID, or -1 to select the first source", -1, 255, -1, flags);
  properties[PROP_POSITION_SYSTEM] = g_param_spec_uint ("input-position-system-id", "Position system", "MAVLink system ID, zero selects the first source", 0, 255, 0, flags);
  properties[PROP_POSITION_COMPONENT] = g_param_spec_uint ("input-position-component-id", "Position component", "MAVLink component ID, zero selects the first source", 0, 255, 0, flags);
  properties[PROP_ATTITUDE_SYSTEM] = g_param_spec_uint ("input-attitude-system-id", "Attitude system", "MAVLink system ID, zero selects the first source", 0, 255, 0, flags);
  properties[PROP_ATTITUDE_COMPONENT] = g_param_spec_uint ("input-attitude-component-id", "Attitude component", "MAVLink component ID, zero selects the first source", 0, 255, 0, flags);
  properties[PROP_MAX_AGE] = g_param_spec_uint ("max-age-ms", "Maximum age", "Maximum sensor sample age in milliseconds", 1, G_MAXUINT, 1000, flags);
  properties[PROP_VELOCITY_TAU] = g_param_spec_double ("velocity-filter-tau-s", "Velocity filter time constant", "Velocity smoothing time constant in seconds", 0, G_MAXDOUBLE, 1, flags);
  properties[PROP_MAX_CLIMB] = g_param_spec_double ("max-climb-mps", "Maximum climb", "Maximum estimated climb rate in metres per second", 0, G_MAXDOUBLE, 10, flags);
  properties[PROP_TRUST_POSITION_ALT] = g_param_spec_boolean ("trust-position-alt", "Trust position altitude", "Use position altitude as absolute altitude", FALSE, flags);
  properties[PROP_TRUST_HORIZONTAL_VELOCITY] = g_param_spec_boolean ("trust-horizontal-velocity", "Trust horizontal velocity", "Use reported horizontal velocity", FALSE, flags);
  properties[PROP_TRUST_PRESSURE_ALTITUDE] = g_param_spec_boolean ("trust-pressure-altitude", "Trust pressure altitude", "Use pressure altitude as absolute altitude", FALSE, flags);
  properties[PROP_TRUST_PRESSURE_TIMESTAMP] = g_param_spec_boolean ("trust-pressure-timestamp", "Trust pressure timestamp", "Assume IMU timestamps identify pressure updates", FALSE, flags);
  properties[PROP_STATIONARY_FALLBACK] = g_param_spec_boolean ("stationary-fallback", "Stationary fallback", "Allow missing velocity to be reported as zero and mark output degraded", FALSE, flags);
  properties[PROP_STATUS] = g_param_spec_string ("status", "Status", "waiting, healthy, or degraded", "waiting", G_PARAM_READABLE | G_PARAM_STATIC_STRINGS);
  g_object_class_install_properties (object_class, N_PROPERTIES, properties);

  gst_element_class_add_static_pad_template (element_class, &sink_template);
  gst_element_class_set_static_metadata (element_class, "MAVLink SITL JSON sink",
      "Sink/Network", "Send fresh MAVLink-derived state to an allowed SITL UDP peer",
      "mavstream contributors");
}

GstElement *
gst_mav_sitl_json_new (const gchar *name)
{
  return g_object_new (GST_TYPE_MAV_SITL_JSON, "name", name, NULL);
}