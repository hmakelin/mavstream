#include "gstsensorfwsrc.h"
#include "gstmavframeparser.h"

#include <gio/gio.h>
#include <math.h>
#include <string.h>
#include <unistd.h>

#define SENSOR_SERVICE "com.nokia.SensorService"
#define MANAGER_PATH "/SensorManager"
#define MANAGER_INTERFACE "local.SensorManager"
#define RETRY_US (5 * G_USEC_PER_SEC)

typedef struct {
  const gchar *name;
  const gchar *id;
  const gchar *interface;
  const gchar *getter;
} SensorConfig;

static const SensorConfig sensor_config[] = {
  {"accel", "accelerometersensor", "local.AccelerometerSensor", "xyz"},
  {"gyro", "gyroscopesensor", "local.GyroscopeSensor", "value"},
  {"magnetometer", "magnetometersensor", "local.MagnetometerSensor", "magneticField"},
  {"compass", "compasssensor", "local.CompassSensor", "value"},
  {"pressure", "pressuresensor", "local.PressureSensor", "pressure"},
};

typedef struct {
  gint32 session;
  gboolean active;
  gboolean have_timestamp;
  guint64 timestamp;
  gint64 retry_at;
} SensorState;

struct _GstSensorFwSrc {
  GstPushSrc parent;
  gchar *sensors;
  guint selected;
  guint poll_rate;
  guint interval;
  guint timeout;
  guint sysid;
  guint compid;
  gdouble roll, pitch, yaw;
  GDBusConnection *bus;
  GCancellable *cancel;
  GMutex mutex;
  GCond cond;
  gboolean unlocked;
  SensorState state[G_N_ELEMENTS (sensor_config)];
  gint64 next_poll;
  guint8 sequence;
  guint8 last_imu[60];
  GstBuffer *pending;
};

enum {
  PROP_0, PROP_SENSORS, PROP_POLL_RATE, PROP_INTERVAL, PROP_TIMEOUT,
  PROP_SYSID, PROP_COMPID, PROP_ROLL, PROP_PITCH, PROP_YAW
};

G_DEFINE_TYPE (GstSensorFwSrc, gst_sensor_fw_src, GST_TYPE_PUSH_SRC)
GST_ELEMENT_REGISTER_DEFINE (sensorfwsrc, "sensorfwsrc", GST_RANK_NONE, GST_TYPE_SENSOR_FW_SRC)

static GstStaticPadTemplate src_template = GST_STATIC_PAD_TEMPLATE (
    "src", GST_PAD_SRC, GST_PAD_ALWAYS, GST_STATIC_CAPS ("application/x-mavlink"));

static GVariant *
sensor_call (GstSensorFwSrc *self, const gchar *path, const gchar *interface,
    const gchar *method, GVariant *parameters, GCancellable *cancel, gint timeout,
    GError **error)
{
  return g_dbus_connection_call_sync (self->bus, SENSOR_SERVICE, path, interface,
      method, parameters, NULL, G_DBUS_CALL_FLAGS_NONE, timeout, cancel, error);
}

static gchar *
sensor_path (guint index)
{
  return g_strdup_printf (MANAGER_PATH "/%s", sensor_config[index].id);
}

static void
release_sensor (GstSensorFwSrc *self, guint index, GCancellable *cancel, gint timeout)
{
  SensorState *state = &self->state[index];
  GVariant *reply;
  gchar *path;

  if (state->session < 0 || self->bus == NULL)
    goto reset;
  path = sensor_path (index);
  if (state->active) {
    reply = sensor_call (self, path, sensor_config[index].interface, "stop",
        g_variant_new ("(i)", state->session), cancel, timeout, NULL);
    if (reply != NULL)
      g_variant_unref (reply);
  }
  g_free (path);
  reply = sensor_call (self, MANAGER_PATH, MANAGER_INTERFACE, "releaseSensor",
      g_variant_new ("(six)", sensor_config[index].id, state->session,
          (gint64) getpid ()), cancel, timeout, NULL);
  if (reply != NULL)
    g_variant_unref (reply);
reset:
  state->session = -1;
  state->active = FALSE;
  state->have_timestamp = FALSE;
}

static gboolean
connect_sensor (GstSensorFwSrc *self, guint index)
{
  const SensorConfig *config = &sensor_config[index];
  SensorState *state = &self->state[index];
  GVariant *reply = NULL;
  GError *error = NULL;
  gchar *path = NULL;

  reply = sensor_call (self, MANAGER_PATH, MANAGER_INTERFACE, "loadPlugin",
      g_variant_new ("(s)", config->id), self->cancel, self->timeout, &error);
  if (reply == NULL)
    goto failed;
  g_variant_unref (reply);
  reply = sensor_call (self, MANAGER_PATH, MANAGER_INTERFACE, "requestSensor",
      g_variant_new ("(sx)", config->id, (gint64) getpid ()), self->cancel,
      self->timeout, &error);
  if (reply == NULL)
    goto failed;
  if (!g_variant_is_of_type (reply, G_VARIANT_TYPE ("(i)"))) {
    g_set_error_literal (&error, G_IO_ERROR, G_IO_ERROR_INVALID_DATA,
        "requestSensor did not return an int32 session");
    g_variant_unref (reply);
    goto failed;
  }
  g_variant_get (reply, "(i)", &state->session);
  g_variant_unref (reply);
  if (state->session < 0) {
    g_set_error_literal (&error, G_IO_ERROR, G_IO_ERROR_FAILED,
        "requestSensor returned a negative session");
    goto failed;
  }
  path = sensor_path (index);
  if (self->interval > 0) {
    reply = sensor_call (self, path, config->interface, "setInterval",
        g_variant_new ("(ii)", state->session, (gint32) self->interval),
        self->cancel, self->timeout, NULL);
    if (reply != NULL)
      g_variant_unref (reply);
  }
  reply = sensor_call (self, path, config->interface, "start",
      g_variant_new ("(i)", state->session), self->cancel, self->timeout, &error);
  if (reply == NULL)
    goto failed;
  g_variant_unref (reply);
  g_free (path);
  state->active = TRUE;
  GST_INFO_OBJECT (self, "Connected to %s", config->id);
  return TRUE;

failed:
  if (error != NULL && !g_error_matches (error, G_IO_ERROR, G_IO_ERROR_CANCELLED))
    GST_WARNING_OBJECT (self, "%s unavailable: %s", config->id, error->message);
  if (!g_cancellable_is_cancelled (self->cancel))
    release_sensor (self, index, self->cancel, self->timeout);
  g_clear_error (&error);
  g_free (path);
  state->retry_at = g_get_monotonic_time () + RETRY_US;
  return FALSE;
}

static gboolean
number_value (GVariant *value, gdouble *result)
{
  switch (g_variant_classify (value)) {
    case G_VARIANT_CLASS_BYTE: *result = g_variant_get_byte (value); return TRUE;
    case G_VARIANT_CLASS_INT16: *result = g_variant_get_int16 (value); return TRUE;
    case G_VARIANT_CLASS_UINT16: *result = g_variant_get_uint16 (value); return TRUE;
    case G_VARIANT_CLASS_INT32: *result = g_variant_get_int32 (value); return TRUE;
    case G_VARIANT_CLASS_UINT32: *result = g_variant_get_uint32 (value); return TRUE;
    case G_VARIANT_CLASS_INT64: *result = (gdouble) g_variant_get_int64 (value); return TRUE;
    case G_VARIANT_CLASS_UINT64: *result = (gdouble) g_variant_get_uint64 (value); return TRUE;
    case G_VARIANT_CLASS_DOUBLE: *result = g_variant_get_double (value); return isfinite (*result);
    default: return FALSE;
  }
}

static gboolean
read_sensor (GstSensorFwSrc *self, guint index, gdouble *values, guint count)
{
  SensorState *state = &self->state[index];
  GVariant *reply, *tuple, *child;
  GError *error = NULL;
  gchar *path = sensor_path (index);
  guint pos;
  gboolean valid = TRUE;
  guint64 timestamp;

  reply = sensor_call (self, path, sensor_config[index].interface,
      sensor_config[index].getter, NULL, self->cancel, self->timeout, &error);
  g_free (path);
  if (reply == NULL) {
    if (error != NULL && !g_error_matches (error, G_IO_ERROR, G_IO_ERROR_CANCELLED))
      GST_WARNING_OBJECT (self, "Failed to read %s: %s", sensor_config[index].id, error->message);
    g_clear_error (&error);
    if (!g_cancellable_is_cancelled (self->cancel))
      release_sensor (self, index, self->cancel, self->timeout);
    state->retry_at = g_get_monotonic_time () + RETRY_US;
    return FALSE;
  }
  tuple = reply;
  if (g_variant_n_children (reply) == 1) {
    child = g_variant_get_child_value (reply, 0);
    if (g_variant_is_container (child))
      tuple = child;
    else
      g_variant_unref (child);
  }
  if (g_variant_n_children (tuple) != count)
    valid = FALSE;
  for (pos = 0; valid && pos < count; pos++) {
    child = g_variant_get_child_value (tuple, pos);
    valid = number_value (child, &values[pos]);
    g_variant_unref (child);
  }
  if (tuple != reply)
    g_variant_unref (tuple);
  g_variant_unref (reply);
  if (!valid || values[0] < 0 || values[0] >= (gdouble) G_MAXUINT64) {
    GST_WARNING_OBJECT (self, "Invalid %s sensor response", sensor_config[index].id);
    return FALSE;
  }
  timestamp = (guint64) values[0];
  if (state->have_timestamp && timestamp == state->timestamp)
    return FALSE;
  state->timestamp = timestamp;
  state->have_timestamp = TRUE;
  return TRUE;
}

static void
put_float (guint8 *target, gfloat value)
{
  guint32 bits;
  memcpy (&bits, &value, sizeof bits);
  GST_WRITE_UINT32_LE (target, bits);
}

static GstBuffer *
make_frame (GstSensorFwSrc *self, guint8 msgid, const guint8 *payload, guint8 length)
{
  guint8 frame[267] = {0};
  guint8 extra;
  guint16 crc;
  GstBuffer *buffer;

  if (!gst_mav_frame_parser_lookup_crc_extra (msgid, &extra))
    return NULL;
  frame[0] = 0xfd;
  frame[1] = length;
  frame[4] = self->sequence++;
  frame[5] = self->sysid;
  frame[6] = self->compid;
  frame[7] = msgid;
  memcpy (frame + 10, payload, length);
  crc = gst_mav_frame_parser_crc_calculate (frame + 1, 9 + length);
  crc = gst_mav_frame_parser_crc_accumulate (crc, extra);
  GST_WRITE_UINT16_LE (frame + 10 + length, crc);
  buffer = gst_buffer_new_allocate (NULL, 12 + length, NULL);
  gst_buffer_fill (buffer, 0, frame, 12 + length);
  return buffer;
}

static void
rotate_vector (GstSensorFwSrc *self, const gdouble *input, gdouble scale, guint8 *output)
{
  gdouble roll = self->roll * G_PI / 180.0;
  gdouble pitch = self->pitch * G_PI / 180.0;
  gdouble yaw = self->yaw * G_PI / 180.0;
  gdouble cr = cos (roll), sr = sin (roll), cp = cos (pitch), sp = sin (pitch);
  gdouble cy = cos (yaw), sy = sin (yaw);
  gdouble x = input[0] * scale, y = input[1] * scale, z = input[2] * scale;

  put_float (output, (gfloat) (cy * cp * x + (cy * sp * sr - sy * cr) * y + (cy * sp * cr + sy * sr) * z));
  put_float (output + 4, (gfloat) (sy * cp * x + (sy * sp * sr + cy * cr) * y + (sy * sp * cr - cy * sr) * z));
  put_float (output + 8, (gfloat) (-sp * x + cp * sr * y + cp * cr * z));
}

static gboolean
parse_selection (GstSensorFwSrc *self)
{
  gchar **parts;
  guint selected = 0, pos, index;
  gboolean valid = TRUE;

  if (self->sensors == NULL)
    return FALSE;
  parts = g_strsplit (self->sensors, ",", -1);
  for (pos = 0; parts[pos] != NULL && valid; pos++) {
    gchar *name = g_strstrip (parts[pos]);
    for (index = 0; index < G_N_ELEMENTS (sensor_config); index++) {
      if (g_str_equal (name, sensor_config[index].name))
        break;
    }
    if (index == G_N_ELEMENTS (sensor_config) || (selected & (1u << index)))
      valid = FALSE;
    else
      selected |= 1u << index;
  }
  g_strfreev (parts);
  self->selected = selected;
  return valid && selected != 0;
}

static gboolean
gst_sensor_fw_src_start (GstBaseSrc *base)
{
  GstSensorFwSrc *self = GST_SENSOR_FW_SRC (base);
  guint index;

  if (!parse_selection (self)) {
    GST_ELEMENT_ERROR (self, RESOURCE, SETTINGS, ("Invalid sensors selection: %s", self->sensors), (NULL));
    return FALSE;
  }
  self->cancel = g_cancellable_new ();
  self->sequence = 0;
  memset (self->last_imu, 0, sizeof self->last_imu);
  self->next_poll = 0;
  for (index = 0; index < G_N_ELEMENTS (sensor_config); index++) {
    memset (&self->state[index], 0, sizeof self->state[index]);
    self->state[index].session = -1;
  }
  g_mutex_lock (&self->mutex);
  self->unlocked = FALSE;
  g_mutex_unlock (&self->mutex);
  return TRUE;
}

static gboolean
gst_sensor_fw_src_stop (GstBaseSrc *base)
{
  GstSensorFwSrc *self = GST_SENSOR_FW_SRC (base);
  guint index;
  for (index = 0; index < G_N_ELEMENTS (sensor_config); index++)
    release_sensor (self, index, NULL, self->timeout);
  g_clear_object (&self->bus);
  g_clear_object (&self->cancel);
  gst_clear_buffer (&self->pending);
  return TRUE;
}

static gboolean
gst_sensor_fw_src_unlock (GstBaseSrc *base)
{
  GstSensorFwSrc *self = GST_SENSOR_FW_SRC (base);
  g_mutex_lock (&self->mutex);
  self->unlocked = TRUE;
  if (self->cancel != NULL)
    g_cancellable_cancel (self->cancel);
  g_cond_signal (&self->cond);
  g_mutex_unlock (&self->mutex);
  return TRUE;
}

static gboolean
gst_sensor_fw_src_unlock_stop (GstBaseSrc *base)
{
  GstSensorFwSrc *self = GST_SENSOR_FW_SRC (base);
  g_mutex_lock (&self->mutex);
  self->unlocked = FALSE;
  if (self->cancel != NULL)
    g_cancellable_reset (self->cancel);
  g_mutex_unlock (&self->mutex);
  return TRUE;
}

static GstFlowReturn
gst_sensor_fw_src_create (GstPushSrc *push, GstBuffer **buffer)
{
  GstSensorFwSrc *self = GST_SENSOR_FW_SRC (push);
  guint index;

  if (self->pending != NULL) {
    *buffer = g_steal_pointer (&self->pending);
    return GST_FLOW_OK;
  }
  for (;;) {
    guint8 payload[62] = {0}, heading[18] = {0};
    guint16 updated = 0;
    guint64 measurement_time = 0;
    gboolean have_gyro_time = FALSE;
    gint64 now;
    gdouble values[8];
    gboolean have_heading = FALSE;
    GError *error = NULL;

    memcpy (payload, self->last_imu, sizeof self->last_imu);
    g_mutex_lock (&self->mutex);
    while (!self->unlocked && g_get_monotonic_time () < self->next_poll)
      g_cond_wait_until (&self->cond, &self->mutex, self->next_poll);
    if (self->unlocked) {
      g_mutex_unlock (&self->mutex);
      return GST_FLOW_FLUSHING;
    }
    g_mutex_unlock (&self->mutex);
    now = g_get_monotonic_time ();
    self->next_poll = now + G_USEC_PER_SEC / self->poll_rate;
    if (self->bus == NULL || g_dbus_connection_is_closed (self->bus)) {
      for (index = 0; index < G_N_ELEMENTS (sensor_config); index++) {
        self->state[index].session = -1;
        self->state[index].active = FALSE;
        self->state[index].have_timestamp = FALSE;
      }
      g_clear_object (&self->bus);
      self->bus = g_bus_get_sync (G_BUS_TYPE_SYSTEM, self->cancel, &error);
      if (self->bus == NULL) {
        if (error != NULL && !g_error_matches (error, G_IO_ERROR, G_IO_ERROR_CANCELLED))
          GST_WARNING_OBJECT (self, "System D-Bus unavailable: %s", error->message);
        g_clear_error (&error);
        self->next_poll = now + RETRY_US;
        continue;
      }
    }
    for (index = 0; index < G_N_ELEMENTS (sensor_config); index++) {
      SensorState *state = &self->state[index];
      if (!(self->selected & (1u << index)))
        continue;
      if (!state->active && state->session >= 0)
        release_sensor (self, index, self->cancel, self->timeout);
      if (!state->active && now >= state->retry_at)
        connect_sensor (self, index);
      if (!state->active)
        continue;
      if (!read_sensor (self, index, values, index == 2 ? 8 : index == 3 ? 5 : index == 4 ? 2 : 4))
        continue;
      if (index != 3 && (!have_gyro_time || index == 1)) {
        measurement_time = state->timestamp;
        have_gyro_time = index == 1;
      }
      switch (index) {
        case 0: rotate_vector (self, values + 1, 9.80665 / 1000.0, payload + 8); updated |= 7; break;
        case 1: rotate_vector (self, values + 1, G_PI / 180000.0, payload + 20); updated |= 7 << 3; break;
        case 2: rotate_vector (self, values + 2, 1e-5, payload + 32); updated |= 7 << 6; break;
        case 3:
          GST_WRITE_UINT32_LE (heading, (guint32) (state->timestamp / 1000));
          put_float (heading + 4, (gfloat) values[1]);
          memcpy (heading + 8, "heading", 7);
          have_heading = TRUE;
          break;
        case 4: put_float (payload + 44, (gfloat) (values[1] / 100.0)); updated |= 1 << 9; break;
      }
    }
    if (updated != 0) {
      GST_WRITE_UINT64_LE (payload, measurement_time);
      GST_WRITE_UINT16_LE (payload + 60, updated);
      memcpy (self->last_imu, payload, sizeof self->last_imu);
      *buffer = make_frame (self, 105, payload, sizeof payload);
      if (have_heading)
        self->pending = make_frame (self, 251, heading, sizeof heading);
      return *buffer != NULL ? GST_FLOW_OK : GST_FLOW_ERROR;
    }
    if (have_heading) {
      *buffer = make_frame (self, 251, heading, sizeof heading);
      return *buffer != NULL ? GST_FLOW_OK : GST_FLOW_ERROR;
    }
  }
}

static void
gst_sensor_fw_src_set_property (GObject *object, guint prop, const GValue *value, GParamSpec *spec)
{
  GstSensorFwSrc *self = GST_SENSOR_FW_SRC (object);
  switch (prop) {
    case PROP_SENSORS: g_free (self->sensors); self->sensors = g_value_dup_string (value); break;
    case PROP_POLL_RATE: self->poll_rate = g_value_get_uint (value); break;
    case PROP_INTERVAL: self->interval = g_value_get_uint (value); break;
    case PROP_TIMEOUT: self->timeout = g_value_get_uint (value); break;
    case PROP_SYSID: self->sysid = g_value_get_uint (value); break;
    case PROP_COMPID: self->compid = g_value_get_uint (value); break;
    case PROP_ROLL: self->roll = g_value_get_double (value); break;
    case PROP_PITCH: self->pitch = g_value_get_double (value); break;
    case PROP_YAW: self->yaw = g_value_get_double (value); break;
    default: G_OBJECT_WARN_INVALID_PROPERTY_ID (object, prop, spec);
  }
}

static void
gst_sensor_fw_src_get_property (GObject *object, guint prop, GValue *value, GParamSpec *spec)
{
  GstSensorFwSrc *self = GST_SENSOR_FW_SRC (object);
  switch (prop) {
    case PROP_SENSORS: g_value_set_string (value, self->sensors); break;
    case PROP_POLL_RATE: g_value_set_uint (value, self->poll_rate); break;
    case PROP_INTERVAL: g_value_set_uint (value, self->interval); break;
    case PROP_TIMEOUT: g_value_set_uint (value, self->timeout); break;
    case PROP_SYSID: g_value_set_uint (value, self->sysid); break;
    case PROP_COMPID: g_value_set_uint (value, self->compid); break;
    case PROP_ROLL: g_value_set_double (value, self->roll); break;
    case PROP_PITCH: g_value_set_double (value, self->pitch); break;
    case PROP_YAW: g_value_set_double (value, self->yaw); break;
    default: G_OBJECT_WARN_INVALID_PROPERTY_ID (object, prop, spec);
  }
}

static void
gst_sensor_fw_src_finalize (GObject *object)
{
  GstSensorFwSrc *self = GST_SENSOR_FW_SRC (object);
  g_free (self->sensors);
  g_mutex_clear (&self->mutex);
  g_cond_clear (&self->cond);
  G_OBJECT_CLASS (gst_sensor_fw_src_parent_class)->finalize (object);
}

static void
gst_sensor_fw_src_class_init (GstSensorFwSrcClass *klass)
{
  GObjectClass *object = G_OBJECT_CLASS (klass);
  GstElementClass *element = GST_ELEMENT_CLASS (klass);
  GstBaseSrcClass *base = GST_BASE_SRC_CLASS (klass);
  GParamFlags flags = G_PARAM_READWRITE | G_PARAM_STATIC_STRINGS | GST_PARAM_MUTABLE_READY;

  object->set_property = gst_sensor_fw_src_set_property;
  object->get_property = gst_sensor_fw_src_get_property;
  object->finalize = gst_sensor_fw_src_finalize;
  g_object_class_install_property (object, PROP_SENSORS, g_param_spec_string ("sensors", "Sensors", "Comma-separated sensor names", "accel,gyro,magnetometer,compass,pressure", flags));
  g_object_class_install_property (object, PROP_POLL_RATE, g_param_spec_uint ("poll-rate-hz", "Poll rate", "Polling rate in Hz", 1, 1000, 10, flags));
  g_object_class_install_property (object, PROP_INTERVAL, g_param_spec_uint ("sensor-interval-ms", "Sensor interval", "Requested sensor interval in milliseconds, or 0 to leave unchanged", 0, G_MAXINT32, 50, flags));
  g_object_class_install_property (object, PROP_TIMEOUT, g_param_spec_uint ("dbus-timeout-ms", "D-Bus timeout", "D-Bus call timeout in milliseconds", 1, G_MAXINT32, 2000, flags));
  g_object_class_install_property (object, PROP_SYSID, g_param_spec_uint ("system-id", "System ID", "MAVLink system ID", 1, 255, 1, flags));
  g_object_class_install_property (object, PROP_COMPID, g_param_spec_uint ("component-id", "Component ID", "MAVLink component ID", 1, 255, 1, flags));
  g_object_class_install_property (object, PROP_ROLL, g_param_spec_double ("mount-roll-deg", "Mount roll", "Sensor-to-body roll in degrees", -180, 180, 0, flags));
  g_object_class_install_property (object, PROP_PITCH, g_param_spec_double ("mount-pitch-deg", "Mount pitch", "Sensor-to-body pitch in degrees", -180, 180, 0, flags));
  g_object_class_install_property (object, PROP_YAW, g_param_spec_double ("mount-yaw-deg", "Mount yaw", "Sensor-to-body yaw in degrees", -180, 180, 0, flags));
  gst_element_class_add_static_pad_template (element, &src_template);
  gst_element_class_set_static_metadata (element, "SensorFW source", "Source/Sensor", "Read SensorFW sensors as MAVLink frames", "mavstream");
  base->start = gst_sensor_fw_src_start;
  base->stop = gst_sensor_fw_src_stop;
  base->unlock = gst_sensor_fw_src_unlock;
  base->unlock_stop = gst_sensor_fw_src_unlock_stop;
  GST_PUSH_SRC_CLASS (klass)->create = gst_sensor_fw_src_create;
}

static void
gst_sensor_fw_src_init (GstSensorFwSrc *self)
{
  self->sensors = g_strdup ("accel,gyro,magnetometer,compass,pressure");
  self->poll_rate = 10;
  self->interval = 50;
  self->timeout = 2000;
  self->sysid = 1;
  self->compid = 1;
  g_mutex_init (&self->mutex);
  g_cond_init (&self->cond);
  gst_base_src_set_live (GST_BASE_SRC (self), TRUE);
  gst_base_src_set_format (GST_BASE_SRC (self), GST_FORMAT_TIME);
  gst_base_src_set_do_timestamp (GST_BASE_SRC (self), TRUE);
}