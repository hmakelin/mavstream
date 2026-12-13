#include "gstmavmadgwick.h"
#include "gstmavframeparser.h"
#include "mavmadgwick.h"

#include <math.h>
#include <string.h>

typedef struct {
  double vector[3];
  guint64 timestamp;
  gboolean valid;
} Measurement;

struct _GstMavMadgwick {
  GstElement parent;
  GstPad *sinkpad, *srcpad;
  MavMadgwick filter;
  Measurement acceleration, magnetic;
  guint64 last_gyro, epoch;
  gboolean have_gyro, have_source;
  guint8 source_system, source_component, source_imu, sequence;
  guint input_system, input_component, output_system, output_component;
  gint input_imu;
  guint max_age_ms, max_gap_ms;
  double beta, declination;
};

enum {
  PROP_0, PROP_BETA, PROP_DECLINATION, PROP_MAX_AGE, PROP_MAX_GAP,
  PROP_INPUT_SYSTEM, PROP_INPUT_COMPONENT, PROP_INPUT_IMU, PROP_OUTPUT_SYSTEM, PROP_OUTPUT_COMPONENT
};

G_DEFINE_TYPE (GstMavMadgwick, gst_mav_madgwick, GST_TYPE_ELEMENT)
GST_ELEMENT_REGISTER_DEFINE (mavmadgwick, "mavmadgwick", GST_RANK_NONE, GST_TYPE_MAV_MADGWICK)

static GstStaticPadTemplate sink_template = GST_STATIC_PAD_TEMPLATE (
    "sink", GST_PAD_SINK, GST_PAD_ALWAYS, GST_STATIC_CAPS ("application/x-mavlink"));
static GstStaticPadTemplate src_template = GST_STATIC_PAD_TEMPLATE (
    "src", GST_PAD_SRC, GST_PAD_ALWAYS, GST_STATIC_CAPS ("application/x-mavlink"));

static void
reset_estimate (GstMavMadgwick *self, gboolean clear_source)
{
  mav_madgwick_reset (&self->filter);
  memset (&self->acceleration, 0, sizeof self->acceleration);
  memset (&self->magnetic, 0, sizeof self->magnetic);
  self->have_gyro = FALSE;
  self->last_gyro = 0;
  self->epoch = 0;
  if (clear_source) {
    self->have_source = FALSE;
    self->sequence = 0;
  }
}

static float
read_float (const guint8 *data)
{
  guint32 bits = GST_READ_UINT32_LE (data);
  float value;
  memcpy (&value, &bits, sizeof value);
  return value;
}

static void
write_float (guint8 *data, float value)
{
  guint32 bits;
  memcpy (&bits, &value, sizeof bits);
  GST_WRITE_UINT32_LE (data, bits);
}

static gboolean
read_vector (const guint8 *payload, guint offset, double vector[3])
{
  guint index;
  double magnitude = 0;
  for (index = 0; index < 3; index++) {
    vector[index] = read_float (payload + offset + index * 4);
    if (!isfinite (vector[index]))
      return FALSE;
    magnitude += vector[index] * vector[index];
  }
  return isfinite (magnitude) && magnitude > 1e-24;
}

static gboolean
is_fresh (const Measurement *measurement, guint64 time, guint max_age_ms)
{
  return measurement->valid && time >= measurement->timestamp &&
      time - measurement->timestamp <= (guint64) max_age_ms * 1000;
}

static GstBuffer *
make_attitude (GstMavMadgwick *self, guint64 time, const double gyro[3],
    const GstBuffer *input)
{
  guint8 frame[44] = {0};
  double half_angle = self->declination * G_PI / 360.0;
  double cosine = cos (half_angle), sine = sin (half_angle);
  const double *quat = self->filter.quaternion;
  double corrected[4] = {cosine * quat[0] - sine * quat[3],
    cosine * quat[1] - sine * quat[2], cosine * quat[2] + sine * quat[1],
    cosine * quat[3] + sine * quat[0]};
  guint16 crc;
  guint index;
  GstBuffer *result;

  frame[0] = 0xfd;
  frame[1] = 32;
  frame[4] = self->sequence++;
  frame[5] = self->output_system ? self->output_system : self->source_system;
  frame[6] = self->output_component;
  frame[7] = 31;
  GST_WRITE_UINT32_LE (frame + 10, (guint32) ((time - self->epoch) / 1000));
  for (index = 0; index < 4; index++)
    write_float (frame + 14 + index * 4, (float) corrected[index]);
  for (index = 0; index < 3; index++)
    write_float (frame + 30 + index * 4, (float) gyro[index]);
  crc = gst_mav_frame_parser_crc_calculate (frame + 1, 41);
  crc = gst_mav_frame_parser_crc_accumulate (crc, 246);
  GST_WRITE_UINT16_LE (frame + 42, crc);
  result = gst_buffer_new_allocate (NULL, sizeof frame, NULL);
  gst_buffer_fill (result, 0, frame, sizeof frame);
  GST_BUFFER_PTS (result) = GST_BUFFER_PTS (input);
  GST_BUFFER_DTS (result) = GST_BUFFER_DTS (input);
  GST_BUFFER_DURATION (result) = GST_BUFFER_DURATION (input);
  return result;
}

static GstBuffer *
process_imu (GstMavMadgwick *self, GstBuffer *buffer)
{
  GstMapInfo map;
  guint8 payload[63] = {0}, system, component, imu_id, length, version;
  guint16 crc, updated;
  guint64 time;
  gsize header_size, signature_size, offset;
  double vector[3], gyro[3];
  const double *accel, *magnetic;
  gboolean gyro_update;
  guint index;

  if (!gst_buffer_map (buffer, &map, GST_MAP_READ))
    return NULL;
  if (map.size < 8 || (map.data[0] != 0xfe && map.data[0] != 0xfd))
    goto ignored;
  version = map.data[0] == 0xfe ? 1 : 2;
  header_size = version == 1 ? 6 : 10;
  if (map.size < header_size + 2)
    goto ignored;
  length = map.data[1];
  signature_size = version == 2 && (map.data[2] & 1) ? 13 : 0;
  if (map.size != header_size + length + 2 + signature_size ||
      (version == 2 && (map.data[2] & ~1)) ||
      (version == 1 && (map.data[5] != 105 || length < 62)) ||
      (version == 2 && (map.data[7] != 105 || map.data[8] != 0 || map.data[9] != 0)))
    goto ignored;
  crc = gst_mav_frame_parser_crc_calculate (map.data + 1, header_size - 1 + length);
  crc = gst_mav_frame_parser_crc_accumulate (crc, 93);
  if (crc != GST_READ_UINT16_LE (map.data + header_size + length))
    goto ignored;
  system = map.data[version == 1 ? 3 : 5];
  component = map.data[version == 1 ? 4 : 6];
    imu_id = length > 62 ? map.data[header_size + 62] : 0;
  if ((self->input_system && system != self->input_system) ||
      (self->input_component && component != self->input_component) ||
      (self->input_imu >= 0 && imu_id != self->input_imu) ||
      (self->have_source && (self->source_system != system ||
        self->source_component != component || self->source_imu != imu_id)))
    goto ignored;
  memcpy (payload, map.data + header_size, MIN ((gsize) length, sizeof payload));
  gst_buffer_unmap (buffer, &map);

  time = GST_READ_UINT64_LE (payload);
  updated = GST_READ_UINT16_LE (payload + 60);
  if (time == 0)
    return NULL;
  gyro_update = (updated & 0x38) == 0x38;
  if (gyro_update) {
    for (index = 0; index < 3; index++) {
      gyro[index] = read_float (payload + 20 + 4 * index);
      if (!isfinite (gyro[index]))
        return NULL;
    }
    if (self->have_gyro && time == self->last_gyro)
      return NULL;
    if (self->have_gyro && (time < self->last_gyro ||
            time - self->last_gyro > (guint64) self->max_gap_ms * 1000))
      reset_estimate (self, FALSE);
  }
  if (!self->have_source) {
    self->source_system = system;
    self->source_component = component;
    self->source_imu = imu_id;
    self->have_source = TRUE;
  }
  for (index = 0; index < 2; index++) {
    Measurement *measurement = index == 0 ? &self->acceleration : &self->magnetic;
    guint mask = index == 0 ? 0x7 : 0x1c0;
    offset = index == 0 ? 8 : 32;
    if ((updated & mask) == mask) {
      measurement->valid = read_vector (payload, offset, vector);
      if (measurement->valid) {
        memcpy (measurement->vector, vector, sizeof vector);
        measurement->timestamp = time;
      }
    }
  }
  if (!gyro_update)
    return NULL;
  accel = is_fresh (&self->acceleration, time, self->max_age_ms) ? self->acceleration.vector : NULL;
  magnetic = is_fresh (&self->magnetic, time, self->max_age_ms) ? self->magnetic.vector : NULL;
  if (!self->filter.initialized) {
    if (accel == NULL || !mav_madgwick_initialize (&self->filter, accel, magnetic))
      return NULL;
    self->epoch = time >= G_GUINT64_CONSTANT (100000000000000) ? time : 0;
  } else if (self->have_gyro && !mav_madgwick_update (&self->filter, gyro, accel,
          magnetic, self->beta, (double) (time - self->last_gyro) / 1000000.0)) {
    reset_estimate (self, FALSE);
    return NULL;
  }
  self->last_gyro = time;
  self->have_gyro = TRUE;
  return make_attitude (self, time, gyro, buffer);

ignored:
  gst_buffer_unmap (buffer, &map);
  return NULL;
}

static GstFlowReturn
chain (GstPad *pad, GstObject *parent, GstBuffer *buffer)
{
  GstMavMadgwick *self = GST_MAV_MADGWICK (parent);
  GstBuffer *attitude;
  GstFlowReturn flow;
  (void) pad;
  if (GST_BUFFER_FLAG_IS_SET (buffer, GST_BUFFER_FLAG_DISCONT))
    reset_estimate (self, TRUE);
  attitude = process_imu (self, buffer);
  flow = gst_pad_push (self->srcpad, buffer);
  if (attitude == NULL)
    return flow;
  if (flow != GST_FLOW_OK) {
    gst_buffer_unref (attitude);
    return flow;
  }
  return gst_pad_push (self->srcpad, attitude);
}

static gboolean
sink_event (GstPad *pad, GstObject *parent, GstEvent *event)
{
  GstMavMadgwick *self = GST_MAV_MADGWICK (parent);
  if (GST_EVENT_TYPE (event) == GST_EVENT_STREAM_START ||
      GST_EVENT_TYPE (event) == GST_EVENT_FLUSH_STOP ||
      GST_EVENT_TYPE (event) == GST_EVENT_SEGMENT)
    reset_estimate (self, TRUE);
  return gst_pad_event_default (pad, parent, event);
}

static void
set_property (GObject *object, guint prop, const GValue *value, GParamSpec *spec)
{
  GstMavMadgwick *self = GST_MAV_MADGWICK (object);
  switch (prop) {
    case PROP_BETA: self->beta = g_value_get_double (value); break;
    case PROP_DECLINATION: self->declination = g_value_get_double (value); break;
    case PROP_MAX_AGE: self->max_age_ms = g_value_get_uint (value); break;
    case PROP_MAX_GAP: self->max_gap_ms = g_value_get_uint (value); break;
    case PROP_INPUT_SYSTEM: self->input_system = g_value_get_uint (value); break;
    case PROP_INPUT_COMPONENT: self->input_component = g_value_get_uint (value); break;
    case PROP_INPUT_IMU: self->input_imu = g_value_get_int (value); break;
    case PROP_OUTPUT_SYSTEM: self->output_system = g_value_get_uint (value); break;
    case PROP_OUTPUT_COMPONENT: self->output_component = g_value_get_uint (value); break;
    default: G_OBJECT_WARN_INVALID_PROPERTY_ID (object, prop, spec);
  }
}

static void
get_property (GObject *object, guint prop, GValue *value, GParamSpec *spec)
{
  GstMavMadgwick *self = GST_MAV_MADGWICK (object);
  switch (prop) {
    case PROP_BETA: g_value_set_double (value, self->beta); break;
    case PROP_DECLINATION: g_value_set_double (value, self->declination); break;
    case PROP_MAX_AGE: g_value_set_uint (value, self->max_age_ms); break;
    case PROP_MAX_GAP: g_value_set_uint (value, self->max_gap_ms); break;
    case PROP_INPUT_SYSTEM: g_value_set_uint (value, self->input_system); break;
    case PROP_INPUT_COMPONENT: g_value_set_uint (value, self->input_component); break;
    case PROP_INPUT_IMU: g_value_set_int (value, self->input_imu); break;
    case PROP_OUTPUT_SYSTEM: g_value_set_uint (value, self->output_system); break;
    case PROP_OUTPUT_COMPONENT: g_value_set_uint (value, self->output_component); break;
    default: G_OBJECT_WARN_INVALID_PROPERTY_ID (object, prop, spec);
  }
}

static void
gst_mav_madgwick_class_init (GstMavMadgwickClass *klass)
{
  GObjectClass *object = G_OBJECT_CLASS (klass);
  GstElementClass *element = GST_ELEMENT_CLASS (klass);
  GParamFlags flags = G_PARAM_READWRITE | G_PARAM_STATIC_STRINGS | GST_PARAM_MUTABLE_READY;
  object->set_property = set_property;
  object->get_property = get_property;
  g_object_class_install_property (object, PROP_BETA, g_param_spec_double ("beta", "Beta", "Madgwick correction gain", 0, 10, 0.1, flags));
  g_object_class_install_property (object, PROP_DECLINATION, g_param_spec_double ("declination-deg", "Declination", "Magnetic declination in degrees, east positive", -180, 180, 0, flags));
  g_object_class_install_property (object, PROP_MAX_AGE, g_param_spec_uint ("max-sample-age-ms", "Maximum sample age", "Maximum accelerometer and magnetometer age in milliseconds", 0, G_MAXUINT, 200, flags));
  g_object_class_install_property (object, PROP_MAX_GAP, g_param_spec_uint ("max-gap-ms", "Maximum gyro gap", "Reset after a larger gyro timestamp gap in milliseconds", 1, G_MAXUINT, 1000, flags));
  g_object_class_install_property (object, PROP_INPUT_SYSTEM, g_param_spec_uint ("input-system-id", "Input system ID", "Select input system ID, 0 chooses the first", 0, 255, 0, flags));
  g_object_class_install_property (object, PROP_INPUT_COMPONENT, g_param_spec_uint ("input-component-id", "Input component ID", "Select input component ID, 0 chooses the first", 0, 255, 0, flags));
  g_object_class_install_property (object, PROP_INPUT_IMU, g_param_spec_int ("input-imu-id", "Input IMU ID", "Select HIGHRES_IMU id, -1 chooses the first", -1, 255, -1, flags));
  g_object_class_install_property (object, PROP_OUTPUT_SYSTEM, g_param_spec_uint ("system-id", "Output system ID", "Output system ID, 0 inherits input", 0, 255, 0, flags));
  g_object_class_install_property (object, PROP_OUTPUT_COMPONENT, g_param_spec_uint ("component-id", "Output component ID", "Output MAVLink component ID", 1, 255, 191, flags));
  gst_element_class_add_static_pad_template (element, &sink_template);
  gst_element_class_add_static_pad_template (element, &src_template);
  gst_element_class_set_static_metadata (element, "MAVLink Madgwick attitude", "Filter/Sensor", "Estimate NED attitude from MAVLink HIGHRES_IMU", "mavstream contributors");
}

static void
gst_mav_madgwick_init (GstMavMadgwick *self)
{
  self->beta = 0.1;
  self->max_age_ms = 200;
  self->max_gap_ms = 1000;
  self->output_component = 191;
  self->input_imu = -1;
  reset_estimate (self, TRUE);
  self->sinkpad = gst_pad_new_from_static_template (&sink_template, "sink");
  gst_pad_set_chain_function (self->sinkpad, chain);
  gst_pad_set_event_function (self->sinkpad, sink_event);
  gst_element_add_pad (GST_ELEMENT (self), self->sinkpad);
  self->srcpad = gst_pad_new_from_static_template (&src_template, "src");
  gst_element_add_pad (GST_ELEMENT (self), self->srcpad);
}