#include "mavsitlstate.h"
#include "gstmavframeparser.h"

#include <math.h>
#include <string.h>

#define EARTH_RADIUS_M 6371000.0
#define MAX_HORIZONTAL_MPS 100.0
#define MAX_SENSOR_VALUE 1000000.0

typedef struct {
  double value;
  gint64 receipt;
  gboolean valid;
} Sample;

typedef struct {
  gboolean locked;
  guint system, component, id;
} Source;

typedef struct {
  gboolean valid;
  guint64 source_time;
  gint64 receipt;
  double first, second;
} Baseline;

struct _MavSitlState {
  MavSitlConfig config;
  Source imu_source, position_source, attitude_source;
  Sample accel[3], gyro[3], latitude, longitude, position_alt, pressure_alt;
  Sample quaternion[4], north, east, position_down, pressure_down;
  Baseline position_base, position_alt_base, pressure_base;
  gboolean have_position_time;
  guint32 position_time;
  gboolean have_receipt;
  gint64 last_receipt;
};

static guint16
read_u16 (const guint8 *data)
{
  return (guint16) data[0] | ((guint16) data[1] << 8);
}

static guint32
read_u32 (const guint8 *data)
{
  return (guint32) data[0] | ((guint32) data[1] << 8)
      | ((guint32) data[2] << 16) | ((guint32) data[3] << 24);
}

static guint64
read_u64 (const guint8 *data)
{
  return (guint64) read_u32 (data) | ((guint64) read_u32 (data + 4) << 32);
}

static gint32
read_i32 (const guint8 *data)
{
  guint32 bits = read_u32 (data);
  gint32 result;
  memcpy (&result, &bits, sizeof (result));
  return result;
}

static gint16
read_i16 (const guint8 *data)
{
  guint16 bits = read_u16 (data);
  gint16 result;
  memcpy (&result, &bits, sizeof (result));
  return result;
}

static double
read_float (const guint8 *data)
{
  guint32 bits = read_u32 (data);
  float result;
  memcpy (&result, &bits, sizeof (result));
  return result;
}

static void
set_sample (Sample *sample, double value, gint64 receipt)
{
  sample->value = value;
  sample->receipt = receipt;
  sample->valid = TRUE;
}

static gboolean
fresh (const MavSitlState *state, const Sample *sample, gint64 now)
{
  return sample->valid && now >= sample->receipt
      && (guint64) (now - sample->receipt) <= (guint64) state->config.max_age_ms * 1000;
}

static gboolean
source_matches (const Source *source, guint system, guint component, guint id,
    guint wanted_system, guint wanted_component, guint wanted_id)
{
  return system != 0 && component != 0
      && (!wanted_system || system == wanted_system)
      && (!wanted_component || component == wanted_component)
      && (wanted_id == 256 || id == wanted_id)
      && (!source->locked || (source->system == system
          && source->component == component && source->id == id));
}

static void
lock_source (Source *source, guint system, guint component, guint id)
{
  source->locked = TRUE;
  source->system = system;
  source->component = component;
  source->id = id;
}

static void
check_receipt_clock (MavSitlState *state, gint64 receipt)
{
  if (state->have_receipt && receipt < state->last_receipt)
    mav_sitl_state_reset (state);
}

static void
estimate_vertical (MavSitlState *state, Baseline *base, Sample *down,
    guint64 source_time, gint64 receipt, double altitude, gboolean source_clock)
{
  double dt, slope, alpha;
  gboolean elapsed_ok;

  if (base->valid && source_time == base->source_time && receipt >= base->receipt)
    return;
  elapsed_ok = base->valid && source_time > base->source_time
      && receipt > base->receipt
      && (guint64) (receipt - base->receipt) <= (guint64) state->config.max_age_ms * 1000;
  if (elapsed_ok && source_clock)
    elapsed_ok = source_time - base->source_time <= (guint64) state->config.max_age_ms * 1000;
  else if (elapsed_ok)
    elapsed_ok = source_time - base->source_time <= state->config.max_age_ms;
  if (elapsed_ok) {
    dt = source_clock ? (source_time - base->source_time) / 1000000.0
        : (receipt - base->receipt) / 1000000.0;
    slope = (base->first - altitude) / dt;
    if (isfinite (slope) && fabs (slope) <= state->config.max_climb_mps) {
      alpha = dt / (state->config.vertical_tau_s + dt);
      if (fresh (state, down, receipt))
        slope = down->value + alpha * (slope - down->value);
      set_sample (down, slope, receipt);
    } else {
      down->valid = FALSE;
    }
  } else {
    down->valid = FALSE;
  }
  base->valid = TRUE;
  base->source_time = source_time;
  base->receipt = receipt;
  base->first = altitude;
}

static void
estimate_horizontal (MavSitlState *state, guint64 source_time, gint64 receipt,
    double latitude, double longitude)
{
  Baseline *base = &state->position_base;
  double dt, north, east, alpha, lon_delta;

  if (base->valid && source_time == base->source_time && receipt >= base->receipt)
    return;
  if (base->valid && source_time > base->source_time && receipt > base->receipt
      && (guint64) (receipt - base->receipt) <= (guint64) state->config.max_age_ms * 1000
      && source_time - base->source_time <= state->config.max_age_ms) {
    dt = (receipt - base->receipt) / 1000000.0;
    lon_delta = remainder (longitude - base->second, 360.0);
    north = EARTH_RADIUS_M * (latitude - base->first) * G_PI / 180.0 / dt;
    east = EARTH_RADIUS_M * lon_delta * G_PI / 180.0
        * cos ((latitude + base->first) * G_PI / 360.0) / dt;
    if (isfinite (north) && isfinite (east) && hypot (north, east) <= MAX_HORIZONTAL_MPS) {
      alpha = dt / (state->config.vertical_tau_s + dt);
      if (fresh (state, &state->north, receipt) && fresh (state, &state->east, receipt)) {
        north = state->north.value + alpha * (north - state->north.value);
        east = state->east.value + alpha * (east - state->east.value);
      }
      set_sample (&state->north, north, receipt);
      set_sample (&state->east, east, receipt);
    } else {
      state->north.valid = state->east.valid = FALSE;
    }
  } else {
    state->north.valid = state->east.valid = FALSE;
  }
  base->valid = TRUE;
  base->source_time = source_time;
  base->receipt = receipt;
  base->first = latitude;
  base->second = longitude;
}

MavSitlState *
mav_sitl_state_new (const MavSitlConfig *config)
{
  MavSitlState *state;
  if (!config || config->imu_system > 255 || config->imu_component > 255
      || config->imu_id > 256 || config->position_system > 255
      || config->position_component > 255 || config->attitude_system > 255
      || config->attitude_component > 255 || !isfinite (config->vertical_tau_s)
      || config->vertical_tau_s < 0 || !isfinite (config->max_climb_mps)
      || config->max_climb_mps < 0)
    return NULL;
  state = g_new0 (MavSitlState, 1);
  state->config = *config;
  if (!state->config.max_age_ms) state->config.max_age_ms = 1000;
  if (!state->config.vertical_tau_s) state->config.vertical_tau_s = 1.0;
  if (!state->config.max_climb_mps) state->config.max_climb_mps = 10.0;
  return state;
}

void
mav_sitl_state_reset (MavSitlState *state)
{
  MavSitlConfig config;
  g_return_if_fail (state != NULL);
  config = state->config;
  memset (state, 0, sizeof (*state));
  state->config = config;
}

void
mav_sitl_state_free (MavSitlState *state)
{
  g_free (state);
}

gboolean
mav_sitl_state_push (MavSitlState *state, GstBuffer *buffer, gint64 monotonic_us)
{
  GstMapInfo map;
  guint header, length, message, system, component, id = 0, index;
  guint8 payload[255] = { 0 }, extra;
  guint16 crc, flags;
  guint64 source_time;
  Source *source;
  gboolean accepted = FALSE;

  g_return_val_if_fail (state != NULL && buffer != NULL, FALSE);
  if (GST_BUFFER_FLAG_IS_SET (buffer, GST_BUFFER_FLAG_DISCONT))
    mav_sitl_state_reset (state);
  if (monotonic_us < 0 || !gst_buffer_map (buffer, &map, GST_MAP_READ))
    return FALSE;
  if (map.size < 8) goto done;
  length = map.data[1];
  if (map.data[0] == 0xfe) {
    header = 6;
    if (map.size != header + length + 2) goto done;
    system = map.data[3]; component = map.data[4]; message = map.data[5];
  } else if (map.data[0] == 0xfd) {
    header = 10;
    if (map.size < 12 || (map.data[2] & ~1) != 0
        || map.size != header + length + 2 + ((map.data[2] & 1) ? 13 : 0)) goto done;
    system = map.data[5]; component = map.data[6];
    message = map.data[7] | ((guint) map.data[8] << 8) | ((guint) map.data[9] << 16);
  } else goto done;
  if ((message != 105 && message != 33 && message != 31)
      || !gst_mav_frame_parser_lookup_crc_extra (message, &extra)) goto done;
      if ((message == 105 && length < 61) || (message == 33 && length < 12)
        || (message == 31 && length < 8)) goto done;
  crc = gst_mav_frame_parser_crc_calculate (map.data + 1, header - 1 + length);
  crc = gst_mav_frame_parser_crc_accumulate (crc, extra);
  if (crc != read_u16 (map.data + header + length)) goto done;
  memcpy (payload, map.data + header, length);

  if (message == 105) {
    source = &state->imu_source;
    id = payload[62];
    if (!source_matches (source, system, component, id, state->config.imu_system,
            state->config.imu_component, state->config.imu_id)) goto done;
        check_receipt_clock (state, monotonic_us);
    flags = read_u16 (payload + 60);
    source_time = read_u64 (payload);
    for (index = 0; index < 6; index++) {
      double value = read_float (payload + 8 + 4 * index);
      if ((flags & (1u << index)) && isfinite (value) && fabs (value) <= MAX_SENSOR_VALUE) {
        set_sample (index < 3 ? &state->accel[index] : &state->gyro[index - 3], value, monotonic_us);
        accepted = TRUE;
      }
    }
    if (state->config.trust_pressure_altitude && (flags & (1u << 11))) {
      double altitude = read_float (payload + 52);
      if (isfinite (altitude) && fabs (altitude) <= MAX_SENSOR_VALUE) {
        set_sample (&state->pressure_alt, altitude, monotonic_us);
        if (state->config.trust_pressure_timestamp)
          estimate_vertical (state, &state->pressure_base, &state->pressure_down,
              source_time, monotonic_us, altitude, TRUE);
        accepted = TRUE;
      }
    }
  } else if (message == 33) {
    double latitude = read_i32 (payload + 4) / 1e7;
    double longitude = read_i32 (payload + 8) / 1e7;
    double altitude = read_i32 (payload + 12) / 1000.0;
    source = &state->position_source;
    if (!source_matches (source, system, component, 0, state->config.position_system,
            state->config.position_component, 0) || fabs (latitude) > 90 || fabs (longitude) > 180) goto done;
        check_receipt_clock (state, monotonic_us);
    source_time = read_u32 (payload);
    if (state->have_position_time && source_time == state->position_time) {
      accepted = TRUE;
      goto done;
    }
    if (state->have_position_time && source_time < state->position_time &&
        state->position_time - source_time < G_MAXUINT32 / 2) {
      state->position_base.valid = FALSE;
      state->position_alt_base.valid = FALSE;
      state->north.valid = state->east.valid = state->position_down.valid = FALSE;
    }
    state->have_position_time = TRUE;
    state->position_time = source_time;
    set_sample (&state->latitude, latitude, monotonic_us);
    set_sample (&state->longitude, longitude, monotonic_us);
    if (state->config.trust_position_alt && fabs (altitude) <= MAX_SENSOR_VALUE) {
      set_sample (&state->position_alt, altitude, monotonic_us);
      estimate_vertical (state, &state->position_alt_base, &state->position_down,
          source_time, monotonic_us, altitude, FALSE);
    }
    if (state->config.trust_horizontal_velocity) {
      set_sample (&state->north, read_i16 (payload + 20) / 100.0, monotonic_us);
      set_sample (&state->east, read_i16 (payload + 22) / 100.0, monotonic_us);
    } else {
      estimate_horizontal (state, source_time, monotonic_us, latitude, longitude);
    }
    accepted = TRUE;
  } else {
    double quaternion[4], norm = 0;
    source = &state->attitude_source;
    if (!source_matches (source, system, component, 0, state->config.attitude_system,
            state->config.attitude_component, 0)) goto done;
    for (index = 0; index < 4; index++) {
      quaternion[index] = read_float (payload + 4 + 4 * index);
      if (!isfinite (quaternion[index])) goto done;
      norm = hypot (norm, quaternion[index]);
    }
    if (norm < 1e-12 || !isfinite (norm)) goto done;
    check_receipt_clock (state, monotonic_us);
    for (index = 0; index < 4; index++)
      set_sample (&state->quaternion[index], quaternion[index] / norm, monotonic_us);
    accepted = TRUE;
  }
  if (accepted) {
    lock_source (source, system, component, id);
    state->have_receipt = TRUE;
    state->last_receipt = monotonic_us;
  }
done:
  gst_buffer_unmap (buffer, &map);
  return accepted;
}

static void
append_number (GString *json, double value)
{
  gchar text[G_ASCII_DTOSTR_BUF_SIZE];
  g_ascii_formatd (text, sizeof (text), "%.17g", value);
  g_string_append (json, text);
}

static void
append_array (GString *json, const double *values, guint count)
{
  guint index;
  g_string_append_c (json, '[');
  for (index = 0; index < count; index++) {
    if (index) g_string_append_c (json, ',');
    append_number (json, values[index]);
  }
  g_string_append_c (json, ']');
}

gboolean
mav_sitl_state_json (MavSitlState *state, gint64 now_us, GString *json,
    gboolean *degraded)
{
  const Sample *altitude, *down;
  double accel[3], gyro[3], quaternion[4], velocity[3];
  gboolean fallback = FALSE;
  guint index;

  g_return_val_if_fail (state != NULL && json != NULL, FALSE);
  if (degraded) *degraded = FALSE;
  if (now_us < 0 || !fresh (state, &state->latitude, now_us)
      || !fresh (state, &state->longitude, now_us)) return FALSE;
  for (index = 0; index < 3; index++) {
    if (!fresh (state, &state->accel[index], now_us) || !fresh (state, &state->gyro[index], now_us)) return FALSE;
    accel[index] = state->accel[index].value;
    gyro[index] = state->gyro[index].value;
  }
  for (index = 0; index < 4; index++) {
    if (!fresh (state, &state->quaternion[index], now_us)) return FALSE;
    quaternion[index] = state->quaternion[index].value;
  }
  if (state->config.trust_position_alt && fresh (state, &state->position_alt, now_us)) {
    altitude = &state->position_alt; down = &state->position_down;
  } else {
    altitude = &state->pressure_alt; down = &state->pressure_down;
  }
  if (!fresh (state, altitude, now_us)) return FALSE;
  if (fresh (state, &state->north, now_us) && fresh (state, &state->east, now_us)) {
    velocity[0] = state->north.value; velocity[1] = state->east.value;
  } else if (state->config.stationary_fallback) {
    velocity[0] = velocity[1] = 0; fallback = TRUE;
  } else return FALSE;
  if (fresh (state, down, now_us)) velocity[2] = down->value;
  else if (state->config.stationary_fallback) { velocity[2] = 0; fallback = TRUE; }
  else return FALSE;
  g_string_append (json, "{\"timestamp\":"); append_number (json, now_us / 1000000.0);
  g_string_append (json, ",\"latitude\":"); append_number (json, state->latitude.value);
  g_string_append (json, ",\"longitude\":"); append_number (json, state->longitude.value);
  g_string_append (json, ",\"altitude\":"); append_number (json, altitude->value);
  g_string_append (json, ",\"imu\":{\"gyro\":"); append_array (json, gyro, 3);
  g_string_append (json, ",\"accel_body\":"); append_array (json, accel, 3);
  g_string_append (json, "},\"quaternion\":"); append_array (json, quaternion, 4);
  g_string_append (json, ",\"velocity\":"); append_array (json, velocity, 3);
  g_string_append (json, ",\"no_lockstep\":true}");
  if (degraded) *degraded = fallback;
  return TRUE;
}