#pragma once

#include <gst/gst.h>

G_BEGIN_DECLS

typedef struct _MavSitlState MavSitlState;

typedef struct config {
  guint imu_system, imu_component, imu_id;
  guint position_system, position_component;
  guint attitude_system, attitude_component;
  guint max_age_ms;
  double vertical_tau_s;
  double max_climb_mps;
  gboolean trust_position_alt, trust_horizontal_velocity;
  gboolean trust_pressure_altitude, trust_pressure_timestamp, stationary_fallback;
} MavSitlConfig;

/*
 * Source system/component 0 selects the first accepted source per message;
 * imu_id 256 selects the first IMU id. Other IDs are explicit. A zero
 * max_age_ms, vertical_tau_s, or max_climb_mps selects 1000 ms, 1 s, or
 * 10 m/s respectively. Invalid configuration returns NULL.
 *
 * All calls must be serialized by the caller. Times supplied by the caller
 * are nonnegative monotonic microseconds in the same clock domain. Reset
 * clears samples, estimators and source locks but retains configuration. A
 * matched frame with a regressing receipt clock also resets the state.
 * Push accepts one complete CRC-checked MAVLink frame and does not take
 * ownership. A DISCONT buffer resets state before processing the frame.
 * Signatures are structurally checked but not authenticated.
 *
 * HIGHRES_IMU pressure_alt is used as altitude only when explicitly trusted
 * and position altitude is not trusted and fresh. Its origin cannot be
 * determined from MAVLink: it may be a weather fallback rather than true AMSL.
 * trust_pressure_timestamp asserts that
 * HIGHRES_IMU time_usec timestamps each pressure update, not merely the IMU
 * packet; only then can its differences produce vertical velocity. Position
 * estimates use local receipt time, with source timestamps for deduplication.
 * GLOBAL_POSITION_INT vz is never used. Differencing ignores duplicate source
 * timestamps and rebaselines on regressions or gaps exceeding max_age_ms.
 * Slopes above max_climb_mps are invalidated and rebaselined; horizontal
 * estimates over 100 m/s are handled similarly. Both estimated velocity
 * directions use vertical_tau_s as the first-order smoothing time constant.
 *
 * json appends one compact object on success, leaves it unchanged on failure,
 * and reports whether stationary zero-velocity fallback was used. Output uses
 * geographic degrees/metres, body FRD, NED velocity, w/x/y/z quaternion,
 * and now_us/1e6 as timestamp. All required fields must be fresh. This object
 * has no newline framing; the transport must add it where required.
 */
MavSitlState *mav_sitl_state_new (const MavSitlConfig *config);
void mav_sitl_state_reset (MavSitlState *state);
void mav_sitl_state_free (MavSitlState *state);
gboolean mav_sitl_state_push (MavSitlState *state, GstBuffer *buffer,
    gint64 monotonic_us);
gboolean mav_sitl_state_json (MavSitlState *state, gint64 now_us,
    GString *json, gboolean *degraded);

G_END_DECLS