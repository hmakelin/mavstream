#include <float.h>
#include <gio/gio.h>
#include <gst/app/gstappsink.h>
#include <gst/gst.h>
#include <math.h>
#include <string.h>

#include "gstmavframeparser.h"

#define SERVICE "org.freedesktop.GeoClue2"
#define MANAGER SERVICE ".Manager"
#define CLIENT SERVICE ".Client"
#define LOCATION SERVICE ".Location"
#define MANAGER_PATH "/org/freedesktop/GeoClue2/Manager"
#define CLIENT_PATH "/org/freedesktop/GeoClue2/Client/1"
#define LOCATION_PATH "/org/freedesktop/GeoClue2/Location/1"
#define LOCATION_COUNT 11
#define SAMPLE_TIMEOUT (3 * GST_SECOND)

static const gchar introspection_xml[] =
    "<node>"
    "<interface name='" MANAGER "'>"
    "<method name='GetClient'><arg type='o' direction='out'/></method>"
    "</interface>"
    "<interface name='" CLIENT "'>"
    "<method name='Start'/><method name='Stop'/>"
    "<property name='DesktopId' type='s' access='readwrite'/>"
    "<property name='RequestedAccuracyLevel' type='u' access='readwrite'/>"
    "<property name='DistanceThreshold' type='u' access='readwrite'/>"
    "<property name='TimeThreshold' type='u' access='readwrite'/>"
    "<signal name='LocationUpdated'><arg type='o'/><arg type='o'/></signal>"
    "</interface>"
    "<interface name='" LOCATION "'>"
    "<property name='Latitude' type='d' access='read'/>"
    "<property name='Longitude' type='d' access='read'/>"
    "<property name='Altitude' type='d' access='read'/>"
    "<property name='Speed' type='d' access='read'/>"
    "<property name='Heading' type='d' access='read'/>"
    "<property name='Timestamp' type='(tt)' access='read'/>"
    "</interface></node>";

typedef struct {
  gdouble latitude, longitude, altitude, speed, heading;
  guint64 seconds, microseconds;
} Position;

typedef struct {
  GTestDBus *bus;
  GDBusConnection *connection;
  GDBusNodeInfo *info;
  GMainContext *context;
  GMainLoop *loop;
  GThread *thread;
  guint registrations[2 + LOCATION_COUNT];
  GMutex mutex;
  GCond condition;
  Position positions[LOCATION_COUNT];
  gchar *desktop_id;
  guint accuracy, distance, interval, property_mask;
  guint clients, starts, stops, location_reads;
  gboolean hold_client;
  GDBusMethodInvocation *pending_client;
} Mock;

static Mock mock;

static void
emit_location_path (const gchar *location_path)
{
  GError *error = NULL;
  g_assert_true (g_dbus_connection_emit_signal (mock.connection, NULL, CLIENT_PATH,
          CLIENT, "LocationUpdated", g_variant_new ("(oo)", "/", location_path), &error));
  g_assert_no_error (error);
}

static void
emit_location (void)
{
  emit_location_path (LOCATION_PATH);
}

static void
method_call (GDBusConnection *connection, const gchar *sender, const gchar *path,
    const gchar *interface, const gchar *method, GVariant *parameters,
    GDBusMethodInvocation *invocation, gpointer user_data)
{
  Mock *service = user_data;
  (void) connection; (void) sender; (void) path; (void) parameters;
  if (g_str_equal (interface, MANAGER)) {
    g_assert_cmpstr (method, ==, "GetClient");
    g_mutex_lock (&service->mutex);
    service->clients++;
    if (service->hold_client) {
      g_assert_null (service->pending_client);
      service->pending_client = invocation;
      g_cond_signal (&service->condition);
      g_mutex_unlock (&service->mutex);
      return;
    }
    g_mutex_unlock (&service->mutex);
    g_dbus_method_invocation_return_value (invocation, g_variant_new ("(o)", CLIENT_PATH));
  } else {
    g_assert_cmpstr (interface, ==, CLIENT);
    g_mutex_lock (&service->mutex);
    if (g_str_equal (method, "Start")) {
      g_assert_cmpuint (service->property_mask, ==, 15);
      service->starts++;
      g_mutex_unlock (&service->mutex);
      emit_location ();
    } else {
      g_assert_cmpstr (method, ==, "Stop");
      service->stops++;
      g_mutex_unlock (&service->mutex);
    }
    g_dbus_method_invocation_return_value (invocation, NULL);
  }
}

static GVariant *
get_property (GDBusConnection *connection, const gchar *sender, const gchar *path,
    const gchar *interface, const gchar *name, GError **error, gpointer user_data)
{
  Mock *service = user_data;
  GVariant *value = NULL;
  Position position;
  guint64 index;
  (void) connection; (void) sender; (void) error;
  g_assert_cmpstr (interface, ==, LOCATION);
  g_assert_true (g_str_has_prefix (path, "/org/freedesktop/GeoClue2/Location/"));
  index = g_ascii_strtoull (strrchr (path, '/') + 1, NULL, 10);
  g_assert_cmpuint (index, >=, 1);
  g_assert_cmpuint (index, <=, LOCATION_COUNT);
  g_mutex_lock (&service->mutex);
  position = service->positions[index - 1];
  if (g_str_equal (name, "Latitude")) {
    service->location_reads++;
    g_cond_signal (&service->condition);
  }
  g_mutex_unlock (&service->mutex);
  if (g_str_equal (name, "Latitude")) value = g_variant_new_double (position.latitude);
  else if (g_str_equal (name, "Longitude")) value = g_variant_new_double (position.longitude);
  else if (g_str_equal (name, "Altitude")) value = g_variant_new_double (position.altitude);
  else if (g_str_equal (name, "Speed")) value = g_variant_new_double (position.speed);
  else if (g_str_equal (name, "Heading")) value = g_variant_new_double (position.heading);
  else if (g_str_equal (name, "Timestamp")) value = g_variant_new ("(tt)", position.seconds, position.microseconds);
  else g_assert_not_reached ();
  return value;
}

static gboolean
set_property (GDBusConnection *connection, const gchar *sender, const gchar *path,
    const gchar *interface, const gchar *name, GVariant *value, GError **error,
    gpointer user_data)
{
  Mock *service = user_data;
  (void) connection; (void) sender; (void) path; (void) error;
  g_assert_cmpstr (interface, ==, CLIENT);
  g_mutex_lock (&service->mutex);
  if (g_str_equal (name, "DesktopId")) {
    g_free (service->desktop_id);
    service->desktop_id = g_variant_dup_string (value, NULL);
    service->property_mask |= 1;
  } else if (g_str_equal (name, "RequestedAccuracyLevel")) {
    service->accuracy = g_variant_get_uint32 (value);
    service->property_mask |= 2;
  } else if (g_str_equal (name, "DistanceThreshold")) {
    service->distance = g_variant_get_uint32 (value);
    service->property_mask |= 4;
  } else if (g_str_equal (name, "TimeThreshold")) {
    service->interval = g_variant_get_uint32 (value);
    service->property_mask |= 8;
  } else g_assert_not_reached ();
  g_mutex_unlock (&service->mutex);
  return TRUE;
}

static const GDBusInterfaceVTable vtable = {
  .method_call = method_call, .get_property = get_property, .set_property = set_property
};

static gpointer
service_thread (gpointer data)
{
  g_main_loop_run (data);
  return NULL;
}

static void
mock_start (void)
{
  GError *error = NULL;
  GVariant *reply;
  guint index, result;

  g_mutex_init (&mock.mutex);
  g_cond_init (&mock.condition);
  mock.context = g_main_context_new ();
  mock.loop = g_main_loop_new (mock.context, FALSE);
  mock.info = g_dbus_node_info_new_for_xml (introspection_xml, &error);
  g_assert_no_error (error);
  mock.connection = g_dbus_connection_new_for_address_sync (
      g_test_dbus_get_bus_address (mock.bus),
      G_DBUS_CONNECTION_FLAGS_AUTHENTICATION_CLIENT |
      G_DBUS_CONNECTION_FLAGS_MESSAGE_BUS_CONNECTION, NULL, NULL, &error);
  g_assert_no_error (error);
  g_assert_nonnull (mock.connection);
  g_main_context_push_thread_default (mock.context);
  for (index = 0; index < G_N_ELEMENTS (mock.registrations); index++) {
    gchar *path = index == 0 ? g_strdup (MANAGER_PATH) : index == 1 ?
        g_strdup (CLIENT_PATH) : g_strdup_printf (
            "/org/freedesktop/GeoClue2/Location/%u", index - 1);
    mock.registrations[index] = g_dbus_connection_register_object (mock.connection,
        path, mock.info->interfaces[MIN (index, 2)], &vtable, &mock, NULL, &error);
    g_free (path);
    g_assert_no_error (error);
    g_assert_cmpuint (mock.registrations[index], !=, 0);
  }
  g_main_context_pop_thread_default (mock.context);
  reply = g_dbus_connection_call_sync (mock.connection, "org.freedesktop.DBus",
      "/org/freedesktop/DBus", "org.freedesktop.DBus", "RequestName",
      g_variant_new ("(su)", SERVICE, 0u), G_VARIANT_TYPE ("(u)"),
      G_DBUS_CALL_FLAGS_NONE, 2000, NULL, &error);
  g_assert_no_error (error);
  g_assert_nonnull (reply);
  g_variant_get (reply, "(u)", &result);
  g_assert_cmpuint (result, ==, 1);
  g_variant_unref (reply);
  mock.thread = g_thread_new ("geoclue-mock", service_thread, mock.loop);
}

static void
mock_stop (void)
{
  guint index;
  g_main_loop_quit (mock.loop);
  g_thread_join (mock.thread);
  for (index = 0; index < G_N_ELEMENTS (mock.registrations); index++)
    g_dbus_connection_unregister_object (mock.connection, mock.registrations[index]);
  g_dbus_connection_close_sync (mock.connection, NULL, NULL);
  g_object_unref (mock.connection);
  g_dbus_node_info_unref (mock.info);
  g_main_loop_unref (mock.loop);
  g_main_context_unref (mock.context);
  g_free (mock.desktop_id);
  g_cond_clear (&mock.condition);
  g_mutex_clear (&mock.mutex);
}

static void
reset_mock (Position position)
{
  guint index;
  g_mutex_lock (&mock.mutex);
  for (index = 0; index < LOCATION_COUNT; index++)
    mock.positions[index] = position;
  g_clear_pointer (&mock.desktop_id, g_free);
  mock.accuracy = mock.distance = mock.interval = mock.property_mask = 0;
  mock.clients = mock.starts = mock.stops = mock.location_reads = 0;
  mock.hold_client = FALSE;
  g_assert_null (mock.pending_client);
  g_mutex_unlock (&mock.mutex);
}

static GstElement *
make_pipeline (gboolean configured, guint timeout)
{
  GstElement *pipeline = gst_pipeline_new (NULL);
  GstElement *source = gst_element_factory_make ("geocluesrc", NULL);
  GstElement *sink = gst_element_factory_make ("appsink", "sink");
  g_assert_nonnull (pipeline);
  g_assert_nonnull (source);
  g_assert_nonnull (sink);
  g_object_set (source, "dbus-timeout-ms", timeout, "system-id", 42u,
      "component-id", 77u, NULL);
  if (configured)
    g_object_set (source, "desktop-id", "test.application", "accuracy-level", 4u,
        "distance-threshold-m", 12u, "time-threshold-s", 34u, NULL);
  g_object_set (sink, "sync", FALSE, "async", FALSE, NULL);
  gst_bin_add_many (GST_BIN (pipeline), source, sink, NULL);
  g_assert_true (gst_element_link (source, sink));
  g_assert_cmpint (gst_element_set_state (pipeline, GST_STATE_PLAYING), !=,
      GST_STATE_CHANGE_FAILURE);
  return pipeline;
}

static GstBuffer *
pull_frame (GstElement *pipeline, guint8 sequence)
{
  GstElement *sink = gst_bin_get_by_name (GST_BIN (pipeline), "sink");
  GstSample *sample = gst_app_sink_try_pull_sample (GST_APP_SINK (sink), SAMPLE_TIMEOUT);
  GstMavFrameParser *parser = gst_mav_frame_parser_new ();
  GstBuffer *buffer = NULL;
  GstMapInfo map;
  guint32 msgid = 0;
  guint8 version = 0;
  guint dropped = 0;
  gchar *reason = NULL;
  g_assert_nonnull (sample);
  g_assert_true (gst_structure_has_name (gst_caps_get_structure (
              gst_sample_get_caps (sample), 0), "application/x-mavlink"));
  gst_mav_frame_parser_push_buffer (parser, gst_buffer_ref (gst_sample_get_buffer (sample)));
  g_assert_cmpint (gst_mav_frame_parser_next (parser, &buffer, &msgid, &version,
          &dropped, &reason), ==, GST_MAV_FRAME_PARSER_HAVE_FRAME);
  g_assert_null (reason);
  g_assert_cmpuint (dropped, ==, 0);
  g_assert_cmpuint (msgid, ==, 33);
  g_assert_cmpuint (version, ==, 2);
  g_assert_true (gst_buffer_map (buffer, &map, GST_MAP_READ));
  g_assert_cmpuint (map.size, ==, 40);
  g_assert_cmpuint (map.data[1], ==, 28);
  g_assert_cmpuint (map.data[4], ==, sequence);
  g_assert_cmpuint (map.data[5], ==, 42);
  g_assert_cmpuint (map.data[6], ==, 77);
  gst_buffer_unmap (buffer, &map);
  gst_mav_frame_parser_free (parser);
  gst_sample_unref (sample);
  gst_object_unref (sink);
  return buffer;
}

static void
test_initial_frame (void)
{
  Position position = { 12.3456789, -98.7654321, 123.456, 2.5, 90.0, 100, 42 };
  GstElement *pipeline;
  GstBuffer *buffer;
  GstMapInfo map;
  reset_mock (position);
  pipeline = make_pipeline (FALSE, 500);
  buffer = pull_frame (pipeline, 0);
  g_assert_true (gst_buffer_map (buffer, &map, GST_MAP_READ));
  g_assert_cmpint ((gint32) GST_READ_UINT32_LE (map.data + 14), ==, 123456789);
  g_assert_cmpint ((gint32) GST_READ_UINT32_LE (map.data + 18), ==, -987654321);
  g_assert_cmpint ((gint32) GST_READ_UINT32_LE (map.data + 22), ==, 123456);
  g_assert_cmpuint (GST_READ_UINT32_LE (map.data + 26), ==, 0);
  g_assert_cmpint ((gint16) GST_READ_UINT16_LE (map.data + 30), ==, 0);
  g_assert_cmpint ((gint16) GST_READ_UINT16_LE (map.data + 32), ==, 250);
  g_assert_cmpuint (GST_READ_UINT16_LE (map.data + 34), ==, 0);
  g_assert_cmpuint (GST_READ_UINT16_LE (map.data + 36), ==, 65535);
  gst_buffer_unmap (buffer, &map);
  gst_buffer_unref (buffer);
  g_assert_cmpint (gst_element_set_state (pipeline, GST_STATE_NULL), !=,
      GST_STATE_CHANGE_FAILURE);
  gst_object_unref (pipeline);
  g_mutex_lock (&mock.mutex);
  g_assert_cmpstr (mock.desktop_id, ==, "mavstream-desktop");
  g_assert_cmpuint (mock.accuracy, ==, 8);
  g_assert_cmpuint (mock.distance, ==, 0);
  g_assert_cmpuint (mock.interval, ==, 0);
  g_assert_cmpuint (mock.clients, ==, 1);
  g_assert_cmpuint (mock.starts, ==, 1);
  g_assert_cmpuint (mock.stops, ==, 1);
  g_mutex_unlock (&mock.mutex);
}

static void
test_burst_and_restart (void)
{
  Position position = { -45.1234567, 170.7654321, -25.5, 3.0, 225.0, 55, 10 };
  GstElement *pipeline;
  GstBuffer *buffer;
  GstMapInfo map;
  guint index;

  reset_mock (position);
  pipeline = make_pipeline (TRUE, 500);
  buffer = pull_frame (pipeline, 0);
  gst_buffer_unref (buffer);
  for (index = 0; index < 10; index++)
    emit_location ();
  for (index = 0; index < 10; index++) {
    buffer = pull_frame (pipeline, index + 1);
    g_assert_true (gst_buffer_map (buffer, &map, GST_MAP_READ));
    g_assert_cmpint ((gint32) GST_READ_UINT32_LE (map.data + 14), ==, -451234567);
    g_assert_cmpint ((gint32) GST_READ_UINT32_LE (map.data + 18), ==, 1707654321);
    g_assert_cmpint ((gint32) GST_READ_UINT32_LE (map.data + 22), ==, -25500);
    g_assert_cmpint ((gint16) GST_READ_UINT16_LE (map.data + 30), ==, -212);
    g_assert_cmpint ((gint16) GST_READ_UINT16_LE (map.data + 32), ==, -212);
    gst_buffer_unmap (buffer, &map);
    gst_buffer_unref (buffer);
  }
  g_mutex_lock (&mock.mutex);
  for (index = 1; index < LOCATION_COUNT; index++) {
    mock.positions[index].latitude = index;
    mock.positions[index].longitude = -((gdouble) index);
  }
  g_mutex_unlock (&mock.mutex);
  for (index = 1; index < LOCATION_COUNT; index++) {
    gchar *path = g_strdup_printf ("/org/freedesktop/GeoClue2/Location/%u", index + 1);
    emit_location_path (path);
    g_free (path);
  }
  for (index = 1; index < LOCATION_COUNT; index++) {
    buffer = pull_frame (pipeline, index + 10);
    g_assert_true (gst_buffer_map (buffer, &map, GST_MAP_READ));
    g_assert_cmpint ((gint32) GST_READ_UINT32_LE (map.data + 14), ==, index * 10000000);
    g_assert_cmpint ((gint32) GST_READ_UINT32_LE (map.data + 18), ==, -((gint32) index * 10000000));
    gst_buffer_unmap (buffer, &map);
    gst_buffer_unref (buffer);
  }
  g_assert_cmpint (gst_element_set_state (pipeline, GST_STATE_NULL), !=,
      GST_STATE_CHANGE_FAILURE);
  g_assert_cmpint (gst_element_set_state (pipeline, GST_STATE_PLAYING), !=,
      GST_STATE_CHANGE_FAILURE);
  buffer = pull_frame (pipeline, 0);
  gst_buffer_unref (buffer);
  g_assert_cmpint (gst_element_set_state (pipeline, GST_STATE_NULL), !=,
      GST_STATE_CHANGE_FAILURE);
  gst_object_unref (pipeline);
  g_mutex_lock (&mock.mutex);
  g_assert_cmpstr (mock.desktop_id, ==, "test.application");
  g_assert_cmpuint (mock.accuracy, ==, 4);
  g_assert_cmpuint (mock.distance, ==, 12);
  g_assert_cmpuint (mock.interval, ==, 34);
  g_assert_cmpuint (mock.clients, ==, 2);
  g_assert_cmpuint (mock.starts, ==, 2);
  g_assert_cmpuint (mock.stops, ==, 2);
  g_mutex_unlock (&mock.mutex);
}

static void
test_invalid_and_unknown (void)
{
  Position position = { 91, 20, -DBL_MAX, -1, -1, 100, 0 };
  GstElement *pipeline, *sink;
  GstSample *sample;
  GstBuffer *buffer;
  GstMapInfo map;
  gint64 deadline;

  reset_mock (position);
  pipeline = make_pipeline (FALSE, 500);
  sink = gst_bin_get_by_name (GST_BIN (pipeline), "sink");
  deadline = g_get_monotonic_time () + 3 * G_TIME_SPAN_SECOND;
  g_mutex_lock (&mock.mutex);
  while (mock.location_reads == 0 && g_cond_wait_until (&mock.condition, &mock.mutex, deadline))
    ;
  g_assert_cmpuint (mock.location_reads, >=, 1);
  g_mutex_unlock (&mock.mutex);
  sample = gst_app_sink_try_pull_sample (GST_APP_SINK (sink), 300 * GST_MSECOND);
  g_assert_null (sample);
  g_mutex_lock (&mock.mutex);
  g_assert_cmpuint (mock.starts, ==, 1);
  mock.positions[0].latitude = -1.25;
  g_mutex_unlock (&mock.mutex);
  emit_location ();
  buffer = pull_frame (pipeline, 0);
  g_assert_true (gst_buffer_map (buffer, &map, GST_MAP_READ));
  g_assert_cmpint ((gint32) GST_READ_UINT32_LE (map.data + 14), ==, -12500000);
  g_assert_cmpint ((gint32) GST_READ_UINT32_LE (map.data + 18), ==, 200000000);
  g_assert_cmpuint (GST_READ_UINT32_LE (map.data + 22), ==, 0);
  g_assert_cmpuint (GST_READ_UINT32_LE (map.data + 26), ==, 0);
  g_assert_cmpuint (GST_READ_UINT16_LE (map.data + 30), ==, 0);
  g_assert_cmpuint (GST_READ_UINT16_LE (map.data + 32), ==, 0);
  g_assert_cmpuint (GST_READ_UINT16_LE (map.data + 34), ==, 0);
  g_assert_cmpuint (GST_READ_UINT16_LE (map.data + 36), ==, 65535);
  gst_buffer_unmap (buffer, &map);
  gst_buffer_unref (buffer);
  gst_object_unref (sink);
  g_assert_cmpint (gst_element_set_state (pipeline, GST_STATE_NULL), !=,
      GST_STATE_CHANGE_FAILURE);
  gst_object_unref (pipeline);
  g_mutex_lock (&mock.mutex);
  g_assert_cmpuint (mock.stops, ==, 1);
  g_mutex_unlock (&mock.mutex);
}

static void
test_coordinate_boundaries (void)
{
  Position position = { 0, 0, 0, 0, 0, 100, 0 };
  GstElement *pipeline;
  GstBuffer *buffer;
  GstMapInfo map;
  guint index;

  reset_mock (position);
  g_mutex_lock (&mock.mutex);
  mock.positions[1].longitude = 180.1;
  mock.positions[2].latitude = NAN;
  mock.positions[3].longitude = INFINITY;
  mock.positions[4].latitude = -90;
  mock.positions[4].longitude = 180;
  mock.positions[4].altitude = (gdouble) G_MAXINT32;
  mock.positions[4].speed = 4;
  mock.positions[4].heading = 360;
  g_mutex_unlock (&mock.mutex);
  pipeline = make_pipeline (FALSE, 500);
  buffer = pull_frame (pipeline, 0);
  gst_buffer_unref (buffer);
  for (index = 2; index <= 5; index++) {
    gchar *path = g_strdup_printf ("/org/freedesktop/GeoClue2/Location/%u", index);
    emit_location_path (path);
    g_free (path);
  }
  buffer = pull_frame (pipeline, 1);
  g_assert_true (gst_buffer_map (buffer, &map, GST_MAP_READ));
  g_assert_cmpint ((gint32) GST_READ_UINT32_LE (map.data + 14), ==, -900000000);
  g_assert_cmpint ((gint32) GST_READ_UINT32_LE (map.data + 18), ==, 1800000000);
  g_assert_cmpuint (GST_READ_UINT32_LE (map.data + 22), ==, 0);
  g_assert_cmpuint (GST_READ_UINT16_LE (map.data + 30), ==, 0);
  g_assert_cmpuint (GST_READ_UINT16_LE (map.data + 32), ==, 0);
  g_assert_cmpuint (GST_READ_UINT16_LE (map.data + 36), ==, 65535);
  gst_buffer_unmap (buffer, &map);
  gst_buffer_unref (buffer);
  g_assert_cmpint (gst_element_set_state (pipeline, GST_STATE_NULL), !=,
      GST_STATE_CHANGE_FAILURE);
  gst_object_unref (pipeline);
}

static void
test_cancel_pending_call (void)
{
  Position position = { 0 };
  GstElement *pipeline;
  GDBusMethodInvocation *pending;
  gint64 deadline, before;

  reset_mock (position);
  g_mutex_lock (&mock.mutex);
  mock.hold_client = TRUE;
  g_mutex_unlock (&mock.mutex);
  pipeline = make_pipeline (TRUE, 10000);
  deadline = g_get_monotonic_time () + 3 * G_TIME_SPAN_SECOND;
  g_mutex_lock (&mock.mutex);
  while (mock.pending_client == NULL && g_cond_wait_until (&mock.condition, &mock.mutex, deadline))
    ;
  g_assert_nonnull (mock.pending_client);
  g_mutex_unlock (&mock.mutex);
  before = g_get_monotonic_time ();
  g_assert_cmpint (gst_element_set_state (pipeline, GST_STATE_NULL), !=,
      GST_STATE_CHANGE_FAILURE);
  g_assert_cmpint (g_get_monotonic_time () - before, <, 2 * G_TIME_SPAN_SECOND);
  gst_object_unref (pipeline);
  g_mutex_lock (&mock.mutex);
  pending = mock.pending_client;
  mock.pending_client = NULL;
  g_assert_cmpuint (mock.clients, ==, 1);
  g_assert_cmpuint (mock.starts, ==, 0);
  g_assert_cmpuint (mock.stops, ==, 0);
  g_mutex_unlock (&mock.mutex);
  g_dbus_method_invocation_return_value (pending, g_variant_new ("(o)", CLIENT_PATH));
}

static void
test_service_restart (void)
{
  Position position = { 12, 34, 56, 1, 90, 100, 0 };
  GstElement *pipeline;
  GstBuffer *buffer;
  GVariant *reply;
  GError *error = NULL;
  guint result;

  reset_mock (position);
  pipeline = make_pipeline (FALSE, 500);
  buffer = pull_frame (pipeline, 0);
  gst_buffer_unref (buffer);
  reply = g_dbus_connection_call_sync (mock.connection, "org.freedesktop.DBus",
      "/org/freedesktop/DBus", "org.freedesktop.DBus", "ReleaseName",
      g_variant_new ("(s)", SERVICE), G_VARIANT_TYPE ("(u)"),
      G_DBUS_CALL_FLAGS_NONE, 2000, NULL, &error);
  g_assert_no_error (error);
  g_assert_nonnull (reply);
  g_variant_get (reply, "(u)", &result);
  g_assert_cmpuint (result, ==, 1);
  g_variant_unref (reply);
  reply = g_dbus_connection_call_sync (mock.connection, "org.freedesktop.DBus",
      "/org/freedesktop/DBus", "org.freedesktop.DBus", "RequestName",
      g_variant_new ("(su)", SERVICE, 0u), G_VARIANT_TYPE ("(u)"),
      G_DBUS_CALL_FLAGS_NONE, 2000, NULL, &error);
  g_assert_no_error (error);
  g_assert_nonnull (reply);
  g_variant_get (reply, "(u)", &result);
  g_assert_cmpuint (result, ==, 1);
  g_variant_unref (reply);
  buffer = pull_frame (pipeline, 1);
  gst_buffer_unref (buffer);
  g_assert_cmpint (gst_element_set_state (pipeline, GST_STATE_NULL), !=,
      GST_STATE_CHANGE_FAILURE);
  gst_object_unref (pipeline);
  g_mutex_lock (&mock.mutex);
  g_assert_cmpuint (mock.clients, ==, 2);
  g_assert_cmpuint (mock.starts, ==, 2);
  g_mutex_unlock (&mock.mutex);
}

static void
test_empty_desktop_id (void)
{
  GstElement *pipeline = gst_pipeline_new (NULL);
  GstElement *source = gst_element_factory_make ("geocluesrc", NULL);
  GstElement *sink = gst_element_factory_make ("appsink", NULL);
  GstBus *bus;
  GstMessage *message;
  Position position = { 0 };

  reset_mock (position);
  g_assert_nonnull (pipeline);
  g_assert_nonnull (source);
  g_assert_nonnull (sink);
  g_object_set (source, "desktop-id", "", NULL);
  g_object_set (sink, "sync", FALSE, "async", FALSE, NULL);
  gst_bin_add_many (GST_BIN (pipeline), source, sink, NULL);
  g_assert_true (gst_element_link (source, sink));
  bus = gst_element_get_bus (pipeline);
  g_assert_cmpint (gst_element_set_state (pipeline, GST_STATE_PLAYING), ==,
      GST_STATE_CHANGE_FAILURE);
  message = gst_bus_timed_pop_filtered (bus, GST_SECOND, GST_MESSAGE_ERROR);
  g_assert_nonnull (message);
  gst_message_unref (message);
  gst_object_unref (bus);
  gst_element_set_state (pipeline, GST_STATE_NULL);
  gst_object_unref (pipeline);
  g_mutex_lock (&mock.mutex);
  g_assert_cmpuint (mock.clients, ==, 0);
  g_mutex_unlock (&mock.mutex);
}

int
main (int argc, char **argv)
{
  GstPlugin *plugin;
  GError *error = NULL;
  int result;
  g_test_init (&argc, &argv, NULL);
  mock.bus = g_test_dbus_new (G_TEST_DBUS_NONE);
  g_test_dbus_up (mock.bus);
  g_setenv ("DBUS_SYSTEM_BUS_ADDRESS", g_test_dbus_get_bus_address (mock.bus), TRUE);
  gst_init (&argc, &argv);
  plugin = gst_plugin_load_file (MAVSTREAM_PLUGIN_FILE, &error);
  g_assert_no_error (error);
  g_assert_nonnull (plugin);
  mock_start ();
  g_test_add_func ("/geocluesrc/initial-frame", test_initial_frame);
  g_test_add_func ("/geocluesrc/burst-and-restart", test_burst_and_restart);
  g_test_add_func ("/geocluesrc/invalid-and-unknown", test_invalid_and_unknown);
  g_test_add_func ("/geocluesrc/coordinate-boundaries", test_coordinate_boundaries);
  g_test_add_func ("/geocluesrc/service-restart", test_service_restart);
  g_test_add_func ("/geocluesrc/cancel-pending-call", test_cancel_pending_call);
  g_test_add_func ("/geocluesrc/empty-desktop-id", test_empty_desktop_id);
  result = g_test_run ();
  mock_stop ();
  gst_object_unref (plugin);
  g_test_dbus_down (mock.bus);
  g_object_unref (mock.bus);
  return result;
}