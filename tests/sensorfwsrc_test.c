#include <gio/gio.h>
#include <gst/app/gstappsink.h>
#include <gst/gst.h>
#include <math.h>
#include <string.h>
#include <unistd.h>

#include "gstmavframeparser.h"

#ifndef MAVSTREAM_PLUGIN_FILE
#error "MAVSTREAM_PLUGIN_FILE must be defined by the build"
#endif

#define SERVICE "com.nokia.SensorService"
#define MANAGER_PATH "/SensorManager"
#define SENSOR_COUNT 5
#define SAMPLE_TIMEOUT (3 * GST_SECOND)

#define SENSOR_METHODS \
  "<method name='start'><arg type='i' direction='in'/></method>" \
  "<method name='stop'><arg type='i' direction='in'/></method>" \
  "<method name='setInterval'><arg type='i' direction='in'/>" \
  "<arg type='i' direction='in'/></method>"

static const gchar introspection_xml[] =
    "<node>"
    "<interface name='local.SensorManager'>"
    "<method name='loadPlugin'><arg type='s' direction='in'/><arg type='b' direction='out'/></method>"
    "<method name='requestSensor'><arg type='s' direction='in'/>"
    "<arg type='x' direction='in'/><arg type='i' direction='out'/></method>"
    "<method name='releaseSensor'><arg type='s' direction='in'/>"
    "<arg type='i' direction='in'/><arg type='x' direction='in'/><arg type='b' direction='out'/></method>"
    "</interface>"
    "<interface name='local.AccelerometerSensor'>" SENSOR_METHODS
    "<method name='xyz'><arg type='(tddd)' direction='out'/></method></interface>"
    "<interface name='local.GyroscopeSensor'>" SENSOR_METHODS
    "<method name='value'><arg type='(tddd)' direction='out'/></method></interface>"
    "<interface name='local.MagnetometerSensor'>" SENSOR_METHODS
    "<method name='magneticField'><arg type='(tiiiiiii)' direction='out'/></method></interface>"
    "<interface name='local.CompassSensor'>" SENSOR_METHODS
    "<method name='value'><arg type='(tiiii)' direction='out'/></method></interface>"
    "<interface name='local.PressureSensor'>" SENSOR_METHODS
    "<method name='pressure'><arg type='(ti)' direction='out'/></method></interface>"
    "</node>";

static const gchar *sensor_ids[SENSOR_COUNT] = {
  "accelerometersensor", "gyroscopesensor", "magnetometersensor",
  "compasssensor", "pressuresensor"
};

typedef struct {
  guint load, request, interval, start, read, stop, release;
  guint64 timestamp;
} SensorCalls;

typedef struct {
  GTestDBus *bus;
  GDBusConnection *connection;
  GDBusNodeInfo *info;
  GMainContext *context;
  GMainLoop *loop;
  GThread *thread;
  guint registrations[SENSOR_COUNT + 1];
  GMutex mutex;
  SensorCalls calls[SENSOR_COUNT];
  gint expected_interval;
  gboolean freeze_accel;
} Mock;

static Mock mock;

static guint
sensor_index (const gchar *id)
{
  guint index;
  for (index = 0; index < SENSOR_COUNT; index++)
    if (g_str_equal (id, sensor_ids[index]))
      return index;
  g_error ("Unexpected sensor: %s", id);
  return 0;
}

static void
method_call (GDBusConnection *connection, const gchar *sender,
    const gchar *path, const gchar *interface, const gchar *method,
    GVariant *parameters, GDBusMethodInvocation *invocation, gpointer user_data)
{
  Mock *service = user_data;
  const gchar *id;
  guint index;
  gint32 session, interval;
  gint64 pid;
  guint64 timestamp;
  GVariant *reply = NULL;
  SensorCalls *calls;

  (void) connection;
  (void) sender;
  (void) interface;
  g_mutex_lock (&service->mutex);
  if (g_str_equal (path, MANAGER_PATH)) {
    if (g_str_equal (method, "loadPlugin")) {
      g_variant_get (parameters, "(&s)", &id);
      index = sensor_index (id);
      service->calls[index].load++;
      reply = g_variant_new ("(b)", TRUE);
    } else if (g_str_equal (method, "requestSensor")) {
      g_variant_get (parameters, "(&sx)", &id, &pid);
      index = sensor_index (id);
      g_assert_cmpint (pid, ==, (gint64) getpid ());
      g_assert_cmpuint (service->calls[index].load, ==, 1);
      service->calls[index].request++;
      reply = g_variant_new ("(i)", (gint32) (100 + index));
    } else {
      g_assert_cmpstr (method, ==, "releaseSensor");
      g_variant_get (parameters, "(&six)", &id, &session, &pid);
      index = sensor_index (id);
      calls = &service->calls[index];
      g_assert_cmpint (pid, ==, (gint64) getpid ());
      g_assert_cmpint (session, ==, 100 + (gint32) index);
      g_assert_cmpuint (calls->stop, ==, 1);
      calls->release++;
      reply = g_variant_new ("(b)", TRUE);
    }
  } else {
    g_assert_true (g_str_has_prefix (path, MANAGER_PATH "/"));
    index = sensor_index (path + strlen (MANAGER_PATH "/"));
    calls = &service->calls[index];
    if (g_str_equal (method, "start") || g_str_equal (method, "stop")) {
      g_variant_get (parameters, "(i)", &session);
      g_assert_cmpint (session, ==, 100 + (gint32) index);
      if (g_str_equal (method, "start")) {
        g_assert_cmpuint (calls->request, ==, 1);
        calls->start++;
      } else {
        g_assert_cmpuint (calls->start, ==, 1);
        calls->stop++;
      }
    } else if (g_str_equal (method, "setInterval")) {
      g_variant_get (parameters, "(ii)", &session, &interval);
      g_assert_cmpint (session, ==, 100 + (gint32) index);
      g_assert_cmpint (interval, ==, service->expected_interval);
      g_assert_cmpuint (calls->start, ==, 0);
      calls->interval++;
    } else {
      g_assert_cmpuint (calls->start, ==, 1);
      calls->read++;
      if (index != 0 || !service->freeze_accel || calls->timestamp == 0)
        calls->timestamp++;
      timestamp = calls->timestamp;
      switch (index) {
        case 0:
          g_assert_cmpstr (method, ==, "xyz");
          reply = g_variant_new ("((tddd))", timestamp, 1000.0, -2000.0, 3000.0);
          break;
        case 1:
          g_assert_cmpstr (method, ==, "value");
          reply = g_variant_new ("((tddd))", timestamp, 90000.0, -45000.0, 180000.0);
          break;
        case 2:
          g_assert_cmpstr (method, ==, "magneticField");
          reply = g_variant_new ("((tiiiiiii))", timestamp, 3, 10000, -20000,
              30000, 444, 555, 666);
          break;
        case 3:
          g_assert_cmpstr (method, ==, "value");
          reply = g_variant_new ("((tiiii))", timestamp, 123, 456, 789, 2);
          break;
        case 4:
          g_assert_cmpstr (method, ==, "pressure");
          reply = g_variant_new ("((ti))", timestamp, 101325);
          break;
        default:
          g_assert_not_reached ();
      }
    }
  }
  g_mutex_unlock (&service->mutex);
  g_dbus_method_invocation_return_value (invocation, reply);
}

static const GDBusInterfaceVTable vtable = { .method_call = method_call };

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

  mock.context = g_main_context_new ();
  mock.loop = g_main_loop_new (mock.context, FALSE);
  g_mutex_init (&mock.mutex);
  mock.info = g_dbus_node_info_new_for_xml (introspection_xml, &error);
  g_assert_no_error (error);
  mock.connection = g_dbus_connection_new_for_address_sync (
      g_test_dbus_get_bus_address (mock.bus),
      G_DBUS_CONNECTION_FLAGS_AUTHENTICATION_CLIENT |
      G_DBUS_CONNECTION_FLAGS_MESSAGE_BUS_CONNECTION, NULL, NULL, &error);
  g_assert_no_error (error);
  g_assert_nonnull (mock.connection);
  g_main_context_push_thread_default (mock.context);
  for (index = 0; index <= SENSOR_COUNT; index++) {
    gchar *path = index == 0 ? g_strdup (MANAGER_PATH) :
        g_strdup_printf (MANAGER_PATH "/%s", sensor_ids[index - 1]);
    mock.registrations[index] = g_dbus_connection_register_object (
        mock.connection, path, mock.info->interfaces[index], &vtable,
        &mock, NULL, &error);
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
  mock.thread = g_thread_new ("sensorfw-mock", service_thread, mock.loop);
}

static void
mock_stop (void)
{
  guint index;
  g_main_loop_quit (mock.loop);
  g_thread_join (mock.thread);
  for (index = 0; index <= SENSOR_COUNT; index++)
    g_dbus_connection_unregister_object (mock.connection, mock.registrations[index]);
  g_dbus_connection_close_sync (mock.connection, NULL, NULL);
  g_object_unref (mock.connection);
  g_dbus_node_info_unref (mock.info);
  g_main_loop_unref (mock.loop);
  g_main_context_unref (mock.context);
  g_mutex_clear (&mock.mutex);
}

static void
reset_calls (gint interval)
{
  g_mutex_lock (&mock.mutex);
  memset (mock.calls, 0, sizeof mock.calls);
  mock.expected_interval = interval;
  mock.freeze_accel = FALSE;
  g_mutex_unlock (&mock.mutex);
}

static void
assert_calls (guint selected, gboolean interval)
{
  guint index;
  g_mutex_lock (&mock.mutex);
  for (index = 0; index < SENSOR_COUNT; index++) {
    SensorCalls *calls = &mock.calls[index];
    gboolean active = (selected & (1u << index)) != 0;
    g_assert_cmpuint (calls->load, ==, active);
    g_assert_cmpuint (calls->request, ==, active);
    g_assert_cmpuint (calls->interval, ==, active && interval);
    g_assert_cmpuint (calls->start, ==, active);
    if (active)
      g_assert_cmpuint (calls->read, >=, 1);
    else
      g_assert_cmpuint (calls->read, ==, 0);
    g_assert_cmpuint (calls->stop, ==, active);
    g_assert_cmpuint (calls->release, ==, active);
  }
  g_mutex_unlock (&mock.mutex);
}

static GstElement *
make_pipeline (const gchar *selection, guint interval, gdouble yaw)
{
  GstElement *pipeline = gst_pipeline_new (NULL);
  GstElement *source = gst_element_factory_make ("sensorfwsrc", NULL);
  GstElement *sink = gst_element_factory_make ("appsink", "sink");
  g_assert_nonnull (pipeline);
  g_assert_nonnull (source);
  g_assert_nonnull (sink);
  g_object_set (source, "sensors", selection, "poll-rate-hz", 50u,
      "sensor-interval-ms", interval, "dbus-timeout-ms", 500u,
      "system-id", 42u, "component-id", 77u, "mount-yaw-deg", yaw, NULL);
  g_object_set (sink, "sync", FALSE, "async", FALSE,
      "max-buffers", 8u, "drop", TRUE, NULL);
  gst_bin_add_many (GST_BIN (pipeline), source, sink, NULL);
  g_assert_true (gst_element_link (source, sink));
  g_assert_cmpint (gst_element_set_state (pipeline, GST_STATE_PLAYING), !=,
      GST_STATE_CHANGE_FAILURE);
  return pipeline;
}

static gfloat
read_float (const guint8 *data)
{
  guint32 bits = GST_READ_UINT32_LE (data);
  gfloat value;
  memcpy (&value, &bits, sizeof value);
  return value;
}

static GstBuffer *
pull_frame (GstElement *pipeline, guint32 expected_id, guint8 sequence)
{
  GstElement *sink = gst_bin_get_by_name (GST_BIN (pipeline), "sink");
  GstSample *sample = gst_app_sink_try_pull_sample (GST_APP_SINK (sink), SAMPLE_TIMEOUT);
  GstMavFrameParser *parser = gst_mav_frame_parser_new ();
  GstBuffer *buffer = NULL;
  GstMapInfo map;
  GstCaps *caps;
  guint32 msgid = 0;
  guint8 version = 0;
  guint dropped = 0;
  gchar *reason = NULL;

  g_assert_nonnull (sample);
  caps = gst_sample_get_caps (sample);
  g_assert_nonnull (caps);
  g_assert_true (gst_structure_has_name (gst_caps_get_structure (caps, 0),
      "application/x-mavlink"));
  gst_mav_frame_parser_push_buffer (parser, gst_buffer_ref (gst_sample_get_buffer (sample)));
  g_assert_cmpint (gst_mav_frame_parser_next (parser, &buffer, &msgid, &version,
          &dropped, &reason), ==, GST_MAV_FRAME_PARSER_HAVE_FRAME);
  g_assert_null (reason);
  g_assert_cmpuint (dropped, ==, 0);
  g_assert_cmpuint (msgid, ==, expected_id);
  g_assert_cmpuint (version, ==, 2);
  g_assert_true (gst_buffer_map (buffer, &map, GST_MAP_READ));
  g_assert_cmpuint (map.size, ==, (gsize) map.data[1] + 12);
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
assert_float (const guint8 *data, gdouble expected)
{
  g_assert_cmpfloat_with_epsilon (read_float (data), expected, 0.0001);
}

static void
test_all_sensors (void)
{
  GstElement *pipeline;
  GstBuffer *buffer;
  GstMapInfo map;
  const guint8 *payload;
  guint index;

  reset_calls (37);
  pipeline = make_pipeline ("accel,gyro,magnetometer,compass,pressure", 37, 90.0);
  buffer = pull_frame (pipeline, 105, 0);
  g_assert_true (gst_buffer_map (buffer, &map, GST_MAP_READ));
  g_assert_cmpuint (map.data[1], ==, 62);
  payload = map.data + 10;
  g_assert_cmpuint (GST_READ_UINT64_LE (payload), ==, 1);
  assert_float (payload + 8, 19.6133);
  assert_float (payload + 12, 9.80665);
  assert_float (payload + 16, 29.41995);
  assert_float (payload + 20, G_PI / 4);
  assert_float (payload + 24, G_PI / 2);
  assert_float (payload + 28, G_PI);
  assert_float (payload + 32, 0.2);
  assert_float (payload + 36, 0.1);
  assert_float (payload + 40, 0.3);
  assert_float (payload + 44, 1013.25);
  for (index = 48; index < 60; index += 4)
    assert_float (payload + index, 0);
  g_assert_cmpuint (GST_READ_UINT16_LE (payload + 60), ==, 0x3ff);
  gst_buffer_unmap (buffer, &map);
  gst_buffer_unref (buffer);

  buffer = pull_frame (pipeline, 251, 1);
  g_assert_true (gst_buffer_map (buffer, &map, GST_MAP_READ));
  g_assert_cmpuint (map.data[1], ==, 18);
  payload = map.data + 10;
  assert_float (payload + 4, 123);
  g_assert_cmpmem (payload + 8, 10, "heading\0\0\0", 10);
  gst_buffer_unmap (buffer, &map);
  gst_buffer_unref (buffer);

  buffer = pull_frame (pipeline, 105, 2);
  gst_buffer_unref (buffer);
  g_assert_cmpint (gst_element_set_state (pipeline, GST_STATE_NULL), !=,
      GST_STATE_CHANGE_FAILURE);
  gst_object_unref (pipeline);
  assert_calls (0x1f, TRUE);
  g_mutex_lock (&mock.mutex);
  for (index = 0; index < SENSOR_COUNT; index++)
    g_assert_cmpuint (mock.calls[index].read, >=, 2);
  g_mutex_unlock (&mock.mutex);
}

static void
test_freshness (void)
{
  GstElement *pipeline;
  GstBuffer *buffer;
  GstMapInfo map;
  const guint8 *payload;

  reset_calls (50);
  g_mutex_lock (&mock.mutex);
  mock.freeze_accel = TRUE;
  g_mutex_unlock (&mock.mutex);
  pipeline = make_pipeline ("accel,gyro", 50, 0);
  buffer = pull_frame (pipeline, 105, 0);
  gst_buffer_unref (buffer);
  buffer = pull_frame (pipeline, 105, 1);
  g_assert_true (gst_buffer_map (buffer, &map, GST_MAP_READ));
  payload = map.data + 10;
  g_assert_cmpuint (GST_READ_UINT64_LE (payload), ==, 2);
  g_assert_cmpuint (GST_READ_UINT16_LE (payload + 60), ==, 7 << 3);
  assert_float (payload + 8, 9.80665);
  assert_float (payload + 12, -19.6133);
  assert_float (payload + 16, 29.41995);
  gst_buffer_unmap (buffer, &map);
  gst_buffer_unref (buffer);
  gst_element_set_state (pipeline, GST_STATE_NULL);
  gst_object_unref (pipeline);
  assert_calls ((1u << 0) | (1u << 1), TRUE);
}

static void
test_selection (void)
{
  GstElement *pipeline;
  GstBuffer *buffer;
  GstMapInfo map;
  const guint8 *payload;

  reset_calls (0);
  pipeline = make_pipeline (" compass , accel ", 0, 0);
  buffer = pull_frame (pipeline, 105, 0);
  g_assert_true (gst_buffer_map (buffer, &map, GST_MAP_READ));
  payload = map.data + 10;
  assert_float (payload + 8, 9.80665);
  assert_float (payload + 12, -19.6133);
  assert_float (payload + 16, 29.41995);
  assert_float (payload + 20, 0);
  assert_float (payload + 32, 0);
  assert_float (payload + 44, 0);
  g_assert_cmpuint (GST_READ_UINT16_LE (payload + 60), ==, 7);
  gst_buffer_unmap (buffer, &map);
  gst_buffer_unref (buffer);
  buffer = pull_frame (pipeline, 251, 1);
  gst_buffer_unref (buffer);
  g_assert_cmpint (gst_element_set_state (pipeline, GST_STATE_NULL), !=,
      GST_STATE_CHANGE_FAILURE);
  gst_object_unref (pipeline);
  assert_calls ((1u << 0) | (1u << 3), FALSE);
}

static void
test_compass_only (void)
{
  GstElement *pipeline;
  GstBuffer *buffer;
  GstMapInfo map;

  reset_calls (50);
  pipeline = make_pipeline ("compass", 50, 0);
  buffer = pull_frame (pipeline, 251, 0);
  g_assert_true (gst_buffer_map (buffer, &map, GST_MAP_READ));
  assert_float (map.data + 14, 123);
  g_assert_cmpmem (map.data + 18, 10, "heading\0\0\0", 10);
  gst_buffer_unmap (buffer, &map);
  gst_buffer_unref (buffer);
  buffer = pull_frame (pipeline, 251, 1);
  gst_buffer_unref (buffer);
  g_assert_cmpint (gst_element_set_state (pipeline, GST_STATE_NULL), !=,
      GST_STATE_CHANGE_FAILURE);
  gst_object_unref (pipeline);
  assert_calls (1u << 3, TRUE);
}

static void
test_madgwick_integration (void)
{
  GstElement *pipeline = gst_pipeline_new (NULL);
  GstElement *source = gst_element_factory_make ("sensorfwsrc", NULL);
  GstElement *filter = gst_element_factory_make ("mavmadgwick", NULL);
  GstElement *sink = gst_element_factory_make ("appsink", NULL);
  GstMavFrameParser *parser = gst_mav_frame_parser_new ();
  guint pair, kind;

  reset_calls (50);
  g_assert_nonnull (pipeline);
  g_assert_nonnull (source);
  g_assert_nonnull (filter);
  g_assert_nonnull (sink);
  g_object_set (source, "sensors", "accel,gyro,magnetometer", "poll-rate-hz", 50u,
      "sensor-interval-ms", 50u, "dbus-timeout-ms", 500u,
      "system-id", 42u, "component-id", 77u, NULL);
  g_object_set (sink, "sync", FALSE, "async", FALSE, "max-buffers", 8u, NULL);
  gst_bin_add_many (GST_BIN (pipeline), source, filter, sink, NULL);
  g_assert_true (gst_element_link_many (source, filter, sink, NULL));
  g_assert_cmpint (gst_element_set_state (pipeline, GST_STATE_PLAYING), !=,
      GST_STATE_CHANGE_FAILURE);

  for (pair = 0; pair < 2; pair++) {
    GstClockTime imu_pts = GST_CLOCK_TIME_NONE;
    gfloat gyro[3] = { 0 };
    guint64 imu_time = 0;

    for (kind = 0; kind < 2; kind++) {
      GstSample *sample = gst_app_sink_try_pull_sample (GST_APP_SINK (sink), SAMPLE_TIMEOUT);
      GstBuffer *sample_buffer, *frame = NULL;
      GstMapInfo map;
      guint32 msgid = 0;
      guint8 version = 0;
      guint dropped = 0, index;
      gchar *reason = NULL;

      g_assert_nonnull (sample);
      sample_buffer = gst_sample_get_buffer (sample);
      g_assert_nonnull (sample_buffer);
      gst_mav_frame_parser_push_buffer (parser, sample_buffer);
      g_assert_cmpint (gst_mav_frame_parser_next (parser, &frame, &msgid, &version,
              &dropped, &reason), ==, GST_MAV_FRAME_PARSER_HAVE_FRAME);
      g_assert_null (reason);
      g_assert_cmpuint (dropped, ==, 0);
      g_assert_cmpuint (version, ==, 2);
      g_assert_cmpuint (msgid, ==, kind == 0 ? 105 : 31);
      g_assert_true (gst_buffer_map (frame, &map, GST_MAP_READ));
      g_assert_cmpuint (map.data[5], ==, 42);
      g_assert_cmpuint (map.data[6], ==, kind == 0 ? 77 : 191);
      g_assert_cmpuint (map.data[4], ==, pair);
      if (kind == 0) {
        g_assert_cmpuint (map.size, ==, 74);
        imu_pts = GST_BUFFER_PTS (sample_buffer);
        g_assert_true (GST_CLOCK_TIME_IS_VALID (imu_pts));
        imu_time = GST_READ_UINT64_LE (map.data + 10);
        g_assert_cmpuint (imu_time, >, 0);
        g_assert_cmpuint (GST_READ_UINT16_LE (map.data + 70), ==, 0x1ff);
        assert_float (map.data + 18, 9.80665);
        assert_float (map.data + 22, -19.6133);
        assert_float (map.data + 26, 29.41995);
        for (index = 0; index < 3; index++)
          gyro[index] = read_float (map.data + 30 + index * 4);
      } else {
        gdouble norm = 0;

        g_assert_cmpuint (map.size, ==, 44);
        g_assert_cmpuint (GST_BUFFER_PTS (sample_buffer), ==, imu_pts);
        g_assert_cmpuint (GST_READ_UINT32_LE (map.data + 10), ==, imu_time / 1000);
        for (index = 0; index < 4; index++) {
          gfloat value = read_float (map.data + 14 + index * 4);
          g_assert_true (isfinite (value));
          norm += (gdouble) value * value;
        }
        g_assert_cmpfloat_with_epsilon (norm, 1.0, 0.00001);
        for (index = 0; index < 3; index++)
          g_assert_cmpfloat (read_float (map.data + 30 + index * 4), ==, gyro[index]);
      }
      gst_buffer_unmap (frame, &map);
      gst_buffer_unref (frame);
      gst_sample_unref (sample);
    }
  }
  g_assert_cmpint (gst_element_set_state (pipeline, GST_STATE_NULL), !=,
      GST_STATE_CHANGE_FAILURE);
  gst_object_unref (pipeline);
  gst_mav_frame_parser_free (parser);
  assert_calls ((1u << 0) | (1u << 1) | (1u << 2), TRUE);
}

static void
test_invalid_selection (void)
{
  const gchar *selections[] = { "", "accel,accel", "accel,unknown", "accel," };
  guint index;

  for (index = 0; index < G_N_ELEMENTS (selections); index++) {
    GstElement *pipeline = gst_pipeline_new (NULL);
    GstElement *source = gst_element_factory_make ("sensorfwsrc", NULL);
    GstElement *sink = gst_element_factory_make ("appsink", NULL);
    GstBus *bus;
    GstMessage *message;

    reset_calls (50);
    g_assert_nonnull (pipeline);
    g_assert_nonnull (source);
    g_assert_nonnull (sink);
    g_object_set (source, "sensors", selections[index], NULL);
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
    assert_calls (0, FALSE);
  }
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
  g_test_add_func ("/sensorfwsrc/all-sensors", test_all_sensors);
  g_test_add_func ("/sensorfwsrc/freshness", test_freshness);
  g_test_add_func ("/sensorfwsrc/selection", test_selection);
  g_test_add_func ("/sensorfwsrc/compass-only", test_compass_only);
  g_test_add_func ("/sensorfwsrc/madgwick-integration", test_madgwick_integration);
  g_test_add_func ("/sensorfwsrc/invalid-selection", test_invalid_selection);
  result = g_test_run ();
  mock_stop ();
  gst_object_unref (plugin);
  g_test_dbus_down (mock.bus);
  g_object_unref (mock.bus);
  return result;
}