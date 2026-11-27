#include <gst/app/gstappsink.h>
#include <gst/app/gstappsrc.h>
#include <gst/gst.h>

#ifndef MAVSTREAM_PLUGIN_FILE
#error "MAVSTREAM_PLUGIN_FILE must be defined by the build"
#endif

#define TEST_TIMEOUT_US (2 * G_USEC_PER_SEC)
#define SHORT_TIMEOUT_US (200 * 1000)

static guint16
mavlink_crc_accumulate (guint16 crc, guint8 value)
{
  guint8 tmp;

  tmp = value ^ (crc & 0xff);
  tmp ^= tmp << 4;

  return (crc >> 8) ^ ((guint16) tmp << 8) ^ ((guint16) tmp << 3)
      ^ ((guint16) tmp >> 4);
}

static guint16
mavlink_crc_calculate (const guint8 *data, gsize size)
{
  guint16 crc = 0xffff;
  gsize index;

  for (index = 0; index < size; index++) {
    crc = mavlink_crc_accumulate (crc, data[index]);
  }

  return crc;
}

static GBytes *
build_heartbeat_v1_packet (void)
{
  guint8 frame[17] = {
    0xFE,
    9,
    7,
    42,
    1,
    0,
    0, 0, 0, 0, 0, 0, 0, 0, 3,
    0,
    0,
  };
  guint16 crc;

  crc = mavlink_crc_calculate (&frame[1], 14);
  crc = mavlink_crc_accumulate (crc, 50);

  frame[15] = crc & 0xff;
  frame[16] = (crc >> 8) & 0xff;

  return g_bytes_new (frame, sizeof (frame));
}

static GBytes *
concat_bytes (const guint8 *prefix, gsize prefix_size, GBytes *suffix)
{
  GByteArray *bytes;
  gconstpointer suffix_data;
  gsize suffix_size;

  bytes = g_byte_array_new ();
  g_byte_array_append (bytes, prefix, prefix_size);
  suffix_data = g_bytes_get_data (suffix, &suffix_size);
  g_byte_array_append (bytes, suffix_data, suffix_size);

  return g_byte_array_free_to_bytes (bytes);
}

static GBytes *
join_two_packets (GBytes *first, GBytes *second)
{
  GByteArray *bytes;
  gconstpointer first_data;
  gconstpointer second_data;
  gsize first_size;
  gsize second_size;

  bytes = g_byte_array_new ();
  first_data = g_bytes_get_data (first, &first_size);
  second_data = g_bytes_get_data (second, &second_size);
  g_byte_array_append (bytes, first_data, first_size);
  g_byte_array_append (bytes, second_data, second_size);

  return g_byte_array_free_to_bytes (bytes);
}

static GstElement *
create_pipeline (void)
{
  GstElement *pipeline;
  GError *error = NULL;

  pipeline = gst_parse_launch (
      "appsrc name=src format=time is-live=true ! mavparse ! appsink name=sink emit-signals=false sync=false async=false max-buffers=8 drop=false",
      &error);

  g_assert_no_error (error);
  g_assert_nonnull (pipeline);

  return pipeline;
}

static GstAppSrc *
get_appsrc (GstElement *pipeline)
{
  GstElement *src;

  src = gst_bin_get_by_name (GST_BIN (pipeline), "src");
  g_assert_nonnull (src);

  return GST_APP_SRC (src);
}

static GstAppSink *
get_appsink (GstElement *pipeline)
{
  GstElement *sink;

  sink = gst_bin_get_by_name (GST_BIN (pipeline), "sink");
  g_assert_nonnull (sink);

  return GST_APP_SINK (sink);
}

static void
start_pipeline (GstElement *pipeline)
{
  GstStateChangeReturn state_change;

  state_change = gst_element_set_state (pipeline, GST_STATE_PLAYING);
  g_assert_true (
      state_change == GST_STATE_CHANGE_SUCCESS
      || state_change == GST_STATE_CHANGE_ASYNC
      || state_change == GST_STATE_CHANGE_NO_PREROLL);
  g_assert_cmpint (
      gst_element_get_state (pipeline, NULL, NULL, GST_SECOND),
      ==,
      GST_STATE_CHANGE_SUCCESS);
}

static void
stop_pipeline (GstElement *pipeline)
{
  gst_element_set_state (pipeline, GST_STATE_NULL);
  gst_object_unref (pipeline);
}

static void
push_bytes (GstAppSrc *src, GBytes *bytes, gsize offset, gsize size)
{
  GstBuffer *buffer;
  gconstpointer data;
  gsize total_size;

  data = g_bytes_get_data (bytes, &total_size);
  g_assert_cmpuint (offset + size, <=, total_size);

  buffer = gst_buffer_new_allocate (NULL, size, NULL);
  gst_buffer_fill (buffer, 0, ((const guint8 *) data) + offset, size);

  g_assert_cmpint (gst_app_src_push_buffer (src, buffer), ==, GST_FLOW_OK);
}

static GstSample *
pull_sample (GstAppSink *sink, GstClockTime timeout_us)
{
  return gst_app_sink_try_pull_sample (sink, timeout_us);
}

static void
assert_sample_matches_packet (GstSample *sample, GBytes *packet)
{
  GstBuffer *buffer;
  GstMapInfo map = {0};
  GstCaps *caps;
  GstCaps *expected_caps;
  gconstpointer packet_data;
  gsize packet_size;

  g_assert_nonnull (sample);
  buffer = gst_sample_get_buffer (sample);
  g_assert_nonnull (buffer);
  g_assert_true (gst_buffer_map (buffer, &map, GST_MAP_READ));

  packet_data = g_bytes_get_data (packet, &packet_size);
  g_assert_cmpuint (map.size, ==, packet_size);
  g_assert_cmpmem (map.data, map.size, packet_data, packet_size);

  caps = gst_sample_get_caps (sample);
  expected_caps = gst_caps_new_empty_simple ("application/x-mavlink");
  g_assert_nonnull (caps);
  g_assert_true (gst_caps_is_equal (caps, expected_caps));

  gst_caps_unref (expected_caps);
  gst_buffer_unmap (buffer, &map);
}

static void
test_mavparse_accepts_split_frame (void)
{
  GstElement *pipeline;
  GstAppSrc *src;
  GstAppSink *sink;
  GstSample *sample;
  GBytes *packet;

  pipeline = create_pipeline ();
  src = get_appsrc (pipeline);
  sink = get_appsink (pipeline);
  start_pipeline (pipeline);

  packet = build_heartbeat_v1_packet ();
  push_bytes (src, packet, 0, 5);
  sample = pull_sample (sink, SHORT_TIMEOUT_US);
  g_assert_null (sample);

  push_bytes (src, packet, 5, 12);
  sample = pull_sample (sink, TEST_TIMEOUT_US);
  assert_sample_matches_packet (sample, packet);

  gst_sample_unref (sample);
  g_bytes_unref (packet);
  gst_object_unref (sink);
  gst_object_unref (src);
  stop_pipeline (pipeline);
}

static void
test_mavparse_emits_packed_frames (void)
{
  GstElement *pipeline;
  GstAppSrc *src;
  GstAppSink *sink;
  GstSample *sample;
  GBytes *packet;
  GBytes *joined;

  pipeline = create_pipeline ();
  src = get_appsrc (pipeline);
  sink = get_appsink (pipeline);
  start_pipeline (pipeline);

  packet = build_heartbeat_v1_packet ();
  joined = join_two_packets (packet, packet);
  push_bytes (src, joined, 0, g_bytes_get_size (joined));

  sample = pull_sample (sink, TEST_TIMEOUT_US);
  assert_sample_matches_packet (sample, packet);
  gst_sample_unref (sample);

  sample = pull_sample (sink, TEST_TIMEOUT_US);
  assert_sample_matches_packet (sample, packet);
  gst_sample_unref (sample);

  g_bytes_unref (joined);
  g_bytes_unref (packet);
  gst_object_unref (sink);
  gst_object_unref (src);
  stop_pipeline (pipeline);
}

static void
test_mavparse_recovers_after_garbage_prefix (void)
{
  static const guint8 prefix[] = {'x', 'y', 'z'};
  GstElement *pipeline;
  GstAppSrc *src;
  GstAppSink *sink;
  GstSample *sample;
  GBytes *packet;
  GBytes *payload;

  pipeline = create_pipeline ();
  src = get_appsrc (pipeline);
  sink = get_appsink (pipeline);
  start_pipeline (pipeline);

  packet = build_heartbeat_v1_packet ();
  payload = concat_bytes (prefix, sizeof (prefix), packet);
  push_bytes (src, payload, 0, g_bytes_get_size (payload));

  sample = pull_sample (sink, TEST_TIMEOUT_US);
  assert_sample_matches_packet (sample, packet);

  gst_sample_unref (sample);
  g_bytes_unref (payload);
  g_bytes_unref (packet);
  gst_object_unref (sink);
  gst_object_unref (src);
  stop_pipeline (pipeline);
}

int
main (int argc, char **argv)
{
  GstPlugin *plugin;
  GError *error = NULL;

  gst_init (&argc, &argv);
  plugin = gst_plugin_load_file (MAVSTREAM_PLUGIN_FILE, &error);
  g_assert_no_error (error);
  g_assert_nonnull (plugin);
  g_assert_nonnull (gst_element_factory_find ("mavparse"));

  g_test_init (&argc, &argv, NULL);

  g_test_add_func (
      "/mavstream/mavparse/split-frame",
      test_mavparse_accepts_split_frame);
  g_test_add_func (
      "/mavstream/mavparse/packed-frames",
      test_mavparse_emits_packed_frames);
  g_test_add_func (
      "/mavstream/mavparse/garbage-prefix",
      test_mavparse_recovers_after_garbage_prefix);

  argc = g_test_run ();
  gst_object_unref (plugin);

  return argc;
}