#include <gst/app/gstappsink.h>
#include <gst/app/gstappsrc.h>
#include <gst/gst.h>

#ifndef MAVSTREAM_PLUGIN_FILE
#error "MAVSTREAM_PLUGIN_FILE must be defined by the build"
#endif

#define TEST_TIMEOUT_US (2 * G_USEC_PER_SEC)

static GBytes *
build_v1_frame (guint8 msgid, guint8 sysid, guint8 compid)
{
  guint8 frame[] = {
    0xFE,
    0,
    1,
    sysid,
    compid,
    msgid,
    0,
    0,
  };

  return g_bytes_new (frame, sizeof (frame));
}

static GBytes *
build_v2_frame (guint32 msgid, guint8 sysid, guint8 compid)
{
  guint8 frame[] = {
    0xFD,
    0,
    0,
    0,
    sysid,
    compid,
    1,
    (guint8) (msgid & 0xff),
    (guint8) ((msgid >> 8) & 0xff),
    (guint8) ((msgid >> 16) & 0xff),
    0,
    0,
  };

  return g_bytes_new (frame, sizeof (frame));
}

static GstElement *
create_pipeline (const gchar *filter_properties)
{
  GstElement *pipeline;
  gchar *description;
  GError *error = NULL;

  description = g_strdup_printf (
      "appsrc name=src caps=application/x-mavlink format=time ! mavfilter %s ! appsink name=sink emit-signals=false sync=false async=false max-buffers=8 drop=false",
      filter_properties != NULL ? filter_properties : "");
  pipeline = gst_parse_launch (description, &error);
  g_free (description);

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
push_frame (GstAppSrc *src, GBytes *frame)
{
  GstBuffer *buffer;
  gconstpointer data;
  gsize size;

  data = g_bytes_get_data (frame, &size);
  buffer = gst_buffer_new_allocate (NULL, size, NULL);
  gst_buffer_fill (buffer, 0, data, size);

  g_assert_cmpint (gst_app_src_push_buffer (src, buffer), ==, GST_FLOW_OK);
}

static GstSample *
try_pull_sample (GstAppSink *sink)
{
  return gst_app_sink_try_pull_sample (sink, TEST_TIMEOUT_US);
}

static void
test_mavfilter_passthrough_by_default (void)
{
  GstElement *pipeline;
  GstAppSrc *src;
  GstAppSink *sink;
  GstSample *sample;
  GBytes *frame;

  pipeline = create_pipeline (NULL);
  src = get_appsrc (pipeline);
  sink = get_appsink (pipeline);
  start_pipeline (pipeline);

  frame = build_v1_frame (0, 1, 1);
  push_frame (src, frame);
  sample = try_pull_sample (sink);

  g_assert_nonnull (sample);

  gst_sample_unref (sample);
  g_bytes_unref (frame);
  gst_object_unref (sink);
  gst_object_unref (src);
  stop_pipeline (pipeline);
}

static void
test_mavfilter_allow_msgids_filters_other_ids (void)
{
  GstElement *pipeline;
  GstAppSrc *src;
  GstAppSink *sink;
  GstSample *sample;
  GBytes *allowed_frame;
  GBytes *blocked_frame;

  pipeline = create_pipeline ("allow-msgids=512");
  src = get_appsrc (pipeline);
  sink = get_appsink (pipeline);
  start_pipeline (pipeline);

  blocked_frame = build_v1_frame (0, 1, 1);
  push_frame (src, blocked_frame);
  sample = try_pull_sample (sink);
  g_assert_null (sample);

  allowed_frame = build_v2_frame (512, 1, 1);
  push_frame (src, allowed_frame);
  sample = try_pull_sample (sink);
  g_assert_nonnull (sample);

  gst_sample_unref (sample);
  g_bytes_unref (allowed_frame);
  g_bytes_unref (blocked_frame);
  gst_object_unref (sink);
  gst_object_unref (src);
  stop_pipeline (pipeline);
}

static void
test_mavfilter_drop_msgids_filters_configured_ids (void)
{
  GstElement *pipeline;
  GstAppSrc *src;
  GstAppSink *sink;
  GstSample *sample;
  GBytes *dropped_frame;
  GBytes *passing_frame;

  pipeline = create_pipeline ("drop-msgids=0");
  src = get_appsrc (pipeline);
  sink = get_appsink (pipeline);
  start_pipeline (pipeline);

  dropped_frame = build_v1_frame (0, 1, 1);
  push_frame (src, dropped_frame);
  sample = try_pull_sample (sink);
  g_assert_null (sample);

  passing_frame = build_v1_frame (1, 1, 1);
  push_frame (src, passing_frame);
  sample = try_pull_sample (sink);
  g_assert_nonnull (sample);

  gst_sample_unref (sample);
  g_bytes_unref (dropped_frame);
  g_bytes_unref (passing_frame);
  gst_object_unref (sink);
  gst_object_unref (src);
  stop_pipeline (pipeline);
}

static void
test_mavfilter_drop_overrides_allow (void)
{
  GstElement *pipeline;
  GstAppSrc *src;
  GstAppSink *sink;
  GstSample *sample;
  GBytes *dropped_frame;
  GBytes *allowed_frame;

  pipeline = create_pipeline ("allow-msgids=0,512 drop-msgids=512");
  src = get_appsrc (pipeline);
  sink = get_appsink (pipeline);
  start_pipeline (pipeline);

  dropped_frame = build_v2_frame (512, 1, 1);
  push_frame (src, dropped_frame);
  sample = try_pull_sample (sink);
  g_assert_null (sample);

  allowed_frame = build_v1_frame (0, 1, 1);
  push_frame (src, allowed_frame);
  sample = try_pull_sample (sink);
  g_assert_nonnull (sample);

  gst_sample_unref (sample);
  g_bytes_unref (dropped_frame);
  g_bytes_unref (allowed_frame);
  gst_object_unref (sink);
  gst_object_unref (src);
  stop_pipeline (pipeline);
}

static void
test_mavfilter_allow_sysids_filters_other_sysids (void)
{
  GstElement *pipeline;
  GstAppSrc *src;
  GstAppSink *sink;
  GstSample *sample;
  GBytes *allowed_frame;
  GBytes *blocked_frame;

  pipeline = create_pipeline ("allow-sysids=42");
  src = get_appsrc (pipeline);
  sink = get_appsink (pipeline);
  start_pipeline (pipeline);

  blocked_frame = build_v1_frame (0, 1, 9);
  push_frame (src, blocked_frame);
  sample = try_pull_sample (sink);
  g_assert_null (sample);

  allowed_frame = build_v2_frame (512, 42, 9);
  push_frame (src, allowed_frame);
  sample = try_pull_sample (sink);
  g_assert_nonnull (sample);

  gst_sample_unref (sample);
  g_bytes_unref (allowed_frame);
  g_bytes_unref (blocked_frame);
  gst_object_unref (sink);
  gst_object_unref (src);
  stop_pipeline (pipeline);
}

static void
test_mavfilter_drop_sysids_overrides_allow (void)
{
  GstElement *pipeline;
  GstAppSrc *src;
  GstAppSink *sink;
  GstSample *sample;
  GBytes *dropped_frame;
  GBytes *allowed_frame;

  pipeline = create_pipeline ("allow-sysids=42,43 drop-sysids=42");
  src = get_appsrc (pipeline);
  sink = get_appsink (pipeline);
  start_pipeline (pipeline);

  dropped_frame = build_v1_frame (0, 42, 1);
  push_frame (src, dropped_frame);
  sample = try_pull_sample (sink);
  g_assert_null (sample);

  allowed_frame = build_v1_frame (0, 43, 1);
  push_frame (src, allowed_frame);
  sample = try_pull_sample (sink);
  g_assert_nonnull (sample);

  gst_sample_unref (sample);
  g_bytes_unref (dropped_frame);
  g_bytes_unref (allowed_frame);
  gst_object_unref (sink);
  gst_object_unref (src);
  stop_pipeline (pipeline);
}

static void
test_mavfilter_allow_compids_filters_other_compids (void)
{
  GstElement *pipeline;
  GstAppSrc *src;
  GstAppSink *sink;
  GstSample *sample;
  GBytes *allowed_frame;
  GBytes *blocked_frame;

  pipeline = create_pipeline ("allow-compids=200");
  src = get_appsrc (pipeline);
  sink = get_appsink (pipeline);
  start_pipeline (pipeline);

  blocked_frame = build_v1_frame (0, 1, 1);
  push_frame (src, blocked_frame);
  sample = try_pull_sample (sink);
  g_assert_null (sample);

  allowed_frame = build_v2_frame (512, 1, 200);
  push_frame (src, allowed_frame);
  sample = try_pull_sample (sink);
  g_assert_nonnull (sample);

  gst_sample_unref (sample);
  g_bytes_unref (allowed_frame);
  g_bytes_unref (blocked_frame);
  gst_object_unref (sink);
  gst_object_unref (src);
  stop_pipeline (pipeline);
}

static void
test_mavfilter_drop_compids_overrides_allow (void)
{
  GstElement *pipeline;
  GstAppSrc *src;
  GstAppSink *sink;
  GstSample *sample;
  GBytes *dropped_frame;
  GBytes *allowed_frame;

  pipeline = create_pipeline ("allow-compids=10,11 drop-compids=10");
  src = get_appsrc (pipeline);
  sink = get_appsink (pipeline);
  start_pipeline (pipeline);

  dropped_frame = build_v1_frame (0, 1, 10);
  push_frame (src, dropped_frame);
  sample = try_pull_sample (sink);
  g_assert_null (sample);

  allowed_frame = build_v1_frame (0, 1, 11);
  push_frame (src, allowed_frame);
  sample = try_pull_sample (sink);
  g_assert_nonnull (sample);

  gst_sample_unref (sample);
  g_bytes_unref (dropped_frame);
  g_bytes_unref (allowed_frame);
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
  g_assert_nonnull (gst_element_factory_find ("mavfilter"));

  g_test_init (&argc, &argv, NULL);

  g_test_add_func (
      "/mavstream/mavfilter/passthrough-by-default",
      test_mavfilter_passthrough_by_default);
  g_test_add_func (
      "/mavstream/mavfilter/allow-msgids",
      test_mavfilter_allow_msgids_filters_other_ids);
  g_test_add_func (
      "/mavstream/mavfilter/drop-msgids",
      test_mavfilter_drop_msgids_filters_configured_ids);
  g_test_add_func (
      "/mavstream/mavfilter/drop-overrides-allow",
      test_mavfilter_drop_overrides_allow);
    g_test_add_func (
      "/mavstream/mavfilter/allow-sysids",
      test_mavfilter_allow_sysids_filters_other_sysids);
    g_test_add_func (
      "/mavstream/mavfilter/drop-sysids-overrides-allow",
      test_mavfilter_drop_sysids_overrides_allow);
    g_test_add_func (
      "/mavstream/mavfilter/allow-compids",
      test_mavfilter_allow_compids_filters_other_compids);
    g_test_add_func (
      "/mavstream/mavfilter/drop-compids-overrides-allow",
      test_mavfilter_drop_compids_overrides_allow);

  argc = g_test_run ();
  gst_object_unref (plugin);

  return argc;
}