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

static GBytes *
build_invalid_frame (void)
{
  guint8 frame[] = {0x00, 0x01, 0x02, 0x03};

  return g_bytes_new (frame, sizeof (frame));
}

static GstElement *
create_pipeline (void)
{
  GstElement *pipeline;
  GError *error = NULL;

  pipeline = gst_parse_launch (
      "appsrc name=src caps=application/x-mavlink format=time ! mavstats name=stats ! appsink name=sink emit-signals=false sync=false async=false max-buffers=8 drop=false",
      &error);

  g_assert_no_error (error);
  g_assert_nonnull (pipeline);

  return pipeline;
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

static GstElement *
get_stats_element (GstElement *pipeline)
{
  GstElement *stats;

  stats = gst_bin_get_by_name (GST_BIN (pipeline), "stats");
  g_assert_nonnull (stats);
  return stats;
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
pull_sample (GstAppSink *sink)
{
  return gst_app_sink_try_pull_sample (sink, TEST_TIMEOUT_US);
}

static void
test_mavstats_collects_parsed_frame_stats (void)
{
  GstElement *pipeline;
  GstAppSrc *src;
  GstAppSink *sink;
  GstElement *stats_element;
  GstSample *sample;
  GstStructure *stats = NULL;
  GBytes *frame;
  guint64 frames_total;
  guint64 parsed_frames;
  guint64 frames_v1;
  guint64 frames_v2;
  guint distinct_msgids;
  guint distinct_sysids;
  guint distinct_compids;
  guint last_msgid;
  guint last_sysid;
  guint last_compid;

  pipeline = create_pipeline ();
  src = get_appsrc (pipeline);
  sink = get_appsink (pipeline);
  stats_element = get_stats_element (pipeline);
  start_pipeline (pipeline);

  frame = build_v1_frame (0, 42, 1);
  push_frame (src, frame);
  g_bytes_unref (frame);

  frame = build_v2_frame (512, 7, 100);
  push_frame (src, frame);
  g_bytes_unref (frame);

  sample = pull_sample (sink);
  g_assert_nonnull (sample);
  gst_sample_unref (sample);

  sample = pull_sample (sink);
  g_assert_nonnull (sample);
  gst_sample_unref (sample);

  g_object_get (stats_element, "stats", &stats, NULL);
  g_assert_nonnull (stats);
  g_assert_true (gst_structure_get_uint64 (stats, "frames-total", &frames_total));
  g_assert_true (gst_structure_get_uint64 (stats, "parsed-frames", &parsed_frames));
  g_assert_true (gst_structure_get_uint64 (stats, "mavlink-v1-frames", &frames_v1));
  g_assert_true (gst_structure_get_uint64 (stats, "mavlink-v2-frames", &frames_v2));
  g_assert_true (gst_structure_get_uint (stats, "distinct-msgids", &distinct_msgids));
  g_assert_true (gst_structure_get_uint (stats, "distinct-sysids", &distinct_sysids));
  g_assert_true (gst_structure_get_uint (stats, "distinct-compids", &distinct_compids));
  g_assert_true (gst_structure_get_uint (stats, "last-msgid", &last_msgid));
  g_assert_true (gst_structure_get_uint (stats, "last-sysid", &last_sysid));
  g_assert_true (gst_structure_get_uint (stats, "last-compid", &last_compid));

  g_assert_cmpuint (frames_total, ==, 2);
  g_assert_cmpuint (parsed_frames, ==, 2);
  g_assert_cmpuint (frames_v1, ==, 1);
  g_assert_cmpuint (frames_v2, ==, 1);
  g_assert_cmpuint (distinct_msgids, ==, 2);
  g_assert_cmpuint (distinct_sysids, ==, 2);
  g_assert_cmpuint (distinct_compids, ==, 2);
  g_assert_cmpuint (last_msgid, ==, 512);
  g_assert_cmpuint (last_sysid, ==, 7);
  g_assert_cmpuint (last_compid, ==, 100);

  gst_structure_free (stats);
  gst_object_unref (stats_element);
  gst_object_unref (sink);
  gst_object_unref (src);
  stop_pipeline (pipeline);
}

static void
test_mavstats_tracks_unparsed_frames_without_dropping (void)
{
  GstElement *pipeline;
  GstAppSrc *src;
  GstAppSink *sink;
  GstElement *stats_element;
  GstSample *sample;
  GstStructure *stats = NULL;
  GBytes *frame;
  guint64 frames_total;
  guint64 parsed_frames;
  guint64 unparsed_frames;

  pipeline = create_pipeline ();
  src = get_appsrc (pipeline);
  sink = get_appsink (pipeline);
  stats_element = get_stats_element (pipeline);
  start_pipeline (pipeline);

  frame = build_invalid_frame ();
  push_frame (src, frame);
  g_bytes_unref (frame);

  sample = pull_sample (sink);
  g_assert_nonnull (sample);
  gst_sample_unref (sample);

  g_object_get (stats_element, "stats", &stats, NULL);
  g_assert_nonnull (stats);
  g_assert_true (gst_structure_get_uint64 (stats, "frames-total", &frames_total));
  g_assert_true (gst_structure_get_uint64 (stats, "parsed-frames", &parsed_frames));
  g_assert_true (gst_structure_get_uint64 (stats, "unparsed-frames", &unparsed_frames));

  g_assert_cmpuint (frames_total, ==, 1);
  g_assert_cmpuint (parsed_frames, ==, 0);
  g_assert_cmpuint (unparsed_frames, ==, 1);

  gst_structure_free (stats);
  gst_object_unref (stats_element);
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
  g_assert_nonnull (gst_element_factory_find ("mavstats"));

  g_test_init (&argc, &argv, NULL);

  g_test_add_func (
      "/mavstream/mavstats/collects-parsed-frame-stats",
      test_mavstats_collects_parsed_frame_stats);
  g_test_add_func (
      "/mavstream/mavstats/tracks-unparsed-frames-without-dropping",
      test_mavstats_tracks_unparsed_frames_without_dropping);

  argc = g_test_run ();
  gst_object_unref (plugin);

  return argc;
}