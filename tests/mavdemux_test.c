#include <gst/app/gstappsink.h>
#include <gst/app/gstappsrc.h>
#include <gst/gst.h>

#include "gstmavdemux.h"

#ifndef MAVSTREAM_PLUGIN_FILE
#error "MAVSTREAM_PLUGIN_FILE must be defined by the build"
#endif

#define TEST_TIMEOUT_US (2 * G_USEC_PER_SEC)

typedef struct {
  const gchar *pad_name;
  GstElement *sink;
} ExpectedPadLink;

typedef struct {
  ExpectedPadLink *links;
  guint n_links;
} DemuxPadLinkContext;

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
make_sink (const gchar *name)
{
  GstElement *sink;

  sink = gst_element_factory_make ("appsink", name);
  g_assert_nonnull (sink);
  g_object_set (
      sink,
      "emit-signals",
      FALSE,
      "sync",
      FALSE,
      "async",
      FALSE,
      "max-buffers",
      8,
      "drop",
      FALSE,
      NULL);

  return sink;
}

static void
demux_pad_added_cb (GstElement *demux, GstPad *new_pad, gpointer user_data)
{
  DemuxPadLinkContext *context = user_data;
  gchar *pad_name;
  guint index;

  (void) demux;

  pad_name = gst_pad_get_name (new_pad);
  for (index = 0; index < context->n_links; index++) {
    GstPad *sinkpad;

    if (g_strcmp0 (pad_name, context->links[index].pad_name) != 0) {
      continue;
    }

    sinkpad = gst_element_get_static_pad (context->links[index].sink, "sink");
    if (!gst_pad_is_linked (sinkpad)) {
      g_assert_cmpint (gst_pad_link (new_pad, sinkpad), ==, GST_PAD_LINK_OK);
    }
    gst_object_unref (sinkpad);
    break;
  }

  g_free (pad_name);
}

static GstElement *
create_pipeline (
    GstMavDemuxSplitBy split_by,
    DemuxPadLinkContext *context,
    GstAppSrc **appsrc_out)
{
  GstElement *pipeline;
  GstElement *src;
  GstElement *demux;
  GstCaps *caps;
  guint index;

  pipeline = gst_pipeline_new (NULL);
  g_assert_nonnull (pipeline);

  src = gst_element_factory_make ("appsrc", "src");
  demux = gst_element_factory_make ("mavdemux", "demux");
  g_assert_nonnull (src);
  g_assert_nonnull (demux);

  caps = gst_caps_new_empty_simple ("application/x-mavlink");
  g_object_set (
      src,
      "caps",
      caps,
      "format",
      GST_FORMAT_TIME,
      NULL);
  g_object_set (demux, "split-by", split_by, NULL);
  gst_caps_unref (caps);

  gst_bin_add (GST_BIN (pipeline), src);
  gst_bin_add (GST_BIN (pipeline), demux);
  for (index = 0; index < context->n_links; index++) {
    gst_bin_add (GST_BIN (pipeline), context->links[index].sink);
  }

  g_assert_true (gst_element_link (src, demux));
  g_signal_connect (demux, "pad-added", G_CALLBACK (demux_pad_added_cb), context);

  *appsrc_out = GST_APP_SRC (src);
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
pull_sample (GstElement *sink)
{
  return gst_app_sink_try_pull_sample (GST_APP_SINK (sink), TEST_TIMEOUT_US);
}

static void
test_mavdemux_split_by_sysid_routes_frames (void)
{
  GstElement *sink_one;
  GstElement *sink_two;
  ExpectedPadLink links[] = {
    {"src_sysid_1", NULL},
    {"src_sysid_42", NULL},
  };
  DemuxPadLinkContext context = {links, G_N_ELEMENTS (links)};
  GstElement *pipeline;
  GstAppSrc *src;
  GstSample *sample;
  GBytes *frame;

  sink_one = make_sink ("sink-one");
  sink_two = make_sink ("sink-two");
  links[0].sink = sink_one;
  links[1].sink = sink_two;

  pipeline = create_pipeline (GST_MAV_DEMUX_SPLIT_BY_SYSID, &context, &src);
  start_pipeline (pipeline);

  frame = build_v1_frame (0, 1, 10);
  push_frame (src, frame);
  g_bytes_unref (frame);

  frame = build_v1_frame (0, 42, 10);
  push_frame (src, frame);
  g_bytes_unref (frame);

  sample = pull_sample (sink_one);
  g_assert_nonnull (sample);
  gst_sample_unref (sample);

  sample = pull_sample (sink_two);
  g_assert_nonnull (sample);
  gst_sample_unref (sample);

  stop_pipeline (pipeline);
}

static void
test_mavdemux_split_by_msgid_routes_frames (void)
{
  GstElement *sink_zero;
  GstElement *sink_heartbeat;
  ExpectedPadLink links[] = {
    {"src_msgid_0", NULL},
    {"src_msgid_512", NULL},
  };
  DemuxPadLinkContext context = {links, G_N_ELEMENTS (links)};
  GstElement *pipeline;
  GstAppSrc *src;
  GstSample *sample;
  GBytes *frame;

  sink_zero = make_sink ("sink-zero");
  sink_heartbeat = make_sink ("sink-heartbeat");
  links[0].sink = sink_zero;
  links[1].sink = sink_heartbeat;

  pipeline = create_pipeline (GST_MAV_DEMUX_SPLIT_BY_MSGID, &context, &src);
  start_pipeline (pipeline);

  frame = build_v1_frame (0, 1, 1);
  push_frame (src, frame);
  g_bytes_unref (frame);

  frame = build_v2_frame (512, 1, 1);
  push_frame (src, frame);
  g_bytes_unref (frame);

  sample = pull_sample (sink_zero);
  g_assert_nonnull (sample);
  gst_sample_unref (sample);

  sample = pull_sample (sink_heartbeat);
  g_assert_nonnull (sample);
  gst_sample_unref (sample);

  stop_pipeline (pipeline);
}

static void
test_mavdemux_split_by_compid_routes_frames (void)
{
  GstElement *sink_autopilot;
  GstElement *sink_camera;
  ExpectedPadLink links[] = {
    {"src_compid_1", NULL},
    {"src_compid_100", NULL},
  };
  DemuxPadLinkContext context = {links, G_N_ELEMENTS (links)};
  GstElement *pipeline;
  GstAppSrc *src;
  GstSample *sample;
  GBytes *frame;

  sink_autopilot = make_sink ("sink-autopilot");
  sink_camera = make_sink ("sink-camera");
  links[0].sink = sink_autopilot;
  links[1].sink = sink_camera;

  pipeline = create_pipeline (GST_MAV_DEMUX_SPLIT_BY_COMPID, &context, &src);
  start_pipeline (pipeline);

  frame = build_v1_frame (0, 1, 1);
  push_frame (src, frame);
  g_bytes_unref (frame);

  frame = build_v1_frame (0, 1, 100);
  push_frame (src, frame);
  g_bytes_unref (frame);

  sample = pull_sample (sink_autopilot);
  g_assert_nonnull (sample);
  gst_sample_unref (sample);

  sample = pull_sample (sink_camera);
  g_assert_nonnull (sample);
  gst_sample_unref (sample);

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
  g_assert_nonnull (gst_element_factory_find ("mavdemux"));

  g_test_init (&argc, &argv, NULL);

  g_test_add_func (
      "/mavstream/mavdemux/split-by-sysid",
      test_mavdemux_split_by_sysid_routes_frames);
  g_test_add_func (
      "/mavstream/mavdemux/split-by-msgid",
      test_mavdemux_split_by_msgid_routes_frames);
  g_test_add_func (
      "/mavstream/mavdemux/split-by-compid",
      test_mavdemux_split_by_compid_routes_frames);

  argc = g_test_run ();
  gst_object_unref (plugin);

  return argc;
}