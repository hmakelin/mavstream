#include <gst/app/gstappsrc.h>
#include <gst/app/gstappsink.h>
#include <gst/gst.h>

#include <string.h>

#ifndef MAVSTREAM_PLUGIN_FILE
#error "MAVSTREAM_PLUGIN_FILE must be defined by the build"
#endif

#define TEST_TIMEOUT_US (3 * G_USEC_PER_SEC)

static GstPlugin *
load_mavstream_plugin (void)
{
  GError *error = NULL;
  GstPlugin *plugin = gst_plugin_load_file (MAVSTREAM_PLUGIN_FILE, &error);
  g_assert_no_error (error);
  g_assert_nonnull (plugin);
  return plugin;
}

static GstBuffer *
make_test_frame (guint8 sequence, guint8 sysid, guint8 msgid)
{
  const guint8 bytes[] = {
    0xFE, 1, sequence, sysid, 1, msgid, sequence, 0xAA, 0x55,
  };
  GstBuffer *buffer = gst_buffer_new_allocate (NULL, sizeof (bytes), NULL);
  gst_buffer_fill (buffer, 0, bytes, sizeof (bytes));
  GST_BUFFER_PTS (buffer) = sequence * GST_MSECOND;
  GST_BUFFER_DURATION (buffer) = GST_MSECOND;
  return buffer;
}

static gboolean
matches_frame (GstSample *sample, guint8 sequence, guint8 sysid, guint8 msgid)
{
  const guint8 expected[] = {
    0xFE, 1, sequence, sysid, 1, msgid, sequence, 0xAA, 0x55,
  };
  GstBuffer *buffer = gst_sample_get_buffer (sample);
  GstMapInfo map;
  gboolean matches;

  if (!gst_buffer_map (buffer, &map, GST_MAP_READ)) {
    return FALSE;
  }
  matches = map.size == sizeof (expected)
      && memcmp (map.data, expected, sizeof (expected)) == 0;
  gst_buffer_unmap (buffer, &map);
  return matches;
}

static void
test_two_inputs_merge_without_modifying_frames (void)
{
  GstElement *pipeline = gst_pipeline_new (NULL);
  GstElement *left = gst_element_factory_make ("appsrc", "left");
  GstElement *right = gst_element_factory_make ("appsrc", "right");
  GstElement *mux = gst_element_factory_make ("mavmux", "mux");
  GstElement *sink_element = gst_element_factory_make ("appsink", "sink");
  GstAppSrc *left_src = GST_APP_SRC (left);
  GstAppSrc *right_src = GST_APP_SRC (right);
  GstAppSink *sink = GST_APP_SINK (sink_element);
  GstCaps *caps = gst_caps_new_empty_simple ("application/x-mavlink");
  GstPad *left_src_pad;
  GstPad *right_src_pad;
  GstPad *left_mux_pad;
  GstPad *right_mux_pad;
  gboolean seen[3] = {FALSE, FALSE, FALSE};
  guint index;
  GstBus *bus;
  GstMessage *message;

  g_assert_nonnull (pipeline);
  g_assert_nonnull (left);
  g_assert_nonnull (right);
  g_assert_nonnull (mux);
  g_assert_nonnull (sink_element);
  g_object_set (left_src, "caps", caps, "format", GST_FORMAT_TIME, NULL);
  g_object_set (right_src, "caps", caps, "format", GST_FORMAT_TIME, NULL);
  g_object_set (sink, "sync", FALSE, "async", FALSE, NULL);
  gst_caps_unref (caps);
  gst_bin_add_many (GST_BIN (pipeline), left, right, mux, sink_element, NULL);

  left_mux_pad = gst_element_request_pad_simple (mux, "sink_%u");
  right_mux_pad = gst_element_request_pad_simple (mux, "sink_%u");
  g_assert_nonnull (left_mux_pad);
  g_assert_nonnull (right_mux_pad);
  left_src_pad = gst_element_get_static_pad (left, "src");
  right_src_pad = gst_element_get_static_pad (right, "src");
  g_assert_cmpint (gst_pad_link (left_src_pad, left_mux_pad), ==, GST_PAD_LINK_OK);
  g_assert_cmpint (gst_pad_link (right_src_pad, right_mux_pad), ==, GST_PAD_LINK_OK);
  g_assert_true (gst_element_link (mux, sink_element));

  g_assert_cmpint (
      gst_element_set_state (pipeline, GST_STATE_PLAYING),
      !=,
      GST_STATE_CHANGE_FAILURE);
  g_assert_cmpint (gst_app_src_push_buffer (left_src,
      make_test_frame (1, 11, 42)), ==, GST_FLOW_OK);
  g_assert_cmpint (gst_app_src_push_buffer (right_src,
      make_test_frame (2, 22, 43)), ==, GST_FLOW_OK);
  g_assert_cmpint (gst_app_src_push_buffer (left_src,
      make_test_frame (3, 11, 44)), ==, GST_FLOW_OK);
  g_assert_cmpint (gst_app_src_end_of_stream (left_src), ==, GST_FLOW_OK);
  g_assert_cmpint (gst_app_src_end_of_stream (right_src), ==, GST_FLOW_OK);

  for (index = 0; index < G_N_ELEMENTS (seen); index++) {
    GstSample *sample = gst_app_sink_try_pull_sample (sink, TEST_TIMEOUT_US);
    g_assert_nonnull (sample);
    if (matches_frame (sample, 1, 11, 42)) {
      g_assert_false (seen[0]);
      seen[0] = TRUE;
    } else if (matches_frame (sample, 2, 22, 43)) {
      g_assert_false (seen[1]);
      seen[1] = TRUE;
    } else if (matches_frame (sample, 3, 11, 44)) {
      g_assert_false (seen[2]);
      seen[2] = TRUE;
    } else {
      g_assert_not_reached ();
    }
    gst_sample_unref (sample);
  }
  g_assert_true (seen[0] && seen[1] && seen[2]);

  bus = gst_element_get_bus (pipeline);
  message = gst_bus_timed_pop_filtered (
      bus, TEST_TIMEOUT_US, GST_MESSAGE_EOS | GST_MESSAGE_ERROR);
  g_assert_nonnull (message);
  g_assert_cmpint (GST_MESSAGE_TYPE (message), ==, GST_MESSAGE_EOS);
  gst_message_unref (message);
  gst_object_unref (bus);

  gst_element_set_state (pipeline, GST_STATE_NULL);
  gst_pad_unlink (left_src_pad, left_mux_pad);
  gst_pad_unlink (right_src_pad, right_mux_pad);
  gst_element_release_request_pad (mux, left_mux_pad);
  gst_element_release_request_pad (mux, right_mux_pad);
  gst_object_unref (left_src_pad);
  gst_object_unref (right_src_pad);
  gst_object_unref (left_mux_pad);
  gst_object_unref (right_mux_pad);
  gst_object_unref (pipeline);
}

int
main (int argc, char **argv)
{
  GstPlugin *plugin;

  gst_init (&argc, &argv);
  plugin = load_mavstream_plugin ();
  g_test_init (&argc, &argv, NULL);
  g_test_add_func (
      "/mavstream/mavmux/two-inputs-preserve-frames",
      test_two_inputs_merge_without_modifying_frames);
  const gint result = g_test_run ();
  gst_object_unref (plugin);
  return result;
}