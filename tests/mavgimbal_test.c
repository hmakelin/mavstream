#include <gst/app/gstappsink.h>
#include <gst/app/gstappsrc.h>
#include <gst/gst.h>

#include <math.h>
#include <string.h>

#ifndef MAVSTREAM_PLUGIN_FILE
#error "MAVSTREAM_PLUGIN_FILE must be defined by the build"
#endif

typedef struct {
  GstElement *pipeline;
  GstElement *gimbal;
  GstAppSrc *video;
  GstAppSrc *telemetry;
  GstAppSink *sink;
  GstPad *attitude;
} Fixture;

static void
setup (Fixture *f, gconstpointer unused)
{
  GError *error = NULL;
  const gchar *linked = unused;
  gchar *description = g_strdup_printf (
      "appsrc name=video format=time caps=video/x-raw,format=GRAY8,width=8,height=8,framerate=1/1 "
      "! mavgimbal name=gimbal camera-mount-yaw-deg=90 ! "
      "appsink name=sink sync=false async=false %s",
      linked ? "appsrc name=telemetry format=time ! mavparse ! mavfilter allow-msgids=30 ! gimbal.attitude" : "");
  f->pipeline = gst_parse_launch (description, &error);
  g_free (description);
  g_assert_no_error (error);
  g_assert_nonnull (f->pipeline);
  f->gimbal = gst_bin_get_by_name (GST_BIN (f->pipeline), "gimbal");
  f->video = GST_APP_SRC (gst_bin_get_by_name (GST_BIN (f->pipeline), "video"));
  f->sink = GST_APP_SINK (gst_bin_get_by_name (GST_BIN (f->pipeline), "sink"));
  f->attitude = gst_element_get_static_pad (f->gimbal, "attitude");
  if (linked)
    f->telemetry = GST_APP_SRC (gst_bin_get_by_name (GST_BIN (f->pipeline), "telemetry"));
  g_assert_nonnull (f->attitude);
  g_assert_cmpint (gst_element_set_state (f->pipeline, GST_STATE_PLAYING), !=, GST_STATE_CHANGE_FAILURE);
  g_assert_cmpint (gst_element_get_state (f->pipeline, NULL, NULL, GST_SECOND), ==, GST_STATE_CHANGE_SUCCESS);
  if (!linked) {
    g_assert_true (gst_pad_send_event (f->attitude, gst_event_new_stream_start ("test-attitude")));
    GstCaps *caps = gst_caps_new_empty_simple ("application/x-mavlink");
    g_assert_true (gst_pad_send_event (f->attitude, gst_event_new_caps (caps)));
    gst_caps_unref (caps);
    GstSegment segment;
    gst_segment_init (&segment, GST_FORMAT_TIME);
    g_assert_true (gst_pad_send_event (f->attitude, gst_event_new_segment (&segment)));
  }
}

static void
teardown (Fixture *f, gconstpointer unused)
{
  (void) unused;
  gst_element_set_state (f->pipeline, GST_STATE_NULL);
  gst_object_unref (f->attitude);
  if (f->telemetry)
    gst_object_unref (f->telemetry);
  gst_object_unref (f->sink);
  gst_object_unref (f->video);
  gst_object_unref (f->gimbal);
  gst_object_unref (f->pipeline);
}

static void
write_float (guint8 *data, gfloat value)
{
  guint32 bits;
  memcpy (&bits, &value, sizeof (bits));
  bits = GUINT32_TO_LE (bits);
  memcpy (data, &bits, sizeof (bits));
}

static void
send_attitude (Fixture *f, guint version, guint id, float roll, float pitch, float yaw)
{
  guint8 frame[64] = {0};
  const guint header = version == 1 ? 6 : 10;
  const guint length = id == 31 ? 32 : 28;
  frame[0] = version == 1 ? 0xfe : 0xfd;
  frame[1] = length;
  frame[version == 1 ? 5 : 7] = id;
  if (id == 31) {
    write_float (frame + header + 4, cosf (yaw / 2));
    write_float (frame + header + 16, sinf (yaw / 2));
  } else {
    write_float (frame + header + 4, roll);
    write_float (frame + header + 8, pitch);
    write_float (frame + header + 12, yaw);
  }
  if (f->telemetry) {
    guint16 crc = 0xffff;
    for (guint i = 1; i < header + length; i++) {
      guint8 tmp = frame[i] ^ (crc & 0xff);
      tmp ^= tmp << 4;
      crc = (crc >> 8) ^ ((guint16) tmp << 8) ^ ((guint16) tmp << 3) ^ (tmp >> 4);
    }
    guint8 tmp = 39 ^ (crc & 0xff);
    tmp ^= tmp << 4;
    crc = (crc >> 8) ^ ((guint16) tmp << 8) ^ ((guint16) tmp << 3) ^ (tmp >> 4);
    frame[header + length] = crc & 0xff;
    frame[header + length + 1] = crc >> 8;
  }
  GstBuffer *buffer = gst_buffer_new_allocate (NULL, header + length + 2, NULL);
  gst_buffer_fill (buffer, 0, frame, header + length + 2);
  if (f->telemetry)
    g_assert_cmpint (gst_app_src_push_buffer (f->telemetry, buffer), ==, GST_FLOW_OK);
  else
    g_assert_cmpint (gst_pad_chain (f->attitude, buffer), ==, GST_FLOW_OK);
}

static gboolean
frame_matches (Fixture *f, guint x, guint y)
{
  guint8 image[64] = {0};
  GstMapInfo map;
  image[3 * 8 + 2] = 255;
  GstBuffer *buffer = gst_buffer_new_allocate (NULL, sizeof (image), NULL);
  gst_buffer_fill (buffer, 0, image, sizeof (image));
  GST_BUFFER_PTS (buffer) = 123 * GST_MSECOND;
  g_assert_cmpint (gst_app_src_push_buffer (f->video, buffer), ==, GST_FLOW_OK);
  GstSample *sample = gst_app_sink_try_pull_sample (f->sink, 2 * GST_SECOND);
  g_assert_nonnull (sample);
  buffer = gst_sample_get_buffer (sample);
  g_assert_cmpuint (GST_BUFFER_PTS (buffer), ==, 123 * GST_MSECOND);
  g_assert_true (gst_buffer_map (buffer, &map, GST_MAP_READ));
  g_assert_cmpuint (map.size, >=, sizeof (image));
  gboolean matches = map.data[y * 8 + x] == 255;
  gst_buffer_unmap (buffer, &map);
  gst_sample_unref (sample);
  return matches;
}

static void
check_frame (Fixture *f, guint x, guint y)
{
  g_assert_true (frame_matches (f, x, y));
}

static void
test_linked_telemetry (Fixture *f, gconstpointer unused)
{
  (void) unused;
  check_frame (f, 2, 3);
  send_attitude (f, 1, 30, 0, 0, G_PI_2);
  for (guint i = 0; i < 100; i++) {
    if (frame_matches (f, 5, 2))
      return;
    g_usleep (10000);
  }
  g_error ("Timed out waiting for parsed MAVLink attitude to affect video");
}

static void
test_attitude (Fixture *f, gconstpointer unused)
{
  (void) unused;
  check_frame (f, 2, 3);
  send_attitude (f, 1, 30, 0, 0, 0);
  check_frame (f, 2, 3);
  send_attitude (f, 2, 30, 0, 0, G_PI_2);
  check_frame (f, 5, 2);
  send_attitude (f, 1, 0, 0, 0, 0);
  check_frame (f, 5, 2);
  send_attitude (f, 2, 30, NAN, 0, 0);
  check_frame (f, 5, 2);
  send_attitude (f, 2, 31, 0, 0, 0);
  check_frame (f, 2, 3);
  g_assert_true (gst_pad_send_event (f->attitude, gst_event_new_eos ()));
  check_frame (f, 2, 3);
}

int
main (int argc, char **argv)
{
  GError *error = NULL;
  gst_init (&argc, &argv);
  GstPlugin *plugin = gst_plugin_load_file (MAVSTREAM_PLUGIN_FILE, &error);
  g_assert_no_error (error);
  g_assert_nonnull (plugin);
  g_test_init (&argc, &argv, NULL);
  g_test_add ("/mavstream/mavgimbal/attitude", Fixture, NULL, setup, test_attitude, teardown);
  g_test_add ("/mavstream/mavgimbal/linked-telemetry", Fixture, "linked", setup, test_linked_telemetry, teardown);
  int result = g_test_run ();
  gst_object_unref (plugin);
  return result;
}
