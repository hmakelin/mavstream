#include "gstmavframeparser.h"

#include <gst/gst.h>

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

static GstBuffer *
buffer_from_bytes (GBytes *bytes, gsize offset, gsize size)
{
  GstBuffer *buffer;
  gconstpointer data;
  gsize total_size;

  data = g_bytes_get_data (bytes, &total_size);
  g_assert_cmpuint (offset + size, <=, total_size);

  buffer = gst_buffer_new_allocate (NULL, size, NULL);
  gst_buffer_fill (buffer, 0, ((const guint8 *) data) + offset, size);

  return buffer;
}

static void
assert_need_more_data (GstMavFrameParser *parser)
{
  GstBuffer *frame = NULL;
  guint32 msgid = 0;
  guint8 version = 0;
  guint dropped = 0;
  gchar *reason = NULL;

  g_assert_cmpint (
      gst_mav_frame_parser_next (
          parser,
          &frame,
          &msgid,
          &version,
          &dropped,
          &reason),
      ==,
      GST_MAV_FRAME_PARSER_NEED_MORE_DATA);
  g_assert_null (frame);
  g_assert_null (reason);
}

static GstBuffer *
pop_one_frame (GstMavFrameParser *parser, guint32 expected_msgid)
{
  GstBuffer *frame = NULL;
  guint32 msgid = 0;
  guint8 version = 0;
  guint dropped = 0;
  gchar *reason = NULL;

  g_assert_cmpint (
      gst_mav_frame_parser_next (
          parser,
          &frame,
          &msgid,
          &version,
          &dropped,
          &reason),
      ==,
      GST_MAV_FRAME_PARSER_HAVE_FRAME);
  g_assert_nonnull (frame);
  g_assert_cmpuint (version, ==, 1);
  g_assert_cmpuint (msgid, ==, expected_msgid);
  g_assert_cmpuint (dropped, ==, 0);
  g_assert_null (reason);

  return frame;
}

static void
test_parser_accepts_split_frame (void)
{
  GstMavFrameParser *parser;
  GBytes *packet;
  GstBuffer *frame;

  parser = gst_mav_frame_parser_new ();
  packet = build_heartbeat_v1_packet ();

  gst_mav_frame_parser_push_buffer (parser, buffer_from_bytes (packet, 0, 5));
  assert_need_more_data (parser);

  gst_mav_frame_parser_push_buffer (parser, buffer_from_bytes (packet, 5, 12));
  frame = pop_one_frame (parser, 0);
  g_assert_cmpuint (gst_buffer_get_size (frame), ==, 17);

  gst_buffer_unref (frame);
  g_bytes_unref (packet);
  gst_mav_frame_parser_free (parser);
}

static void
test_parser_emits_packed_frames (void)
{
  GstMavFrameParser *parser;
  GBytes *packet;
  GByteArray *packed;
  GstBuffer *frame;
  GstBuffer *input;

  parser = gst_mav_frame_parser_new ();
  packet = build_heartbeat_v1_packet ();
  packed = g_byte_array_new ();
  g_byte_array_append (packed, g_bytes_get_data (packet, NULL), 17);
  g_byte_array_append (packed, g_bytes_get_data (packet, NULL), 17);

  input = gst_buffer_new_memdup (packed->data, packed->len);
  GST_BUFFER_PTS (input) = 123 * GST_MSECOND;
  GST_BUFFER_DTS (input) = 120 * GST_MSECOND;
  gst_mav_frame_parser_push_buffer (parser, input);
  gst_buffer_unref (input);

  frame = pop_one_frame (parser, 0);
  g_assert_cmpuint (GST_BUFFER_PTS (frame), ==, 123 * GST_MSECOND);
  g_assert_cmpuint (GST_BUFFER_DTS (frame), ==, 120 * GST_MSECOND);
  gst_buffer_unref (frame);
  frame = pop_one_frame (parser, 0);
  g_assert_cmpuint (GST_BUFFER_PTS (frame), ==, 123 * GST_MSECOND);
  g_assert_cmpuint (GST_BUFFER_DTS (frame), ==, 120 * GST_MSECOND);
  gst_buffer_unref (frame);
  assert_need_more_data (parser);

  g_byte_array_unref (packed);
  g_bytes_unref (packet);
  gst_mav_frame_parser_free (parser);
}

static void
test_parser_timestamp_for_split_frame (void)
{
  GstMavFrameParser *parser = gst_mav_frame_parser_new ();
  GBytes *packet = build_heartbeat_v1_packet ();
  GstBuffer *first = buffer_from_bytes (packet, 0, 5);
  GstBuffer *second = buffer_from_bytes (packet, 5, 12);
  GstBuffer *frame;

  GST_BUFFER_PTS (first) = GST_SECOND;
  GST_BUFFER_PTS (second) = 2 * GST_SECOND;
  gst_mav_frame_parser_push_buffer (parser, first);
  gst_buffer_unref (first);
  gst_mav_frame_parser_push_buffer (parser, second);
  gst_buffer_unref (second);
  frame = pop_one_frame (parser, 0);
  g_assert_cmpuint (GST_BUFFER_PTS (frame), ==, GST_SECOND);
  gst_buffer_unref (frame);
  g_bytes_unref (packet);
  gst_mav_frame_parser_free (parser);
}

static void
test_parser_recovers_after_garbage_prefix (void)
{
  GstMavFrameParser *parser;
  GBytes *packet;
  GByteArray *payload;
  GstBuffer *frame = NULL;
  guint32 msgid = 0;
  guint8 version = 0;
  guint dropped = 0;
  gchar *reason = NULL;

  parser = gst_mav_frame_parser_new ();
  packet = build_heartbeat_v1_packet ();
  payload = g_byte_array_new ();
  g_byte_array_append (payload, (const guint8 *) "xyz", 3);
  g_byte_array_append (payload, g_bytes_get_data (packet, NULL), 17);

  gst_mav_frame_parser_push_buffer (
      parser,
      gst_buffer_new_memdup (payload->data, payload->len));

  g_assert_cmpint (
      gst_mav_frame_parser_next (
          parser,
          &frame,
          &msgid,
          &version,
          &dropped,
          &reason),
      ==,
      GST_MAV_FRAME_PARSER_DROPPED_BYTES);
  g_assert_cmpuint (dropped, ==, 3);
  g_assert_null (frame);
  g_assert_nonnull (reason);
  g_free (reason);

  frame = pop_one_frame (parser, 0);
  gst_buffer_unref (frame);
  assert_need_more_data (parser);

  g_byte_array_unref (payload);
  g_bytes_unref (packet);
  gst_mav_frame_parser_free (parser);
}

int
main (int argc, char **argv)
{
  gst_init (&argc, &argv);
  g_test_init (&argc, &argv, NULL);

  g_test_add_func (
      "/mavstream/mavframeparser/split-frame",
      test_parser_accepts_split_frame);
  g_test_add_func (
      "/mavstream/mavframeparser/packed-frames",
      test_parser_emits_packed_frames);
  g_test_add_func (
      "/mavstream/mavframeparser/split-frame-timestamp",
      test_parser_timestamp_for_split_frame);
  g_test_add_func (
      "/mavstream/mavframeparser/garbage-prefix",
      test_parser_recovers_after_garbage_prefix);

  return g_test_run ();
}