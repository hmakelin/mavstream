#pragma once

#include <gst/gst.h>

G_BEGIN_DECLS

typedef struct _GstMavFrameParser GstMavFrameParser;

guint16 gst_mav_frame_parser_crc_accumulate (guint16 crc, guint8 value);
guint16 gst_mav_frame_parser_crc_calculate (const guint8 *data, gsize size);
gboolean gst_mav_frame_parser_lookup_crc_extra (guint32 msgid, guint8 *crc_extra);

typedef enum {
  GST_MAV_FRAME_PARSER_NEED_MORE_DATA = 0,
  GST_MAV_FRAME_PARSER_HAVE_FRAME,
  GST_MAV_FRAME_PARSER_DROPPED_BYTES,
} GstMavFrameParserResult;

GstMavFrameParser *gst_mav_frame_parser_new (void);
void gst_mav_frame_parser_free (GstMavFrameParser *parser);
void gst_mav_frame_parser_reset (GstMavFrameParser *parser);
void gst_mav_frame_parser_push_buffer (
    GstMavFrameParser *parser,
    GstBuffer *buffer);
GstMavFrameParserResult gst_mav_frame_parser_next (
    GstMavFrameParser *parser,
    GstBuffer **out_buffer,
    guint32 *out_msgid,
    guint8 *out_version,
    guint *out_dropped_bytes,
    gchar **out_reason);

G_END_DECLS