#pragma once

#include <gst/gst.h>

G_BEGIN_DECLS

typedef struct {
  guint8 version;
  guint32 msgid;
  guint8 sysid;
  guint8 compid;
} GstMavFrameHeader;

gboolean gst_mav_frame_header_parse (
    GstBuffer *buffer,
    GstMavFrameHeader *header);

G_END_DECLS