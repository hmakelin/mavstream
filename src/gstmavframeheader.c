#include "gstmavframeheader.h"

gboolean
gst_mav_frame_header_parse (GstBuffer *buffer, GstMavFrameHeader *header)
{
  GstMapInfo map;
  const guint8 *data;

  g_return_val_if_fail (header != NULL, FALSE);

  if (!gst_buffer_map (buffer, &map, GST_MAP_READ)) {
    return FALSE;
  }

  data = map.data;
  if (map.size >= 6 && data[0] == 0xFE) {
    header->version = 1;
    header->msgid = data[5];
    header->sysid = data[3];
    header->compid = data[4];
    gst_buffer_unmap (buffer, &map);
    return TRUE;
  }

  if (map.size >= 10 && data[0] == 0xFD) {
    header->version = 2;
    header->msgid = ((guint32) data[7])
        | ((guint32) data[8] << 8)
        | ((guint32) data[9] << 16);
    header->sysid = data[4];
    header->compid = data[5];
    gst_buffer_unmap (buffer, &map);
    return TRUE;
  }

  gst_buffer_unmap (buffer, &map);
  return FALSE;
}