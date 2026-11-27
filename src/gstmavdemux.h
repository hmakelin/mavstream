#pragma once

#include <gst/gst.h>

G_BEGIN_DECLS

typedef enum {
  GST_MAV_DEMUX_SPLIT_BY_MSGID = 0,
  GST_MAV_DEMUX_SPLIT_BY_SYSID,
  GST_MAV_DEMUX_SPLIT_BY_COMPID,
} GstMavDemuxSplitBy;

#define GST_TYPE_MAV_DEMUX_SPLIT_BY (gst_mav_demux_split_by_get_type())
GType gst_mav_demux_split_by_get_type (void);

#define GST_TYPE_MAV_DEMUX (gst_mav_demux_get_type())
G_DECLARE_FINAL_TYPE (GstMavDemux, gst_mav_demux, GST, MAV_DEMUX, GstElement)

GST_ELEMENT_REGISTER_DECLARE (mavdemux)

G_END_DECLS