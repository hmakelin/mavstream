#pragma once

#include <gst/gst.h>

G_BEGIN_DECLS

typedef enum {
  GST_MAV_SINK_TRANSPORT_UDP = 0,
  GST_MAV_SINK_TRANSPORT_TCP,
  GST_MAV_SINK_TRANSPORT_TCP_SERVER,
  GST_MAV_SINK_TRANSPORT_SERIAL,
} GstMavSinkTransport;

#define GST_TYPE_MAV_SINK_TRANSPORT (gst_mav_sink_transport_get_type())
GType gst_mav_sink_transport_get_type (void);

#define GST_TYPE_MAV_SINK (gst_mav_sink_get_type())
G_DECLARE_FINAL_TYPE (GstMavSink, gst_mav_sink, GST, MAV_SINK, GstBin)

GST_ELEMENT_REGISTER_DECLARE (mavsink)

G_END_DECLS