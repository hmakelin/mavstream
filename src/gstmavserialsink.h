#pragma once

#include <gst/base/gstbasesink.h>

G_BEGIN_DECLS

#define GST_TYPE_MAV_SERIAL_SINK (gst_mav_serial_sink_get_type())
G_DECLARE_FINAL_TYPE (
    GstMavSerialSink,
    gst_mav_serial_sink,
    GST,
    MAV_SERIAL_SINK,
    GstBaseSink)

GstElement *gst_mav_serial_sink_new (const gchar *name);

G_END_DECLS