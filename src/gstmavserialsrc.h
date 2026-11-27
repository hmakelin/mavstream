#pragma once

#include <gst/base/gstpushsrc.h>

G_BEGIN_DECLS

#define GST_TYPE_MAV_SERIAL_SRC (gst_mav_serial_src_get_type())
G_DECLARE_FINAL_TYPE (
    GstMavSerialSrc,
    gst_mav_serial_src,
    GST,
    MAV_SERIAL_SRC,
    GstPushSrc)

GstElement *gst_mav_serial_src_new (const gchar *name);

G_END_DECLS