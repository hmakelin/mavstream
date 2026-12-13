#pragma once

#include <gst/gst.h>

G_BEGIN_DECLS

#define GST_TYPE_MAV_MADGWICK (gst_mav_madgwick_get_type())
G_DECLARE_FINAL_TYPE (GstMavMadgwick, gst_mav_madgwick, GST, MAV_MADGWICK, GstElement)
GST_ELEMENT_REGISTER_DECLARE (mavmadgwick);

G_END_DECLS