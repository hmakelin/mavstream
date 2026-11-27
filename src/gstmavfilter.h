#pragma once

#include <gst/gst.h>

G_BEGIN_DECLS

#define GST_TYPE_MAV_FILTER (gst_mav_filter_get_type())
G_DECLARE_FINAL_TYPE (GstMavFilter, gst_mav_filter, GST, MAV_FILTER, GstElement)

GST_ELEMENT_REGISTER_DECLARE (mavfilter)

G_END_DECLS
