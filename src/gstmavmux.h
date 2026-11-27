#pragma once

#include <gst/gst.h>

G_BEGIN_DECLS

#define GST_TYPE_MAV_MUX (gst_mav_mux_get_type ())
G_DECLARE_FINAL_TYPE (GstMavMux, gst_mav_mux, GST, MAV_MUX, GstElement)

GST_ELEMENT_REGISTER_DECLARE (mavmux)

G_END_DECLS