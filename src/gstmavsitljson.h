#pragma once

#include <gst/base/gstbasesink.h>

G_BEGIN_DECLS

#define GST_TYPE_MAV_SITL_JSON (gst_mav_sitl_json_get_type())
G_DECLARE_FINAL_TYPE (GstMavSitlJson, gst_mav_sitl_json, GST,
    MAV_SITL_JSON, GstBaseSink)

GST_ELEMENT_REGISTER_DECLARE (mavsitljson);
GstElement *gst_mav_sitl_json_new (const gchar *name);

G_END_DECLS