#pragma once

#include <gst/gst.h>

G_BEGIN_DECLS

#define GST_TYPE_MAV_STATS (gst_mav_stats_get_type())
G_DECLARE_FINAL_TYPE (GstMavStats, gst_mav_stats, GST, MAV_STATS, GstElement)

GST_ELEMENT_REGISTER_DECLARE (mavstats)

G_END_DECLS