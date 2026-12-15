#pragma once

#include <gst/gst.h>

G_BEGIN_DECLS

#define GST_TYPE_MAV_WEATHER (gst_mav_weather_get_type())
G_DECLARE_FINAL_TYPE (GstMavWeather, gst_mav_weather, GST, MAV_WEATHER, GstElement)
GST_ELEMENT_REGISTER_DECLARE (mavweather);

G_END_DECLS