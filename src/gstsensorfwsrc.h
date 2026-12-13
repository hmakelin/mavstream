#pragma once

#include <gst/base/gstpushsrc.h>

G_BEGIN_DECLS

#define GST_TYPE_SENSOR_FW_SRC (gst_sensor_fw_src_get_type())
G_DECLARE_FINAL_TYPE (GstSensorFwSrc, gst_sensor_fw_src, GST, SENSOR_FW_SRC, GstPushSrc)
GST_ELEMENT_REGISTER_DECLARE (sensorfwsrc);

G_END_DECLS