#pragma once

#include <gst/base/gstbasetransform.h>

G_BEGIN_DECLS

#define GST_TYPE_MAV_GIMBAL (gst_mav_gimbal_get_type ())
G_DECLARE_FINAL_TYPE (GstMavGimbal, gst_mav_gimbal, GST, MAV_GIMBAL, GstBaseTransform)

GST_ELEMENT_REGISTER_DECLARE (mavgimbal)

G_END_DECLS
