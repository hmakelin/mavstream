#pragma once

#include <gst/base/gstpushsrc.h>

G_BEGIN_DECLS

#define GST_TYPE_GEOCLUE_SRC (gst_geoclue_src_get_type())
G_DECLARE_FINAL_TYPE (GstGeoclueSrc, gst_geoclue_src, GST, GEOCLUE_SRC, GstPushSrc)
GST_ELEMENT_REGISTER_DECLARE (geocluesrc);

G_END_DECLS