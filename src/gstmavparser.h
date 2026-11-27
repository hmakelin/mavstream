#pragma once

#include <gst/gst.h>

G_BEGIN_DECLS

#define GST_TYPE_MAV_PARSER (gst_mav_parser_get_type())
G_DECLARE_FINAL_TYPE (GstMavParser, gst_mav_parser, GST, MAV_PARSER, GstElement)

GST_ELEMENT_REGISTER_DECLARE (mavparse)

GstElement *gst_mav_parser_new (const gchar *name);

G_END_DECLS