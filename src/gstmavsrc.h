#pragma once

#include <gst/gst.h>

G_BEGIN_DECLS

typedef enum {
	GST_MAV_SRC_TRANSPORT_UDP = 0,
	GST_MAV_SRC_TRANSPORT_TCP_CLIENT,
	GST_MAV_SRC_TRANSPORT_TCP_SERVER,
	GST_MAV_SRC_TRANSPORT_SERIAL,
} GstMavSrcTransport;

#define GST_TYPE_MAV_SRC_TRANSPORT (gst_mav_src_transport_get_type())
GType gst_mav_src_transport_get_type (void);

#define GST_TYPE_MAV_SRC (gst_mav_src_get_type())
G_DECLARE_FINAL_TYPE (GstMavSrc, gst_mav_src, GST, MAV_SRC, GstBin)

GST_ELEMENT_REGISTER_DECLARE (mavsrc)

G_END_DECLS
