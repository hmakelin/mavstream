#include "gstmavgimbal.h"

#include "gstmavframeheader.h"

#include <gst/video/video.h>
#include <opencv2/imgproc.hpp>

#include <cmath>
#include <cstring>

struct _GstMavGimbal {
  GstBaseTransform parent;
  GstPad *attitude_pad;
  GMutex lock;
  gdouble rotation[9];
  gboolean have_attitude;
  gdouble fx, fy, cx, cy;
  gdouble mount_roll, mount_pitch, mount_yaw;
};

G_DEFINE_TYPE (GstMavGimbal, gst_mav_gimbal, GST_TYPE_BASE_TRANSFORM)
GST_ELEMENT_REGISTER_DEFINE (mavgimbal, "mavgimbal", GST_RANK_NONE,
    GST_TYPE_MAV_GIMBAL)

enum {
  PROP_0, PROP_FX, PROP_FY, PROP_CX, PROP_CY,
  PROP_MOUNT_ROLL, PROP_MOUNT_PITCH, PROP_MOUNT_YAW,
};

static GstStaticPadTemplate video_sink_template = GST_STATIC_PAD_TEMPLATE (
    "sink", GST_PAD_SINK, GST_PAD_ALWAYS,
    GST_STATIC_CAPS ("video/x-raw, format=(string){ GRAY8, BGR, RGB, BGRA, RGBA }"));
static GstStaticPadTemplate video_src_template = GST_STATIC_PAD_TEMPLATE (
    "src", GST_PAD_SRC, GST_PAD_ALWAYS,
    GST_STATIC_CAPS ("video/x-raw, format=(string){ GRAY8, BGR, RGB, BGRA, RGBA }"));
static GstStaticPadTemplate attitude_template = GST_STATIC_PAD_TEMPLATE (
    "attitude", GST_PAD_SINK, GST_PAD_ALWAYS,
    GST_STATIC_CAPS ("application/x-mavlink"));

static cv::Matx33d
euler_rotation (double roll, double pitch, double yaw)
{
  const double cr = std::cos (roll), sr = std::sin (roll);
  const double cp = std::cos (pitch), sp = std::sin (pitch);
  const double cy = std::cos (yaw), sy = std::sin (yaw);
  return {cp * cy, sr * sp * cy - cr * sy, cr * sp * cy + sr * sy,
          cp * sy, sr * sp * sy + cr * cy, cr * sp * sy - sr * cy,
          -sp, sr * cp, cr * cp};
}

static gboolean
quaternion_rotation (double w, double x, double y, double z, cv::Matx33d &rotation)
{
  const double norm = std::sqrt (w * w + x * x + y * y + z * z);
  if (!std::isfinite (norm) || norm <= 0.0)
    return FALSE;
  w /= norm;
  x /= norm;
  y /= norm;
  z /= norm;
  rotation = {1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w),
              2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w),
              2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)};
  return TRUE;
}

static float
read_float_le (const guint8 *payload, gsize length, gsize offset)
{
  guint32 bits = 0;
  guint8 bytes[4] = {0, 0, 0, 0};
  float result;
  if (offset < length)
    std::memcpy (bytes, payload + offset, MIN (sizeof (bytes), length - offset));
  std::memcpy (&bits, bytes, sizeof (bits));
  bits = GUINT32_FROM_LE (bits);
  std::memcpy (&result, &bits, sizeof (result));
  return result;
}

static void
clear_attitude (GstMavGimbal *self)
{
  g_mutex_lock (&self->lock);
  self->have_attitude = FALSE;
  g_mutex_unlock (&self->lock);
}

static GstFlowReturn
attitude_chain (GstPad *, GstObject *parent, GstBuffer *buffer)
{
  GstMavGimbal *self = GST_MAV_GIMBAL (parent);
  GstMavFrameHeader header = {};
  GstMapInfo map;
  cv::Matx33d rotation;
  gboolean valid = FALSE;

  if (!gst_mav_frame_header_parse (buffer, &header) ||
      !gst_buffer_map (buffer, &map, GST_MAP_READ)) {
    GST_WARNING_OBJECT (self, "Ignoring invalid MAVLink buffer");
    gst_buffer_unref (buffer);
    return GST_FLOW_OK;
  }

  const gsize header_size = header.version == 1 ? 6 : 10;
  const gsize payload_size = map.data[1];
  const gsize signature_size = header.version == 2 && (map.data[2] & 1) ? 13 : 0;
  const gsize expected = header_size + payload_size + 2 + signature_size;
  if (map.size != expected ||
      (header.version == 1 && header.msgid == 30 && payload_size < 28) ||
      (header.version == 1 && header.msgid == 31 && payload_size < 32)) {
    GST_WARNING_OBJECT (self, "Ignoring truncated or invalid MAVLink frame");
  } else if (header.msgid == 30) {
    const guint8 *payload = map.data + header_size;
    const float roll = read_float_le (payload, payload_size, 4);
    const float pitch = read_float_le (payload, payload_size, 8);
    const float yaw = read_float_le (payload, payload_size, 12);
    if (std::isfinite (roll) && std::isfinite (pitch) && std::isfinite (yaw)) {
      rotation = euler_rotation (roll, pitch, yaw);
      valid = TRUE;
    } else {
      GST_WARNING_OBJECT (self, "Ignoring non-finite ATTITUDE");
    }
  } else if (header.msgid == 31) {
    const guint8 *payload = map.data + header_size;
    valid = quaternion_rotation (read_float_le (payload, payload_size, 4),
        read_float_le (payload, payload_size, 8),
        read_float_le (payload, payload_size, 12),
        read_float_le (payload, payload_size, 16), rotation);
    if (!valid)
      GST_WARNING_OBJECT (self, "Ignoring invalid ATTITUDE_QUATERNION");
  } else {
    GST_LOG_OBJECT (self, "Ignoring MAVLink message %u", header.msgid);
  }
  gst_buffer_unmap (buffer, &map);
  gst_buffer_unref (buffer);

  if (valid) {
    g_mutex_lock (&self->lock);
    std::memcpy (self->rotation, rotation.val, sizeof (self->rotation));
    self->have_attitude = TRUE;
    g_mutex_unlock (&self->lock);
  }
  return GST_FLOW_OK;
}

static gboolean
attitude_event (GstPad *, GstObject *parent, GstEvent *event)
{
  GstMavGimbal *self = GST_MAV_GIMBAL (parent);
  if (GST_EVENT_TYPE (event) == GST_EVENT_FLUSH_STOP ||
      GST_EVENT_TYPE (event) == GST_EVENT_STREAM_START)
    clear_attitude (self);
  gst_event_unref (event);
  return TRUE;
}

static gboolean
start (GstBaseTransform *transform)
{
  clear_attitude (GST_MAV_GIMBAL (transform));
  return TRUE;
}

static GstFlowReturn
transform_ip (GstBaseTransform *transform, GstBuffer *buffer)
{
  GstMavGimbal *self = GST_MAV_GIMBAL (transform);
  cv::Matx33d attitude;
  gdouble fx, fy, cx, cy, roll, pitch, yaw;
  gboolean have_attitude;

  g_mutex_lock (&self->lock);
  have_attitude = self->have_attitude;
  std::memcpy (attitude.val, self->rotation, sizeof (self->rotation));
  fx = self->fx; fy = self->fy; cx = self->cx; cy = self->cy;
  roll = self->mount_roll; pitch = self->mount_pitch; yaw = self->mount_yaw;
  g_mutex_unlock (&self->lock);
  if (!have_attitude)
    return GST_FLOW_OK;

  GstCaps *caps = gst_pad_get_current_caps (GST_BASE_TRANSFORM_SINK_PAD (transform));
  GstVideoInfo info;
  if (!caps || !gst_video_info_from_caps (&info, caps)) {
    if (caps)
      gst_caps_unref (caps);
    return GST_FLOW_NOT_NEGOTIATED;
  }
  gst_caps_unref (caps);
  const int width = GST_VIDEO_INFO_WIDTH (&info);
  const int height = GST_VIDEO_INFO_HEIGHT (&info);
  const GstVideoFormat format = GST_VIDEO_INFO_FORMAT (&info);
  const int channels = format == GST_VIDEO_FORMAT_GRAY8 ? 1 :
      (format == GST_VIDEO_FORMAT_BGR || format == GST_VIDEO_FORMAT_RGB ? 3 : 4);
  fx = fx > 0.0 ? fx : width / 2.0;
  fy = fy > 0.0 ? fy : height / 2.0;
  cx = cx > 0.0 ? cx : width / 2.0;
  cy = cy > 0.0 ? cy : height / 2.0;
  const double radians = G_PI / 180.0;
  const cv::Matx33d body_camera = euler_rotation (roll * radians, pitch * radians, yaw * radians);
  const cv::Matx33d ned_enu (0, 1, 0, 1, 0, 0, 0, 0, -1);
  const cv::Matx33d enu_virtual_camera (1, 0, 0, 0, -1, 0, 0, 0, -1);
  const cv::Matx33d intrinsics (fx, 0, cx, 0, fy, cy, 0, 0, 1);
  const cv::Matx33d homography = intrinsics * enu_virtual_camera.t () *
      ned_enu * attitude * body_camera * intrinsics.inv ();

  GstVideoFrame frame;
  if (!gst_video_frame_map (&frame, &info, buffer, GST_MAP_READWRITE)) {
    GST_ELEMENT_ERROR (self, RESOURCE, WRITE, ("Could not map video frame"), (nullptr));
    return GST_FLOW_ERROR;
  }
  try {
    cv::Mat image (height, width, CV_MAKETYPE (CV_8U, channels),
        GST_VIDEO_FRAME_PLANE_DATA (&frame, 0), GST_VIDEO_FRAME_PLANE_STRIDE (&frame, 0));
    cv::warpPerspective (image.clone (), image, homography, image.size (),
        cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar::all (0));
  } catch (const cv::Exception &error) {
    gst_video_frame_unmap (&frame);
    GST_ELEMENT_ERROR (self, STREAM, FAILED, ("Could not warp video frame"),
        ("%s", error.what ()));
    return GST_FLOW_ERROR;
  }
  gst_video_frame_unmap (&frame);
  return GST_FLOW_OK;
}

static void
set_property (GObject *object, guint id, const GValue *value, GParamSpec *pspec)
{
  GstMavGimbal *self = GST_MAV_GIMBAL (object);
  g_mutex_lock (&self->lock);
  switch (id) {
    case PROP_FX: self->fx = g_value_get_double (value); break;
    case PROP_FY: self->fy = g_value_get_double (value); break;
    case PROP_CX: self->cx = g_value_get_double (value); break;
    case PROP_CY: self->cy = g_value_get_double (value); break;
    case PROP_MOUNT_ROLL: self->mount_roll = g_value_get_double (value); break;
    case PROP_MOUNT_PITCH: self->mount_pitch = g_value_get_double (value); break;
    case PROP_MOUNT_YAW: self->mount_yaw = g_value_get_double (value); break;
    default: G_OBJECT_WARN_INVALID_PROPERTY_ID (object, id, pspec); break;
  }
  g_mutex_unlock (&self->lock);
}

static void
get_property (GObject *object, guint id, GValue *value, GParamSpec *pspec)
{
  GstMavGimbal *self = GST_MAV_GIMBAL (object);
  g_mutex_lock (&self->lock);
  switch (id) {
    case PROP_FX: g_value_set_double (value, self->fx); break;
    case PROP_FY: g_value_set_double (value, self->fy); break;
    case PROP_CX: g_value_set_double (value, self->cx); break;
    case PROP_CY: g_value_set_double (value, self->cy); break;
    case PROP_MOUNT_ROLL: g_value_set_double (value, self->mount_roll); break;
    case PROP_MOUNT_PITCH: g_value_set_double (value, self->mount_pitch); break;
    case PROP_MOUNT_YAW: g_value_set_double (value, self->mount_yaw); break;
    default: G_OBJECT_WARN_INVALID_PROPERTY_ID (object, id, pspec); break;
  }
  g_mutex_unlock (&self->lock);
}

static void
finalize (GObject *object)
{
  g_mutex_clear (&GST_MAV_GIMBAL (object)->lock);
  G_OBJECT_CLASS (gst_mav_gimbal_parent_class)->finalize (object);
}

static void
gst_mav_gimbal_class_init (GstMavGimbalClass *klass)
{
  GObjectClass *object = G_OBJECT_CLASS (klass);
  GstElementClass *element = GST_ELEMENT_CLASS (klass);
  GstBaseTransformClass *transform = GST_BASE_TRANSFORM_CLASS (klass);
  const GParamFlags flags = static_cast<GParamFlags> (G_PARAM_READWRITE | G_PARAM_STATIC_STRINGS);
  object->set_property = set_property;
  object->get_property = get_property;
  object->finalize = finalize;
  g_object_class_install_property (object, PROP_FX, g_param_spec_double ("focal-length-x", "Focal length x", "Camera focal length in x pixels; zero uses half the frame width", 0, G_MAXDOUBLE, 0, flags));
  g_object_class_install_property (object, PROP_FY, g_param_spec_double ("focal-length-y", "Focal length y", "Camera focal length in y pixels; zero uses half the frame height", 0, G_MAXDOUBLE, 0, flags));
  g_object_class_install_property (object, PROP_CX, g_param_spec_double ("principal-point-x", "Principal point x", "Camera principal point x in pixels; zero uses half the frame width", 0, G_MAXDOUBLE, 0, flags));
  g_object_class_install_property (object, PROP_CY, g_param_spec_double ("principal-point-y", "Principal point y", "Camera principal point y in pixels; zero uses half the frame height", 0, G_MAXDOUBLE, 0, flags));
  g_object_class_install_property (object, PROP_MOUNT_ROLL, g_param_spec_double ("camera-mount-roll-deg", "Camera mount roll", "Camera-to-body roll in degrees", -360, 360, 0, flags));
  g_object_class_install_property (object, PROP_MOUNT_PITCH, g_param_spec_double ("camera-mount-pitch-deg", "Camera mount pitch", "Camera-to-body pitch in degrees", -360, 360, 0, flags));
  g_object_class_install_property (object, PROP_MOUNT_YAW, g_param_spec_double ("camera-mount-yaw-deg", "Camera mount yaw", "Camera-to-body yaw in degrees", -360, 360, 0, flags));
  gst_element_class_set_static_metadata (element, "MAVLink virtual gimbal", "Filter/Effect/Video",
      "Warps video into an ENU-nadir frame from MAVLink attitude", "mavstream");
  gst_element_class_add_static_pad_template (element, &video_sink_template);
  gst_element_class_add_static_pad_template (element, &video_src_template);
  gst_element_class_add_static_pad_template (element, &attitude_template);
  transform->start = start;
  transform->transform_ip = transform_ip;
}

static void
gst_mav_gimbal_init (GstMavGimbal *self)
{
  g_mutex_init (&self->lock);
  self->attitude_pad = gst_pad_new_from_static_template (&attitude_template, "attitude");
  gst_pad_set_chain_function (self->attitude_pad, GST_DEBUG_FUNCPTR (attitude_chain));
  gst_pad_set_event_function (self->attitude_pad, GST_DEBUG_FUNCPTR (attitude_event));
  gst_element_add_pad (GST_ELEMENT (self), self->attitude_pad);
  gst_base_transform_set_in_place (GST_BASE_TRANSFORM (self), TRUE);
}
