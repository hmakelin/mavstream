#define _GNU_SOURCE

#include "gstmavserialsink.h"

#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <string.h>
#include <termios.h>
#include <unistd.h>

struct _GstMavSerialSink {
  GstBaseSink parent;
  gchar *device;
  guint baudrate;
  gint fd;
  gint unlocked;
};

enum
{
  PROP_0,
  PROP_DEVICE,
  PROP_BAUDRATE,
  N_PROPERTIES,
};

static GParamSpec *properties[N_PROPERTIES];

static gboolean gst_mav_serial_sink_start (GstBaseSink *base_sink);
static gboolean gst_mav_serial_sink_stop (GstBaseSink *base_sink);
static gboolean gst_mav_serial_sink_unlock (GstBaseSink *base_sink);
static gboolean gst_mav_serial_sink_unlock_stop (GstBaseSink *base_sink);
static GstFlowReturn gst_mav_serial_sink_render (
    GstBaseSink *base_sink,
    GstBuffer *buffer);
static void gst_mav_serial_sink_set_property (
    GObject *object,
    guint prop_id,
    const GValue *value,
    GParamSpec *pspec);
static void gst_mav_serial_sink_get_property (
    GObject *object,
    guint prop_id,
    GValue *value,
    GParamSpec *pspec);
static void gst_mav_serial_sink_finalize (GObject *object);

G_DEFINE_TYPE (GstMavSerialSink, gst_mav_serial_sink, GST_TYPE_BASE_SINK)

static GstStaticPadTemplate sink_template = GST_STATIC_PAD_TEMPLATE (
    "sink",
    GST_PAD_SINK,
    GST_PAD_ALWAYS,
    GST_STATIC_CAPS ("application/x-mavlink"));

static gboolean
gst_mav_serial_sink_baudrate_to_speed (guint baudrate, speed_t *speed)
{
  switch (baudrate) {
    case 9600:
      *speed = B9600;
      return TRUE;
    case 19200:
      *speed = B19200;
      return TRUE;
    case 38400:
      *speed = B38400;
      return TRUE;
    case 57600:
      *speed = B57600;
      return TRUE;
    case 115200:
      *speed = B115200;
      return TRUE;
#ifdef B230400
    case 230400:
      *speed = B230400;
      return TRUE;
#endif
    default:
      return FALSE;
  }
}

static gboolean
gst_mav_serial_sink_configure_port (GstMavSerialSink *self)
{
  struct termios attributes;
  speed_t speed;

  if (!gst_mav_serial_sink_baudrate_to_speed (self->baudrate, &speed)) {
    GST_ELEMENT_ERROR (
        self,
        RESOURCE,
        SETTINGS,
        ("Unsupported serial baudrate %u", self->baudrate),
        (NULL));
    return FALSE;
  }

  if (tcgetattr (self->fd, &attributes) != 0) {
    GST_ELEMENT_ERROR (
        self,
        RESOURCE,
        OPEN_WRITE,
        ("Failed to read serial port attributes for %s", self->device),
        ("tcgetattr failed: %s", g_strerror (errno)));
    return FALSE;
  }

  cfmakeraw (&attributes);
  attributes.c_cflag |= CLOCAL | CREAD;
  attributes.c_cflag &= ~PARENB;
  attributes.c_cflag &= ~CSTOPB;
  attributes.c_cflag &= ~CSIZE;
  attributes.c_cflag |= CS8;
#ifdef CRTSCTS
  attributes.c_cflag &= ~CRTSCTS;
#endif

  if (cfsetispeed (&attributes, speed) != 0
      || cfsetospeed (&attributes, speed) != 0) {
    GST_ELEMENT_ERROR (
        self,
        RESOURCE,
        SETTINGS,
        ("Failed to apply baudrate %u to %s", self->baudrate, self->device),
        ("cfsetispeed/cfsetospeed failed: %s", g_strerror (errno)));
    return FALSE;
  }

  if (tcsetattr (self->fd, TCSANOW, &attributes) != 0) {
    GST_ELEMENT_ERROR (
        self,
        RESOURCE,
        SETTINGS,
        ("Failed to configure serial port %s", self->device),
        ("tcsetattr failed: %s", g_strerror (errno)));
    return FALSE;
  }

  return TRUE;
}

GstElement *
gst_mav_serial_sink_new (const gchar *name)
{
  return g_object_new (GST_TYPE_MAV_SERIAL_SINK, "name", name, NULL);
}

static gboolean
gst_mav_serial_sink_start (GstBaseSink *base_sink)
{
  GstMavSerialSink *self = GST_MAV_SERIAL_SINK (base_sink);

  self->fd = open (self->device, O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (self->fd < 0) {
    GST_ELEMENT_ERROR (
        self,
        RESOURCE,
        OPEN_WRITE,
        ("Failed to open serial device %s", self->device),
        ("open failed: %s", g_strerror (errno)));
    return FALSE;
  }

  if (!gst_mav_serial_sink_configure_port (self)) {
    close (self->fd);
    self->fd = -1;
    return FALSE;
  }

  g_atomic_int_set (&self->unlocked, 0);

  return TRUE;
}

static gboolean
gst_mav_serial_sink_stop (GstBaseSink *base_sink)
{
  GstMavSerialSink *self = GST_MAV_SERIAL_SINK (base_sink);

  g_atomic_int_set (&self->unlocked, 0);

  if (self->fd >= 0) {
    close (self->fd);
    self->fd = -1;
  }

  return TRUE;
}

static gboolean
gst_mav_serial_sink_unlock (GstBaseSink *base_sink)
{
  GstMavSerialSink *self = GST_MAV_SERIAL_SINK (base_sink);

  g_atomic_int_set (&self->unlocked, 1);

  return TRUE;
}

static gboolean
gst_mav_serial_sink_unlock_stop (GstBaseSink *base_sink)
{
  GstMavSerialSink *self = GST_MAV_SERIAL_SINK (base_sink);

  g_atomic_int_set (&self->unlocked, 0);

  return TRUE;
}

static GstFlowReturn
gst_mav_serial_sink_render (GstBaseSink *base_sink, GstBuffer *buffer)
{
  GstMavSerialSink *self = GST_MAV_SERIAL_SINK (base_sink);
  GstMapInfo map = {0};
  gsize total_written = 0;

  if (!gst_buffer_map (buffer, &map, GST_MAP_READ)) {
    GST_ELEMENT_ERROR (
        self,
        RESOURCE,
        WRITE,
        ("Failed to map buffer for serial write"),
        (NULL));
    return GST_FLOW_ERROR;
  }

  while (total_written < map.size) {
    ssize_t written;

    if (g_atomic_int_get (&self->unlocked)) {
      gst_buffer_unmap (buffer, &map);
      return GST_FLOW_FLUSHING;
    }

    written = write (self->fd, map.data + total_written, map.size - total_written);
    if (written > 0) {
      total_written += written;
      continue;
    }

    if (written < 0 && (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK)) {
      struct pollfd poll_fd = {0};
      gint ready;

      poll_fd.fd = self->fd;
      poll_fd.events = POLLOUT | POLLERR | POLLHUP;
      ready = poll (&poll_fd, 1, 100);
      if (ready < 0) {
        if (errno == EINTR) {
          continue;
        }

        gst_buffer_unmap (buffer, &map);
        GST_ELEMENT_ERROR (
            self,
            RESOURCE,
            WRITE,
            ("Failed while polling serial device %s for output", self->device),
            ("poll failed: %s", g_strerror (errno)));
        return GST_FLOW_ERROR;
      }

      if (ready == 0) {
        continue;
      }

      if (poll_fd.revents & (POLLERR | POLLHUP | POLLNVAL)) {
        gst_buffer_unmap (buffer, &map);
        GST_ELEMENT_ERROR (
            self,
            RESOURCE,
            WRITE,
            ("Serial device %s reported a polling error while writing", self->device),
            (NULL));
        return GST_FLOW_ERROR;
      }

      continue;
    }

    gst_buffer_unmap (buffer, &map);
    GST_ELEMENT_ERROR (
        self,
        RESOURCE,
        WRITE,
        ("Failed to write to serial device %s", self->device),
        ("write failed: %s", g_strerror (errno)));
    return GST_FLOW_ERROR;
  }

  gst_buffer_unmap (buffer, &map);

  return GST_FLOW_OK;
}

static void
gst_mav_serial_sink_set_property (
    GObject *object,
    guint prop_id,
    const GValue *value,
    GParamSpec *pspec)
{
  GstMavSerialSink *self = GST_MAV_SERIAL_SINK (object);

  switch (prop_id) {
    case PROP_DEVICE:
      g_free (self->device);
      self->device = g_value_dup_string (value);
      break;
    case PROP_BAUDRATE:
      self->baudrate = g_value_get_uint (value);
      if (self->fd >= 0) {
        gst_mav_serial_sink_configure_port (self);
      }
      break;
    default:
      G_OBJECT_WARN_INVALID_PROPERTY_ID (object, prop_id, pspec);
      break;
  }
}

static void
gst_mav_serial_sink_get_property (
    GObject *object,
    guint prop_id,
    GValue *value,
    GParamSpec *pspec)
{
  GstMavSerialSink *self = GST_MAV_SERIAL_SINK (object);

  switch (prop_id) {
    case PROP_DEVICE:
      g_value_set_string (value, self->device);
      break;
    case PROP_BAUDRATE:
      g_value_set_uint (value, self->baudrate);
      break;
    default:
      G_OBJECT_WARN_INVALID_PROPERTY_ID (object, prop_id, pspec);
      break;
  }
}

static void
gst_mav_serial_sink_finalize (GObject *object)
{
  GstMavSerialSink *self = GST_MAV_SERIAL_SINK (object);

  g_clear_pointer (&self->device, g_free);

  G_OBJECT_CLASS (gst_mav_serial_sink_parent_class)->finalize (object);
}

static void
gst_mav_serial_sink_init (GstMavSerialSink *self)
{
  self->device = g_strdup ("/dev/ttyUSB0");
  self->baudrate = 115200;
  self->fd = -1;

  gst_base_sink_set_sync (GST_BASE_SINK (self), FALSE);
}

static void
gst_mav_serial_sink_class_init (GstMavSerialSinkClass *klass)
{
  GObjectClass *object_class = G_OBJECT_CLASS (klass);
  GstElementClass *element_class = GST_ELEMENT_CLASS (klass);
  GstBaseSinkClass *base_sink_class = GST_BASE_SINK_CLASS (klass);

  object_class->set_property = gst_mav_serial_sink_set_property;
  object_class->get_property = gst_mav_serial_sink_get_property;
  object_class->finalize = gst_mav_serial_sink_finalize;

  base_sink_class->start = gst_mav_serial_sink_start;
  base_sink_class->stop = gst_mav_serial_sink_stop;
  base_sink_class->unlock = gst_mav_serial_sink_unlock;
  base_sink_class->unlock_stop = gst_mav_serial_sink_unlock_stop;
  base_sink_class->render = gst_mav_serial_sink_render;

  properties[PROP_DEVICE] = g_param_spec_string (
      "device",
      "Device",
      "Serial device path",
      "/dev/ttyUSB0",
      G_PARAM_READWRITE | G_PARAM_STATIC_STRINGS);
  properties[PROP_BAUDRATE] = g_param_spec_uint (
      "baudrate",
      "Baudrate",
      "Serial baudrate",
      0,
      G_MAXUINT,
      115200,
      G_PARAM_READWRITE | G_PARAM_STATIC_STRINGS);
  g_object_class_install_properties (object_class, N_PROPERTIES, properties);

  gst_element_class_set_static_metadata (
      element_class,
      "MAVLink serial sink",
      "Sink/Hardware",
      "Internal raw serial byte sink used by mavsink",
      "mavstream contributors");
  gst_element_class_add_pad_template (
      element_class,
      gst_static_pad_template_get (&sink_template));
}