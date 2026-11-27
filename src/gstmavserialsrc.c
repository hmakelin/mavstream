#define _GNU_SOURCE

#include "gstmavserialsrc.h"

#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <string.h>
#include <termios.h>
#include <unistd.h>

struct _GstMavSerialSrc {
  GstPushSrc parent;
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

static gboolean gst_mav_serial_src_start (GstBaseSrc *base_src);
static gboolean gst_mav_serial_src_stop (GstBaseSrc *base_src);
static gboolean gst_mav_serial_src_unlock (GstBaseSrc *base_src);
static gboolean gst_mav_serial_src_unlock_stop (GstBaseSrc *base_src);
static GstFlowReturn gst_mav_serial_src_create (
    GstPushSrc *push_src,
    GstBuffer **buffer);
static void gst_mav_serial_src_set_property (
    GObject *object,
    guint prop_id,
    const GValue *value,
    GParamSpec *pspec);
static void gst_mav_serial_src_get_property (
    GObject *object,
    guint prop_id,
    GValue *value,
    GParamSpec *pspec);
static void gst_mav_serial_src_finalize (GObject *object);

G_DEFINE_TYPE (GstMavSerialSrc, gst_mav_serial_src, GST_TYPE_PUSH_SRC)

static GstStaticPadTemplate src_template = GST_STATIC_PAD_TEMPLATE (
    "src",
    GST_PAD_SRC,
    GST_PAD_ALWAYS,
    GST_STATIC_CAPS_ANY);

static gboolean
gst_mav_serial_src_baudrate_to_speed (guint baudrate, speed_t *speed)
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
gst_mav_serial_src_configure_port (GstMavSerialSrc *self)
{
  struct termios attributes;
  speed_t speed;

  if (!gst_mav_serial_src_baudrate_to_speed (self->baudrate, &speed)) {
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
        OPEN_READ,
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
gst_mav_serial_src_new (const gchar *name)
{
  return g_object_new (GST_TYPE_MAV_SERIAL_SRC, "name", name, NULL);
}

static gboolean
gst_mav_serial_src_start (GstBaseSrc *base_src)
{
  GstMavSerialSrc *self = GST_MAV_SERIAL_SRC (base_src);

  self->fd = open (self->device, O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (self->fd < 0) {
    GST_ELEMENT_ERROR (
        self,
        RESOURCE,
        OPEN_READ,
        ("Failed to open serial device %s", self->device),
        ("open failed: %s", g_strerror (errno)));
    return FALSE;
  }

  if (!gst_mav_serial_src_configure_port (self)) {
    close (self->fd);
    self->fd = -1;
    return FALSE;
  }

  g_atomic_int_set (&self->unlocked, 0);

  return TRUE;
}

static gboolean
gst_mav_serial_src_stop (GstBaseSrc *base_src)
{
  GstMavSerialSrc *self = GST_MAV_SERIAL_SRC (base_src);

  g_atomic_int_set (&self->unlocked, 0);

  if (self->fd >= 0) {
    close (self->fd);
    self->fd = -1;
  }

  return TRUE;
}

static gboolean
gst_mav_serial_src_unlock (GstBaseSrc *base_src)
{
  GstMavSerialSrc *self = GST_MAV_SERIAL_SRC (base_src);

  g_atomic_int_set (&self->unlocked, 1);

  return TRUE;
}

static gboolean
gst_mav_serial_src_unlock_stop (GstBaseSrc *base_src)
{
  GstMavSerialSrc *self = GST_MAV_SERIAL_SRC (base_src);

  g_atomic_int_set (&self->unlocked, 0);

  return TRUE;
}

static GstFlowReturn
gst_mav_serial_src_create (GstPushSrc *push_src, GstBuffer **buffer)
{
  GstMavSerialSrc *self = GST_MAV_SERIAL_SRC (push_src);
  guint8 data[4096];

  while (!g_atomic_int_get (&self->unlocked)) {
    struct pollfd poll_fd = {0};
    gint ready;
    ssize_t bytes_read;

    poll_fd.fd = self->fd;
    poll_fd.events = POLLIN | POLLERR | POLLHUP;

    ready = poll (&poll_fd, 1, 100);
    if (ready < 0) {
      if (errno == EINTR) {
        continue;
      }

      GST_ELEMENT_ERROR (
          self,
          RESOURCE,
          READ,
          ("Failed while polling serial device %s", self->device),
          ("poll failed: %s", g_strerror (errno)));
      return GST_FLOW_ERROR;
    }

    if (ready == 0) {
      continue;
    }

    if (poll_fd.revents & (POLLERR | POLLNVAL)) {
      GST_ELEMENT_ERROR (
          self,
          RESOURCE,
          READ,
          ("Serial device %s reported a polling error", self->device),
          (NULL));
      return GST_FLOW_ERROR;
    }

    bytes_read = read (self->fd, data, sizeof (data));
    if (bytes_read < 0) {
      if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK) {
        continue;
      }

      GST_ELEMENT_ERROR (
          self,
          RESOURCE,
          READ,
          ("Failed to read from serial device %s", self->device),
          ("read failed: %s", g_strerror (errno)));
      return GST_FLOW_ERROR;
    }

    if (bytes_read == 0) {
      if (poll_fd.revents & POLLHUP) {
        return GST_FLOW_EOS;
      }
      continue;
    }

    *buffer = gst_buffer_new_allocate (NULL, bytes_read, NULL);
    gst_buffer_fill (*buffer, 0, data, bytes_read);
    return GST_FLOW_OK;
  }

  return GST_FLOW_FLUSHING;
}

static void
gst_mav_serial_src_set_property (
    GObject *object,
    guint prop_id,
    const GValue *value,
    GParamSpec *pspec)
{
  GstMavSerialSrc *self = GST_MAV_SERIAL_SRC (object);

  switch (prop_id) {
    case PROP_DEVICE:
      g_free (self->device);
      self->device = g_value_dup_string (value);
      break;
    case PROP_BAUDRATE:
      self->baudrate = g_value_get_uint (value);
      if (self->fd >= 0) {
        gst_mav_serial_src_configure_port (self);
      }
      break;
    default:
      G_OBJECT_WARN_INVALID_PROPERTY_ID (object, prop_id, pspec);
      break;
  }
}

static void
gst_mav_serial_src_get_property (
    GObject *object,
    guint prop_id,
    GValue *value,
    GParamSpec *pspec)
{
  GstMavSerialSrc *self = GST_MAV_SERIAL_SRC (object);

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
gst_mav_serial_src_finalize (GObject *object)
{
  GstMavSerialSrc *self = GST_MAV_SERIAL_SRC (object);

  g_clear_pointer (&self->device, g_free);

  G_OBJECT_CLASS (gst_mav_serial_src_parent_class)->finalize (object);
}

static void
gst_mav_serial_src_init (GstMavSerialSrc *self)
{
  self->device = g_strdup ("/dev/ttyUSB0");
  self->baudrate = 115200;
  self->fd = -1;

  gst_base_src_set_live (GST_BASE_SRC (self), TRUE);
  gst_base_src_set_format (GST_BASE_SRC (self), GST_FORMAT_BYTES);
}

static void
gst_mav_serial_src_class_init (GstMavSerialSrcClass *klass)
{
  GObjectClass *object_class = G_OBJECT_CLASS (klass);
  GstElementClass *element_class = GST_ELEMENT_CLASS (klass);
  GstBaseSrcClass *base_src_class = GST_BASE_SRC_CLASS (klass);
  GstPushSrcClass *push_src_class = GST_PUSH_SRC_CLASS (klass);

  object_class->set_property = gst_mav_serial_src_set_property;
  object_class->get_property = gst_mav_serial_src_get_property;
  object_class->finalize = gst_mav_serial_src_finalize;

  base_src_class->start = gst_mav_serial_src_start;
  base_src_class->stop = gst_mav_serial_src_stop;
  base_src_class->unlock = gst_mav_serial_src_unlock;
  base_src_class->unlock_stop = gst_mav_serial_src_unlock_stop;
  push_src_class->create = gst_mav_serial_src_create;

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
      "MAVLink serial source",
      "Source/Hardware",
      "Internal raw serial byte source used by mavsrc",
      "mavstream contributors");
  gst_element_class_add_pad_template (
      element_class,
      gst_static_pad_template_get (&src_template));
}