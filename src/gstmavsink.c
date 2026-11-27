#include "gstmavsink.h"

#include "gstmavserialsink.h"

struct _GstMavSink {
  GstBin parent;
  GstElement *sink;
  GstPad *sinkpad;
  gchar *address;
  gchar *host;
  gchar *device;
  gint port;
  guint baudrate;
  GstMavSinkTransport transport;
};

enum
{
  PROP_0,
  PROP_TRANSPORT,
  PROP_ADDRESS,
  PROP_HOST,
  PROP_DEVICE,
  PROP_BAUDRATE,
  PROP_PORT,
  N_PROPERTIES,
};

static GParamSpec *properties[N_PROPERTIES];

/* TODO: Remaining mavsink work after the initial transport implementation:
 * - decide whether tcp-server mode should expose sync/recovery policy controls
 *   instead of relying on tcpserversink defaults
 * - extend serial configuration beyond device/baudrate to parity, stop bits,
 *   and flow control
 * - decide whether mavsink should optionally validate or annotate outgoing
 *   application/x-mavlink frames before transport writeout
 */

static GstElement *gst_mav_sink_create_sink (GstMavSink *self);
static gboolean gst_mav_sink_rebuild_sink (GstMavSink *self);
static void gst_mav_sink_apply_sink_settings (GstMavSink *self);

GType
gst_mav_sink_transport_get_type (void)
{
  static GType transport_type = 0;
  static const GEnumValue values[] = {
    {GST_MAV_SINK_TRANSPORT_UDP, "UDP datagram sink", "udp"},
    {GST_MAV_SINK_TRANSPORT_TCP, "TCP client sink", "tcp"},
    {GST_MAV_SINK_TRANSPORT_TCP_SERVER, "TCP server sink", "tcp-server"},
    {GST_MAV_SINK_TRANSPORT_SERIAL, "Serial sink", "serial"},
    {0, NULL, NULL},
  };

  if (transport_type == 0) {
    transport_type = g_enum_register_static ("GstMavSinkTransport", values);
  }

  return transport_type;
}

static GstStaticPadTemplate sink_template = GST_STATIC_PAD_TEMPLATE (
    "sink",
    GST_PAD_SINK,
    GST_PAD_ALWAYS,
    GST_STATIC_CAPS ("application/x-mavlink"));

G_DEFINE_TYPE (GstMavSink, gst_mav_sink, GST_TYPE_BIN)

GST_ELEMENT_REGISTER_DEFINE (mavsink, "mavsink", GST_RANK_NONE, GST_TYPE_MAV_SINK)

static GstElement *
gst_mav_sink_create_sink (GstMavSink *self)
{
  switch (self->transport) {
    case GST_MAV_SINK_TRANSPORT_UDP:
      return gst_element_factory_make ("udpsink", NULL);
    case GST_MAV_SINK_TRANSPORT_TCP:
      return gst_element_factory_make ("tcpclientsink", NULL);
    case GST_MAV_SINK_TRANSPORT_TCP_SERVER:
      return gst_element_factory_make ("tcpserversink", NULL);
    case GST_MAV_SINK_TRANSPORT_SERIAL:
      return gst_mav_serial_sink_new (NULL);
    default:
      GST_ERROR_OBJECT (self, "Unknown transport %d", self->transport);
      return NULL;
  }
}

static void
gst_mav_sink_apply_sink_settings (GstMavSink *self)
{
  if (self->sink == NULL) {
    return;
  }

  g_object_set (self->sink, "sync", FALSE, "async", FALSE, NULL);

  switch (self->transport) {
    case GST_MAV_SINK_TRANSPORT_UDP:
      g_object_set (
          self->sink,
          "host",
          self->host,
          "port",
          self->port,
          NULL);
      break;
    case GST_MAV_SINK_TRANSPORT_TCP:
      g_object_set (
          self->sink,
          "host",
          self->host,
          "port",
          self->port,
          NULL);
      break;
    case GST_MAV_SINK_TRANSPORT_TCP_SERVER:
      g_object_set (
          self->sink,
          "host",
          self->address,
          "port",
          self->port,
          NULL);
      break;
    case GST_MAV_SINK_TRANSPORT_SERIAL:
      g_object_set (
          self->sink,
          "device",
          self->device,
          "baudrate",
          self->baudrate,
          NULL);
      break;
    default:
      break;
  }
}

static gboolean
gst_mav_sink_rebuild_sink (GstMavSink *self)
{
  GstElement *new_sink;
  GstElement *old_sink;

  old_sink = self->sink;

  new_sink = gst_mav_sink_create_sink (self);
  if (new_sink == NULL) {
    return FALSE;
  }

  gst_bin_add (GST_BIN (self), new_sink);
  self->sink = new_sink;
  gst_mav_sink_apply_sink_settings (self);

  if (GST_STATE (GST_ELEMENT (self)) > GST_STATE_NULL) {
    gst_element_sync_state_with_parent (new_sink);
  }

  if (self->sinkpad != NULL) {
    GstPad *target_pad;

    target_pad = gst_element_get_static_pad (new_sink, "sink");
    gst_ghost_pad_set_target (GST_GHOST_PAD (self->sinkpad), target_pad);
    gst_object_unref (target_pad);
  }

  if (old_sink != NULL) {
    gst_element_set_state (old_sink, GST_STATE_NULL);
    gst_bin_remove (GST_BIN (self), old_sink);
  }

  return TRUE;
}

static void
gst_mav_sink_set_property (
    GObject *object,
    guint prop_id,
    const GValue *value,
    GParamSpec *pspec)
{
  GstMavSink *self = GST_MAV_SINK (object);

  switch (prop_id) {
    case PROP_TRANSPORT:
      self->transport = g_value_get_enum (value);
      gst_mav_sink_rebuild_sink (self);
      break;
    case PROP_ADDRESS:
      g_free (self->address);
      self->address = g_value_dup_string (value);
      gst_mav_sink_apply_sink_settings (self);
      break;
    case PROP_HOST:
      g_free (self->host);
      self->host = g_value_dup_string (value);
      gst_mav_sink_apply_sink_settings (self);
      break;
    case PROP_DEVICE:
      g_free (self->device);
      self->device = g_value_dup_string (value);
      if (self->transport == GST_MAV_SINK_TRANSPORT_SERIAL
          && GST_STATE (GST_ELEMENT (self)) > GST_STATE_NULL) {
        gst_mav_sink_rebuild_sink (self);
      } else {
        gst_mav_sink_apply_sink_settings (self);
      }
      break;
    case PROP_BAUDRATE:
      self->baudrate = g_value_get_uint (value);
      gst_mav_sink_apply_sink_settings (self);
      break;
    case PROP_PORT:
      self->port = g_value_get_int (value);
      gst_mav_sink_apply_sink_settings (self);
      break;
    default:
      G_OBJECT_WARN_INVALID_PROPERTY_ID (object, prop_id, pspec);
      break;
  }
}

static void
gst_mav_sink_get_property (
    GObject *object,
    guint prop_id,
    GValue *value,
    GParamSpec *pspec)
{
  GstMavSink *self = GST_MAV_SINK (object);

  switch (prop_id) {
    case PROP_TRANSPORT:
      g_value_set_enum (value, self->transport);
      break;
    case PROP_ADDRESS:
      g_value_set_string (value, self->address);
      break;
    case PROP_HOST:
      g_value_set_string (value, self->host);
      break;
    case PROP_DEVICE:
      g_value_set_string (value, self->device);
      break;
    case PROP_BAUDRATE:
      g_value_set_uint (value, self->baudrate);
      break;
    case PROP_PORT:
      g_value_set_int (value, self->port);
      break;
    default:
      G_OBJECT_WARN_INVALID_PROPERTY_ID (object, prop_id, pspec);
      break;
  }
}

static void
gst_mav_sink_finalize (GObject *object)
{
  GstMavSink *self = GST_MAV_SINK (object);

  g_clear_pointer (&self->address, g_free);
  g_clear_pointer (&self->host, g_free);
  g_clear_pointer (&self->device, g_free);

  G_OBJECT_CLASS (gst_mav_sink_parent_class)->finalize (object);
}

static void
gst_mav_sink_init (GstMavSink *self)
{
  GstPad *target_pad;
  GstPadTemplate *pad_template;

  self->transport = GST_MAV_SINK_TRANSPORT_UDP;
  self->address = g_strdup ("0.0.0.0");
  self->host = g_strdup ("127.0.0.1");
  self->device = g_strdup ("/dev/ttyUSB0");
  self->baudrate = 115200;
  self->port = 14550;

  if (!gst_mav_sink_rebuild_sink (self)) {
    return;
  }

  target_pad = gst_element_get_static_pad (self->sink, "sink");
  pad_template = gst_static_pad_template_get (&sink_template);
  self->sinkpad = gst_ghost_pad_new_from_template ("sink", target_pad, pad_template);
  gst_object_unref (pad_template);
  gst_object_unref (target_pad);

  gst_element_add_pad (GST_ELEMENT (self), self->sinkpad);
}

static void
gst_mav_sink_class_init (GstMavSinkClass *klass)
{
  GObjectClass *object_class = G_OBJECT_CLASS (klass);
  GstElementClass *element_class = GST_ELEMENT_CLASS (klass);

  object_class->set_property = gst_mav_sink_set_property;
  object_class->get_property = gst_mav_sink_get_property;
  object_class->finalize = gst_mav_sink_finalize;

  properties[PROP_TRANSPORT] = g_param_spec_enum (
      "transport",
      "Transport",
      "Underlying transport used to transmit MAVLink data; UDP, TCP client, TCP server, and serial are implemented today",
      GST_TYPE_MAV_SINK_TRANSPORT,
      GST_MAV_SINK_TRANSPORT_UDP,
      G_PARAM_READWRITE | G_PARAM_STATIC_STRINGS);
    properties[PROP_ADDRESS] = g_param_spec_string (
      "address",
      "Address",
      "Local bind address for the TCP server transport",
      "0.0.0.0",
      G_PARAM_READWRITE | G_PARAM_STATIC_STRINGS);
  properties[PROP_HOST] = g_param_spec_string (
      "host",
      "Host",
      "Remote UDP or TCP client host",
      "127.0.0.1",
      G_PARAM_READWRITE | G_PARAM_STATIC_STRINGS);
  properties[PROP_DEVICE] = g_param_spec_string (
      "device",
      "Device",
      "Serial device path used by the serial transport",
      "/dev/ttyUSB0",
      G_PARAM_READWRITE | G_PARAM_STATIC_STRINGS);
  properties[PROP_BAUDRATE] = g_param_spec_uint (
      "baudrate",
      "Baudrate",
      "Serial baudrate used by the serial transport",
      0,
      G_MAXUINT,
      115200,
      G_PARAM_READWRITE | G_PARAM_STATIC_STRINGS);
  properties[PROP_PORT] = g_param_spec_int (
      "port",
      "Port",
      "Network port used by the selected transport",
      0,
      65535,
      14550,
      G_PARAM_READWRITE | G_PARAM_STATIC_STRINGS);
  g_object_class_install_properties (object_class, N_PROPERTIES, properties);

  gst_element_class_set_static_metadata (
      element_class,
      "MAVLink sink",
      "Sink/Network",
      "Single public egress element for MAVLink transports with UDP, TCP client, TCP server, and serial support, accepting application/x-mavlink and forwarding frames unchanged",
      "mavstream contributors");
  gst_element_class_add_pad_template (
      element_class,
      gst_static_pad_template_get (&sink_template));
}