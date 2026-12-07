#include "gstmavsrc.h"
#include "gstmavparser.h"
#include "gstmavserialsrc.h"

struct _GstMavSrc {
  GstBin parent;
  GstElement *source;
  GstElement *parser;
  GstPad *srcpad;
  gchar *address;
  gchar *device;
  gchar *host;
  gint port;
  guint baudrate;
  GstMavSrcTransport transport;
  gint tcp_server_restart_pending;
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

/* TODO: Remaining mavsrc work after the initial transport implementation:
 * - support MAVLink dialects beyond the bundled common CRC-extra table
 * - authenticate MAVLink 2 signatures instead of only accepting valid framing
 * - extend serial configuration beyond device/baudrate to parity, stop bits,
 *   and flow control
 * - refine reconnect and error handling policy across the stream transports
 * - decide whether mavsrc should attach transport timestamps or other
 *   metadata to validated MAVLink frames
 */

static GstElement *gst_mav_src_create_source (GstMavSrc *self);
static gboolean gst_mav_src_rebuild_source (GstMavSrc *self);
static void gst_mav_src_apply_source_settings (GstMavSrc *self);
static GstPadProbeReturn gst_mav_src_source_event_probe (
  GstPad *pad,
  GstPadProbeInfo *info,
  gpointer user_data);
static void gst_mav_src_restart_tcp_server_async (
  GstElement *element,
  gpointer user_data);
static void gst_mav_src_reset_parser (GstMavSrc *self);

GType
gst_mav_src_transport_get_type (void)
{
  static GType transport_type = 0;
  static const GEnumValue values[] = {
    {GST_MAV_SRC_TRANSPORT_UDP, "UDP datagram source", "udp"},
    {GST_MAV_SRC_TRANSPORT_TCP_CLIENT, "TCP client source", "tcp-client"},
    {GST_MAV_SRC_TRANSPORT_TCP_SERVER, "TCP server source", "tcp-server"},
    {GST_MAV_SRC_TRANSPORT_SERIAL, "Serial source", "serial"},
    {0, NULL, NULL},
  };

  if (transport_type == 0) {
    transport_type = g_enum_register_static ("GstMavSrcTransport", values);
  }

  return transport_type;
}

static GstStaticPadTemplate src_template = GST_STATIC_PAD_TEMPLATE (
    "src",
    GST_PAD_SRC,
    GST_PAD_ALWAYS,
  GST_STATIC_CAPS ("application/x-mavlink"));

G_DEFINE_TYPE (GstMavSrc, gst_mav_src, GST_TYPE_BIN)

GST_ELEMENT_REGISTER_DEFINE (mavsrc, "mavsrc", GST_RANK_NONE, GST_TYPE_MAV_SRC)

static GstElement *
gst_mav_src_create_source (GstMavSrc *self)
{
  const gchar *factory_name = NULL;

  switch (self->transport) {
    case GST_MAV_SRC_TRANSPORT_UDP:
      factory_name = "udpsrc";
      break;
    case GST_MAV_SRC_TRANSPORT_TCP_CLIENT:
      factory_name = "tcpclientsrc";
      break;
    case GST_MAV_SRC_TRANSPORT_TCP_SERVER:
      factory_name = "tcpserversrc";
      break;
    case GST_MAV_SRC_TRANSPORT_SERIAL:
      return gst_mav_serial_src_new (NULL);
    default:
      GST_ERROR_OBJECT (self, "Unknown transport %d", self->transport);
      return NULL;
  }

  return gst_element_factory_make (factory_name, NULL);
}

static void
gst_mav_src_apply_source_settings (GstMavSrc *self)
{
  GstCaps *caps;

  if (self->source == NULL) {
    return;
  }

  switch (self->transport) {
    case GST_MAV_SRC_TRANSPORT_UDP:
      caps = gst_caps_new_simple (
          "application/x-data",
          "framing",
          G_TYPE_STRING,
          "datagram",
          "transport",
          G_TYPE_STRING,
          "udp",
          NULL);

      g_object_set (
          self->source,
          "address",
          self->address,
          "port",
          self->port,
          "caps",
          caps,
          NULL);

      gst_caps_unref (caps);
      break;
    case GST_MAV_SRC_TRANSPORT_TCP_CLIENT:
      g_object_set (
          self->source,
          "host",
          self->host,
          "port",
          self->port,
          NULL);
      break;
    case GST_MAV_SRC_TRANSPORT_TCP_SERVER:
      g_object_set (
          self->source,
          "host",
          self->address,
          "port",
          self->port,
          NULL);
      break;
    case GST_MAV_SRC_TRANSPORT_SERIAL:
          g_object_set (
            self->source,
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

static GstPadProbeReturn
gst_mav_src_source_event_probe (
    GstPad *pad,
    GstPadProbeInfo *info,
    gpointer user_data)
{
  GstMavSrc *self = GST_MAV_SRC (user_data);
  GstEvent *event;

  (void) pad;

  if (!(GST_PAD_PROBE_INFO_TYPE (info) & GST_PAD_PROBE_TYPE_EVENT_DOWNSTREAM)) {
    return GST_PAD_PROBE_OK;
  }

  event = gst_pad_probe_info_get_event (info);
  if (event == NULL || GST_EVENT_TYPE (event) != GST_EVENT_EOS) {
    return GST_PAD_PROBE_OK;
  }

  if (self->transport != GST_MAV_SRC_TRANSPORT_TCP_SERVER) {
    return GST_PAD_PROBE_OK;
  }

  GST_INFO_OBJECT (
      self,
      "Suppressing internal TCP server EOS and reopening listener for the next client");
  if (g_atomic_int_compare_and_exchange (&self->tcp_server_restart_pending, 0, 1)) {
    gst_element_call_async (
        GST_ELEMENT (self),
        gst_mav_src_restart_tcp_server_async,
        NULL,
        NULL);
  }

  return GST_PAD_PROBE_DROP;
}

static void
gst_mav_src_reset_parser (GstMavSrc *self)
{
  GstPad *sinkpad;

  sinkpad = gst_element_get_static_pad (self->parser, "sink");
  if (sinkpad == NULL) {
    return;
  }

  gst_pad_send_event (sinkpad, gst_event_new_flush_start ());
  gst_pad_send_event (sinkpad, gst_event_new_flush_stop (FALSE));
  gst_object_unref (sinkpad);
}

static void
gst_mav_src_restart_tcp_server_async (GstElement *element, gpointer user_data)
{
  GstMavSrc *self = GST_MAV_SRC (element);

  (void) user_data;

  if (self->transport == GST_MAV_SRC_TRANSPORT_TCP_SERVER
      && GST_STATE_TARGET (element) > GST_STATE_NULL) {
    gst_mav_src_reset_parser (self);
    if (!gst_mav_src_rebuild_source (self)) {
      GST_WARNING_OBJECT (self, "Failed to rebuild internal TCP server source after disconnect");
    }
  }

  g_atomic_int_set (&self->tcp_server_restart_pending, 0);
}

static gboolean
gst_mav_src_rebuild_source (GstMavSrc *self)
{
  GstElement *new_source;
  GstElement *old_source;

  if (self->parser == NULL) {
    return FALSE;
  }

  old_source = self->source;
  if (old_source != NULL) {
    gst_element_unlink (old_source, self->parser);
  }

  new_source = gst_mav_src_create_source (self);
  if (new_source == NULL) {
    if (old_source != NULL) {
      gst_element_link (old_source, self->parser);
      self->source = old_source;
    }
    return FALSE;
  }

  gst_bin_add (GST_BIN (self), new_source);
  if (!gst_element_link (new_source, self->parser)) {
    GST_ERROR_OBJECT (self, "Failed to link internal transport source to MAVLink parser");
    gst_bin_remove (GST_BIN (self), new_source);
    if (old_source != NULL) {
      gst_element_link (old_source, self->parser);
      self->source = old_source;
    }
    return FALSE;
  }

  self->source = new_source;
  if (self->transport == GST_MAV_SRC_TRANSPORT_TCP_SERVER) {
    GstPad *source_pad;

    source_pad = gst_element_get_static_pad (new_source, "src");
    gst_pad_add_probe (
        source_pad,
        GST_PAD_PROBE_TYPE_EVENT_DOWNSTREAM,
        gst_mav_src_source_event_probe,
        self,
        NULL);
    gst_object_unref (source_pad);
  }
  gst_mav_src_apply_source_settings (self);

  if (old_source != NULL) {
    gst_element_set_state (old_source, GST_STATE_NULL);
    gst_bin_remove (GST_BIN (self), old_source);
  }

  if (GST_STATE (GST_ELEMENT (self)) > GST_STATE_NULL) {
    gst_element_sync_state_with_parent (new_source);
  }

  return TRUE;
}

static void
gst_mav_src_set_property (GObject *object, guint prop_id, const GValue *value,
    GParamSpec *pspec)
{
  GstMavSrc *self = GST_MAV_SRC (object);

  switch (prop_id) {
    case PROP_TRANSPORT:
      self->transport = g_value_get_enum (value);
      gst_mav_src_rebuild_source (self);
      break;
    case PROP_ADDRESS:
      g_free (self->address);
      self->address = g_value_dup_string (value);
      gst_mav_src_apply_source_settings (self);
      break;
    case PROP_HOST:
      g_free (self->host);
      self->host = g_value_dup_string (value);
      gst_mav_src_apply_source_settings (self);
      break;
    case PROP_DEVICE:
      g_free (self->device);
      self->device = g_value_dup_string (value);
      if (self->transport == GST_MAV_SRC_TRANSPORT_SERIAL
          && GST_STATE (GST_ELEMENT (self)) > GST_STATE_NULL) {
        gst_mav_src_rebuild_source (self);
      } else {
        gst_mav_src_apply_source_settings (self);
      }
      break;
    case PROP_BAUDRATE:
      self->baudrate = g_value_get_uint (value);
      gst_mav_src_apply_source_settings (self);
      break;
    case PROP_PORT:
      self->port = g_value_get_int (value);
      gst_mav_src_apply_source_settings (self);
      break;
    default:
      G_OBJECT_WARN_INVALID_PROPERTY_ID (object, prop_id, pspec);
      break;
  }
}

static void
gst_mav_src_get_property (GObject *object, guint prop_id, GValue *value,
    GParamSpec *pspec)
{
  GstMavSrc *self = GST_MAV_SRC (object);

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
gst_mav_src_finalize (GObject *object)
{
  GstMavSrc *self = GST_MAV_SRC (object);

  g_clear_pointer (&self->address, g_free);
  g_clear_pointer (&self->device, g_free);
  g_clear_pointer (&self->host, g_free);

  G_OBJECT_CLASS (gst_mav_src_parent_class)->finalize (object);
}

static void
gst_mav_src_init (GstMavSrc *self)
{
  GstPad *target_pad;
  GstPadTemplate *pad_template;

  self->transport = GST_MAV_SRC_TRANSPORT_UDP;
  self->address = g_strdup ("0.0.0.0");
  self->host = g_strdup ("127.0.0.1");
  self->device = g_strdup ("/dev/ttyUSB0");
  self->baudrate = 115200;
  self->port = 14550;

  self->parser = gst_mav_parser_new ("mav-parser");
  if (self->parser == NULL) {
    GST_ERROR_OBJECT (self, "Failed to create internal MAVLink parser element");
    return;
  }

  gst_bin_add (GST_BIN (self), self->parser);
  if (!gst_mav_src_rebuild_source (self)) {
    return;
  }

  target_pad = gst_element_get_static_pad (self->parser, "src");
  pad_template = gst_static_pad_template_get (&src_template);
  self->srcpad = gst_ghost_pad_new_from_template ("src", target_pad, pad_template);
  gst_object_unref (pad_template);
  gst_object_unref (target_pad);

  gst_element_add_pad (GST_ELEMENT (self), self->srcpad);
}

static void
gst_mav_src_class_init (GstMavSrcClass *klass)
{
  GObjectClass *object_class = G_OBJECT_CLASS (klass);
  GstElementClass *element_class = GST_ELEMENT_CLASS (klass);

  object_class->set_property = gst_mav_src_set_property;
  object_class->get_property = gst_mav_src_get_property;
  object_class->finalize = gst_mav_src_finalize;

    properties[PROP_TRANSPORT] = g_param_spec_enum (
      "transport",
      "Transport",
      "Underlying transport used to receive MAVLink data; UDP, TCP client, TCP server, and serial are implemented today",
      GST_TYPE_MAV_SRC_TRANSPORT,
      GST_MAV_SRC_TRANSPORT_UDP,
      G_PARAM_READWRITE | G_PARAM_STATIC_STRINGS);
  properties[PROP_ADDRESS] = g_param_spec_string (
      "address",
      "Address",
      "Local bind address for UDP and TCP server transports",
      "0.0.0.0",
      G_PARAM_READWRITE | G_PARAM_STATIC_STRINGS);
    properties[PROP_HOST] = g_param_spec_string (
      "host",
      "Host",
      "Remote TCP host for the TCP client transport",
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
      "MAVLink source",
      "Source/Network",
      "Single public ingress element for MAVLink transports with UDP, TCP client, TCP server, and serial support, MAVLink frame validation, and application/x-mavlink output",
      "mavstream contributors");

  gst_element_class_add_pad_template (
      element_class,
      gst_static_pad_template_get (&src_template));
}
