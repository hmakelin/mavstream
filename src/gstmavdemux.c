#include "gstmavdemux.h"

#include "gstmavframeheader.h"

struct _GstMavDemux {
  GstElement parent;
  GstPad *sinkpad;
  GHashTable *srcpads;
  gchar *stream_id;
  GstCaps *caps;
  GstSegment segment;
  gboolean have_segment;
  GstMavDemuxSplitBy split_by;
};

enum
{
  PROP_0,
  PROP_SPLIT_BY,
  N_PROPERTIES,
};

static GParamSpec *properties[N_PROPERTIES];

static void gst_mav_demux_set_property (
    GObject *object,
    guint prop_id,
    const GValue *value,
    GParamSpec *pspec);
static void gst_mav_demux_get_property (
    GObject *object,
    guint prop_id,
    GValue *value,
    GParamSpec *pspec);
static void gst_mav_demux_finalize (GObject *object);

G_DEFINE_TYPE (GstMavDemux, gst_mav_demux, GST_TYPE_ELEMENT)

GST_ELEMENT_REGISTER_DEFINE (
    mavdemux,
    "mavdemux",
    GST_RANK_NONE,
    GST_TYPE_MAV_DEMUX)

static GstStaticPadTemplate sink_template = GST_STATIC_PAD_TEMPLATE (
    "sink",
    GST_PAD_SINK,
    GST_PAD_ALWAYS,
    GST_STATIC_CAPS ("application/x-mavlink"));

static GstStaticPadTemplate src_template = GST_STATIC_PAD_TEMPLATE (
    "src_%s_%u",
    GST_PAD_SRC,
    GST_PAD_SOMETIMES,
    GST_STATIC_CAPS ("application/x-mavlink"));

GType
gst_mav_demux_split_by_get_type (void)
{
  static GType split_by_type = 0;
  static const GEnumValue values[] = {
    {GST_MAV_DEMUX_SPLIT_BY_MSGID, "Split frames by MAVLink message id", "msgid"},
    {GST_MAV_DEMUX_SPLIT_BY_SYSID, "Split frames by MAVLink system id", "sysid"},
    {GST_MAV_DEMUX_SPLIT_BY_COMPID, "Split frames by MAVLink component id", "compid"},
    {0, NULL, NULL},
  };

  if (split_by_type == 0) {
    split_by_type = g_enum_register_static ("GstMavDemuxSplitBy", values);
  }

  return split_by_type;
}

static const gchar *
gst_mav_demux_split_label (GstMavDemuxSplitBy split_by)
{
  switch (split_by) {
    case GST_MAV_DEMUX_SPLIT_BY_MSGID:
      return "msgid";
    case GST_MAV_DEMUX_SPLIT_BY_SYSID:
      return "sysid";
    case GST_MAV_DEMUX_SPLIT_BY_COMPID:
      return "compid";
    default:
      return "unknown";
  }
}

static guint
gst_mav_demux_route_value (
    GstMavDemux *self,
    const GstMavFrameHeader *header)
{
  switch (self->split_by) {
    case GST_MAV_DEMUX_SPLIT_BY_MSGID:
      return header->msgid;
    case GST_MAV_DEMUX_SPLIT_BY_SYSID:
      return header->sysid;
    case GST_MAV_DEMUX_SPLIT_BY_COMPID:
      return header->compid;
    default:
      return 0;
  }
}

static gboolean
gst_mav_demux_push_stream_start (GstMavDemux *self, GstPad *srcpad)
{
  gchar *pad_name;
  gchar *stream_id;
  gboolean result;

  pad_name = gst_pad_get_name (srcpad);
  if (self->stream_id != NULL) {
    stream_id = g_strdup_printf ("%s/%s", self->stream_id, pad_name);
  } else {
    stream_id = g_strdup_printf ("mavdemux/%s", pad_name);
  }

  result = gst_pad_push_event (srcpad, gst_event_new_stream_start (stream_id));

  g_free (stream_id);
  g_free (pad_name);

  return result;
}

static void
gst_mav_demux_push_sticky_events (GstMavDemux *self, GstPad *srcpad)
{
  if (self->stream_id != NULL) {
    gst_mav_demux_push_stream_start (self, srcpad);
  }

  if (self->caps != NULL) {
    gst_pad_push_event (srcpad, gst_event_new_caps (self->caps));
  }

  if (self->have_segment) {
    gst_pad_push_event (srcpad, gst_event_new_segment (&self->segment));
  }
}

static GstPad *
gst_mav_demux_get_or_create_srcpad (GstMavDemux *self, guint value)
{
  GstPad *srcpad;

  srcpad = g_hash_table_lookup (self->srcpads, GUINT_TO_POINTER (value));
  if (srcpad != NULL) {
    return srcpad;
  }

  srcpad = gst_pad_new_from_static_template (
      &src_template,
      g_strdup_printf ("src_%s_%u", gst_mav_demux_split_label (self->split_by), value));
  gst_pad_set_active (srcpad, TRUE);
  gst_element_add_pad (GST_ELEMENT (self), srcpad);
  g_hash_table_insert (self->srcpads, GUINT_TO_POINTER (value), srcpad);
  gst_mav_demux_push_sticky_events (self, srcpad);

  return srcpad;
}

static void
gst_mav_demux_push_event_to_all (GstMavDemux *self, GstEvent *event)
{
  GHashTableIter iter;
  gpointer value;

  g_hash_table_iter_init (&iter, self->srcpads);
  while (g_hash_table_iter_next (&iter, NULL, &value)) {
    GstPad *srcpad;

    srcpad = GST_PAD (value);
    gst_pad_push_event (srcpad, gst_event_copy (event));
  }
}

static GstFlowReturn
gst_mav_demux_chain (GstPad *pad, GstObject *parent, GstBuffer *buffer)
{
  GstMavDemux *self = GST_MAV_DEMUX (parent);
  GstMavFrameHeader header = {0};
  GstPad *srcpad;
  GstFlowReturn flow;
  guint value;

  (void) pad;

  if (!gst_mav_frame_header_parse (buffer, &header)) {
    GST_WARNING_OBJECT (self, "Dropping buffer with invalid MAVLink header");
    gst_buffer_unref (buffer);
    return GST_FLOW_OK;
  }

  value = gst_mav_demux_route_value (self, &header);
  srcpad = gst_mav_demux_get_or_create_srcpad (self, value);
  if (!gst_pad_is_linked (srcpad)) {
    GST_LOG_OBJECT (
        self,
        "Dropping routed frame for %s=%u because the dynamic pad is not linked",
        gst_mav_demux_split_label (self->split_by),
        value);
    gst_buffer_unref (buffer);
    return GST_FLOW_OK;
  }

  flow = gst_pad_push (srcpad, buffer);
  return flow == GST_FLOW_NOT_LINKED ? GST_FLOW_OK : flow;
}

static gboolean
gst_mav_demux_sink_event (GstPad *pad, GstObject *parent, GstEvent *event)
{
  GstMavDemux *self = GST_MAV_DEMUX (parent);

  (void) pad;

  switch (GST_EVENT_TYPE (event)) {
    case GST_EVENT_STREAM_START:
    {
      const gchar *stream_id = NULL;
      GHashTableIter iter;
      gpointer value;

      gst_event_parse_stream_start (event, &stream_id);
      g_clear_pointer (&self->stream_id, g_free);
      self->stream_id = g_strdup (stream_id);

      g_hash_table_iter_init (&iter, self->srcpads);
      while (g_hash_table_iter_next (&iter, NULL, &value)) {
        gst_mav_demux_push_stream_start (self, GST_PAD (value));
      }

      gst_event_unref (event);
      return TRUE;
    }
    case GST_EVENT_CAPS:
    {
      GstCaps *caps;

      gst_event_parse_caps (event, &caps);
      g_clear_pointer (&self->caps, gst_caps_unref);
      self->caps = gst_caps_copy (caps);
      gst_mav_demux_push_event_to_all (self, event);
      gst_event_unref (event);
      return TRUE;
    }
    case GST_EVENT_SEGMENT:
    {
      const GstSegment *segment;

      gst_event_parse_segment (event, &segment);
      gst_segment_copy_into (segment, &self->segment);
      self->have_segment = TRUE;
      gst_mav_demux_push_event_to_all (self, event);
      gst_event_unref (event);
      return TRUE;
    }
    case GST_EVENT_EOS:
    case GST_EVENT_FLUSH_START:
    case GST_EVENT_FLUSH_STOP:
      gst_mav_demux_push_event_to_all (self, event);
      gst_event_unref (event);
      return TRUE;
    default:
      return gst_pad_event_default (self->sinkpad, parent, event);
  }
}

static void
gst_mav_demux_set_property (
    GObject *object,
    guint prop_id,
    const GValue *value,
    GParamSpec *pspec)
{
  GstMavDemux *self = GST_MAV_DEMUX (object);

  switch (prop_id) {
    case PROP_SPLIT_BY:
      self->split_by = g_value_get_enum (value);
      break;
    default:
      G_OBJECT_WARN_INVALID_PROPERTY_ID (object, prop_id, pspec);
      break;
  }
}

static void
gst_mav_demux_get_property (
    GObject *object,
    guint prop_id,
    GValue *value,
    GParamSpec *pspec)
{
  GstMavDemux *self = GST_MAV_DEMUX (object);

  switch (prop_id) {
    case PROP_SPLIT_BY:
      g_value_set_enum (value, self->split_by);
      break;
    default:
      G_OBJECT_WARN_INVALID_PROPERTY_ID (object, prop_id, pspec);
      break;
  }
}

static void
gst_mav_demux_finalize (GObject *object)
{
  GstMavDemux *self = GST_MAV_DEMUX (object);

  g_clear_pointer (&self->srcpads, g_hash_table_unref);
  g_clear_pointer (&self->stream_id, g_free);
  g_clear_pointer (&self->caps, gst_caps_unref);

  G_OBJECT_CLASS (gst_mav_demux_parent_class)->finalize (object);
}

static void
gst_mav_demux_init (GstMavDemux *self)
{
  self->split_by = GST_MAV_DEMUX_SPLIT_BY_SYSID;
  self->srcpads = g_hash_table_new (g_direct_hash, g_direct_equal);
  gst_segment_init (&self->segment, GST_FORMAT_UNDEFINED);

  self->sinkpad = gst_pad_new_from_static_template (&sink_template, "sink");
  gst_pad_set_event_function (self->sinkpad, gst_mav_demux_sink_event);
  gst_pad_set_chain_function (self->sinkpad, gst_mav_demux_chain);
  gst_element_add_pad (GST_ELEMENT (self), self->sinkpad);
}

static void
gst_mav_demux_class_init (GstMavDemuxClass *klass)
{
  GObjectClass *object_class = G_OBJECT_CLASS (klass);
  GstElementClass *element_class = GST_ELEMENT_CLASS (klass);

  object_class->set_property = gst_mav_demux_set_property;
  object_class->get_property = gst_mav_demux_get_property;
  object_class->finalize = gst_mav_demux_finalize;

  properties[PROP_SPLIT_BY] = g_param_spec_enum (
      "split-by",
      "Split By",
      "MAVLink header field used to route frames onto dynamic source pads",
      GST_TYPE_MAV_DEMUX_SPLIT_BY,
      GST_MAV_DEMUX_SPLIT_BY_SYSID,
      G_PARAM_READWRITE | G_PARAM_STATIC_STRINGS);
  g_object_class_install_properties (object_class, N_PROPERTIES, properties);

  gst_element_class_set_static_metadata (
      element_class,
      "MAVLink demux",
      "Demux/Network",
      "Route MAVLink frames to dynamic pads by message id, system id, or component id",
      "mavstream contributors");
  gst_element_class_add_pad_template (
      element_class,
      gst_static_pad_template_get (&sink_template));
  gst_element_class_add_pad_template (
      element_class,
      gst_static_pad_template_get (&src_template));
}