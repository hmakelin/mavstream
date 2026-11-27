#include "gstmavparser.h"

#include "gstmavframeparser.h"

struct _GstMavParser {
  GstElement parent;
  GstPad *sinkpad;
  GstPad *srcpad;
  GstMavFrameParser *parser;
  gboolean caps_sent;
};

G_DEFINE_TYPE (GstMavParser, gst_mav_parser, GST_TYPE_ELEMENT)

GST_ELEMENT_REGISTER_DEFINE (mavparse, "mavparse", GST_RANK_NONE, GST_TYPE_MAV_PARSER)

static GstStaticPadTemplate sink_template = GST_STATIC_PAD_TEMPLATE (
    "sink",
    GST_PAD_SINK,
    GST_PAD_ALWAYS,
    GST_STATIC_CAPS_ANY);

static GstStaticPadTemplate src_template = GST_STATIC_PAD_TEMPLATE (
    "src",
    GST_PAD_SRC,
    GST_PAD_ALWAYS,
    GST_STATIC_CAPS ("application/x-mavlink"));

static GstFlowReturn gst_mav_parser_chain (
    GstPad *pad,
    GstObject *parent,
    GstBuffer *buffer);
static gboolean gst_mav_parser_sink_event (
    GstPad *pad,
    GstObject *parent,
    GstEvent *event);
static void gst_mav_parser_finalize (GObject *object);

GstElement *
gst_mav_parser_new (const gchar *name)
{
  return g_object_new (GST_TYPE_MAV_PARSER, "name", name, NULL);
}

static GstFlowReturn
gst_mav_parser_chain (GstPad *pad, GstObject *parent, GstBuffer *buffer)
{
  GstMavParser *self = GST_MAV_PARSER (parent);
  GstFlowReturn flow = GST_FLOW_OK;

  (void) pad;

  gst_mav_frame_parser_push_buffer (self->parser, buffer);
  gst_buffer_unref (buffer);

  while (flow == GST_FLOW_OK) {
    GstBuffer *frame = NULL;
    guint32 msgid = 0;
    guint8 version = 0;
    guint dropped_bytes = 0;
    gchar *reason = NULL;
    GstMavFrameParserResult result;

    result = gst_mav_frame_parser_next (
        self->parser,
        &frame,
        &msgid,
        &version,
        &dropped_bytes,
        &reason);

    if (result == GST_MAV_FRAME_PARSER_NEED_MORE_DATA) {
      break;
    }

    if (result == GST_MAV_FRAME_PARSER_DROPPED_BYTES) {
      GST_WARNING_OBJECT (
          self,
          "Discarded %u byte(s) while parsing MAVLink stream: %s",
          dropped_bytes,
          reason != NULL ? reason : "parser recovery");
      g_free (reason);
      continue;
    }

    if (!self->caps_sent) {
      GstCaps *caps = gst_caps_new_empty_simple ("application/x-mavlink");

      self->caps_sent = gst_pad_push_event (self->srcpad, gst_event_new_caps (caps));
      gst_caps_unref (caps);

      if (!self->caps_sent) {
        gst_buffer_unref (frame);
        return GST_FLOW_NOT_NEGOTIATED;
      }
    }

    GST_LOG_OBJECT (
        self,
        "Parsed MAVLink v%u frame for message id %u",
        version,
        msgid);
    flow = gst_pad_push (self->srcpad, frame);
  }

  return flow;
}

static gboolean
gst_mav_parser_sink_event (GstPad *pad, GstObject *parent, GstEvent *event)
{
  GstMavParser *self = GST_MAV_PARSER (parent);

  (void) pad;

  switch (GST_EVENT_TYPE (event)) {
    case GST_EVENT_CAPS:
    {
      GstCaps *caps;
      gboolean result;

      caps = gst_caps_new_empty_simple ("application/x-mavlink");
      result = gst_pad_push_event (self->srcpad, gst_event_new_caps (caps));
      gst_caps_unref (caps);
      gst_event_unref (event);
      self->caps_sent = result;

      return result;
    }
    case GST_EVENT_SEGMENT:
      if (!self->caps_sent) {
        GstCaps *caps;

        caps = gst_caps_new_empty_simple ("application/x-mavlink");
        self->caps_sent = gst_pad_push_event (self->srcpad, gst_event_new_caps (caps));
        gst_caps_unref (caps);
        if (!self->caps_sent) {
          gst_event_unref (event);
          return FALSE;
        }
      }
      break;
    case GST_EVENT_FLUSH_STOP:
      gst_mav_frame_parser_reset (self->parser);
      self->caps_sent = FALSE;
      break;
    default:
      break;
  }

  return gst_pad_event_default (self->sinkpad, parent, event);
}

static void
gst_mav_parser_init (GstMavParser *self)
{
  self->parser = gst_mav_frame_parser_new ();
  self->caps_sent = FALSE;

  self->sinkpad = gst_pad_new_from_static_template (&sink_template, "sink");
  gst_pad_set_event_function (self->sinkpad, gst_mav_parser_sink_event);
  gst_pad_set_chain_function (self->sinkpad, gst_mav_parser_chain);
  gst_element_add_pad (GST_ELEMENT (self), self->sinkpad);

  self->srcpad = gst_pad_new_from_static_template (&src_template, "src");
  gst_element_add_pad (GST_ELEMENT (self), self->srcpad);
}

static void
gst_mav_parser_finalize (GObject *object)
{
  GstMavParser *self = GST_MAV_PARSER (object);

  gst_mav_frame_parser_free (self->parser);
  self->parser = NULL;

  G_OBJECT_CLASS (gst_mav_parser_parent_class)->finalize (object);
}

static void
gst_mav_parser_class_init (GstMavParserClass *klass)
{
  GObjectClass *object_class = G_OBJECT_CLASS (klass);
  GstElementClass *element_class = GST_ELEMENT_CLASS (klass);

  object_class->finalize = gst_mav_parser_finalize;

  gst_element_class_set_static_metadata (
      element_class,
      "MAVLink parser",
      "Codec/Parser/Network",
      "Adapter-backed MAVLink frame parser that converts raw byte streams into validated application/x-mavlink frames",
      "mavstream contributors");
  gst_element_class_add_pad_template (
      element_class,
      gst_static_pad_template_get (&sink_template));
  gst_element_class_add_pad_template (
      element_class,
      gst_static_pad_template_get (&src_template));
}