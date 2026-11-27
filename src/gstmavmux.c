#include "gstmavmux.h"

typedef struct {
  gboolean stream_started;
  gboolean have_segment;
  gboolean eos;
  GstSegment segment;
} GstMavMuxSinkState;

struct _GstMavMux {
  GstElement parent;
  GstPad *srcpad;
  GHashTable *sink_states;
  GMutex lock;
  guint next_pad_id;
  guint stream_id;
  GstCaps *caps;
  GstSegment segment;
  gboolean have_segment;
  gboolean output_stream_started;
  gboolean output_eos;
};

G_DEFINE_TYPE (GstMavMux, gst_mav_mux, GST_TYPE_ELEMENT)

GST_ELEMENT_REGISTER_DEFINE (
    mavmux,
    "mavmux",
    GST_RANK_NONE,
    GST_TYPE_MAV_MUX)

static GstStaticPadTemplate sink_template = GST_STATIC_PAD_TEMPLATE (
    "sink_%u",
    GST_PAD_SINK,
    GST_PAD_REQUEST,
    GST_STATIC_CAPS ("application/x-mavlink"));

static GstStaticPadTemplate src_template = GST_STATIC_PAD_TEMPLATE (
    "src",
    GST_PAD_SRC,
    GST_PAD_ALWAYS,
    GST_STATIC_CAPS ("application/x-mavlink"));

static GstMavMuxSinkState *
gst_mav_mux_get_sink_state (GstMavMux *self, GstPad *pad)
{
  return g_hash_table_lookup (self->sink_states, pad);
}

static gboolean
gst_mav_mux_push_stream_start (GstMavMux *self)
{
  gchar *stream_id;
  gboolean result;

  if (self->output_stream_started) {
    return TRUE;
  }
    stream_id = g_strdup_printf (
      "mavmux-%p-%u", (void *) self, self->stream_id++);
  result = gst_pad_push_event (self->srcpad, gst_event_new_stream_start (stream_id));
  g_free (stream_id);
  if (result) {
    self->output_stream_started = TRUE;
  }
  return result;
}

static gboolean
gst_mav_mux_sink_event (GstPad *pad, GstObject *parent, GstEvent *event)
{
  GstMavMux *self = GST_MAV_MUX (parent);
  GstMavMuxSinkState *state;
  gboolean result = TRUE;

  g_mutex_lock (&self->lock);
  state = gst_mav_mux_get_sink_state (self, pad);
  if (state == NULL) {
    g_mutex_unlock (&self->lock);
    gst_event_unref (event);
    return FALSE;
  }

  switch (GST_EVENT_TYPE (event)) {
    case GST_EVENT_STREAM_START:
      state->stream_started = TRUE;
      result = gst_mav_mux_push_stream_start (self);
      gst_event_unref (event);
      break;

    case GST_EVENT_CAPS: {
      GstCaps *caps;
      GstCaps *template_caps;
      gst_event_parse_caps (event, &caps);
      template_caps = gst_static_pad_template_get_caps (&sink_template);
      if (!gst_caps_can_intersect (caps, template_caps)) {
        GST_ELEMENT_ERROR (self, CORE, NEGOTIATION,
            ("mavmux accepts only application/x-mavlink"), (NULL));
        result = FALSE;
      } else if (self->caps != NULL && !gst_caps_is_equal (self->caps, caps)) {
        GST_ELEMENT_ERROR (self, CORE, NEGOTIATION,
            ("All mavmux inputs must use identical caps"),
            ("received %" GST_PTR_FORMAT ", expected %" GST_PTR_FORMAT,
                (gpointer) caps, (gpointer) self->caps));
        result = FALSE;
      } else if (self->caps == NULL) {
        self->caps = gst_caps_copy (caps);
        result = gst_pad_push_event (self->srcpad, gst_event_new_caps (caps));
      }
      gst_caps_unref (template_caps);
      gst_event_unref (event);
      break;
    }

    case GST_EVENT_SEGMENT: {
      const GstSegment *segment;
      gst_event_parse_segment (event, &segment);
      if (segment->format != GST_FORMAT_TIME) {
        GST_ELEMENT_ERROR (self, STREAM, FORMAT,
            ("mavmux requires time-format segments"), (NULL));
        result = FALSE;
      } else if (self->have_segment
          && !gst_segment_is_equal (&self->segment, segment)) {
        GST_ELEMENT_ERROR (self, STREAM, FORMAT,
            ("All mavmux inputs must use identical segments"), (NULL));
        result = FALSE;
      } else {
        gst_segment_copy_into (segment, &state->segment);
        state->have_segment = TRUE;
        if (!self->have_segment) {
          gst_segment_copy_into (segment, &self->segment);
          self->have_segment = TRUE;
          result = gst_pad_push_event (self->srcpad,
              gst_event_new_segment (&self->segment));
        }
      }
      gst_event_unref (event);
      break;
    }

    case GST_EVENT_EOS: {
      GHashTableIter iter;
      gpointer value;
      gboolean all_eos = TRUE;

      state->eos = TRUE;
      g_hash_table_iter_init (&iter, self->sink_states);
      while (g_hash_table_iter_next (&iter, NULL, &value)) {
        if (!((GstMavMuxSinkState *) value)->eos) {
          all_eos = FALSE;
          break;
        }
      }
      if (all_eos && !self->output_eos && g_hash_table_size (self->sink_states) > 0) {
        self->output_eos = TRUE;
        result = gst_pad_push_event (self->srcpad, gst_event_new_eos ());
      }
      gst_event_unref (event);
      break;
    }

    case GST_EVENT_FLUSH_START:
    case GST_EVENT_FLUSH_STOP:
      result = gst_pad_push_event (self->srcpad, gst_event_copy (event));
      gst_event_unref (event);
      break;

    default:
      gst_event_unref (event);
      break;
  }

  g_mutex_unlock (&self->lock);
  return result;
}

static GstFlowReturn
gst_mav_mux_chain (GstPad *pad, GstObject *parent, GstBuffer *buffer)
{
  GstMavMux *self = GST_MAV_MUX (parent);
  GstMavMuxSinkState *state;
  GstFlowReturn flow;

  g_mutex_lock (&self->lock);
  state = gst_mav_mux_get_sink_state (self, pad);
  if (state == NULL || state->eos || self->output_eos) {
    g_mutex_unlock (&self->lock);
    gst_buffer_unref (buffer);
    return GST_FLOW_EOS;
  }
  if (self->caps == NULL || !self->have_segment) {
    GST_ELEMENT_ERROR (self, CORE, NEGOTIATION,
        ("mavmux received a frame before caps and segment negotiation"), (NULL));
    g_mutex_unlock (&self->lock);
    gst_buffer_unref (buffer);
    return GST_FLOW_NOT_NEGOTIATED;
  }

  flow = gst_pad_push (self->srcpad, buffer);
  g_mutex_unlock (&self->lock);
  return flow == GST_FLOW_NOT_LINKED ? GST_FLOW_OK : flow;
}

static GstPad *
gst_mav_mux_request_new_pad (
    GstElement *element,
    GstPadTemplate *templ,
    const gchar *name,
    const GstCaps *caps)
{
  GstMavMux *self = GST_MAV_MUX (element);
  GstMavMuxSinkState *state;
  GstPad *pad;
  gchar *generated_name = NULL;

  (void) caps;

  g_mutex_lock (&self->lock);
  if (name == NULL) {
    generated_name = g_strdup_printf ("sink_%u", self->next_pad_id++);
    name = generated_name;
  }
  pad = gst_pad_new_from_template (templ, name);
  if (pad == NULL) {
    g_mutex_unlock (&self->lock);
    g_free (generated_name);
    return NULL;
  }
  state = g_new0 (GstMavMuxSinkState, 1);
  gst_segment_init (&state->segment, GST_FORMAT_UNDEFINED);
  gst_pad_set_chain_function (pad, GST_DEBUG_FUNCPTR (gst_mav_mux_chain));
  gst_pad_set_event_function (pad, GST_DEBUG_FUNCPTR (gst_mav_mux_sink_event));
  g_hash_table_insert (self->sink_states, pad, state);
  if (!gst_element_add_pad (element, pad)) {
    g_hash_table_remove (self->sink_states, pad);
    gst_object_unref (pad);
    pad = NULL;
  }
  g_mutex_unlock (&self->lock);
  g_free (generated_name);
  return pad;
}

static void
gst_mav_mux_release_pad (GstElement *element, GstPad *pad)
{
  GstMavMux *self = GST_MAV_MUX (element);

  g_mutex_lock (&self->lock);
  g_hash_table_remove (self->sink_states, pad);
  gst_pad_set_active (pad, FALSE);
  gst_element_remove_pad (element, pad);
  g_mutex_unlock (&self->lock);
}

static GstStateChangeReturn
gst_mav_mux_change_state (GstElement *element, GstStateChange transition)
{
  GstMavMux *self = GST_MAV_MUX (element);
  GstStateChangeReturn result;

  if (transition == GST_STATE_CHANGE_READY_TO_PAUSED) {
    GHashTableIter iter;
    gpointer value;
    g_mutex_lock (&self->lock);
    self->output_stream_started = FALSE;
    self->output_eos = FALSE;
    self->have_segment = FALSE;
    gst_segment_init (&self->segment, GST_FORMAT_UNDEFINED);
    g_clear_pointer (&self->caps, gst_caps_unref);
    g_hash_table_iter_init (&iter, self->sink_states);
    while (g_hash_table_iter_next (&iter, NULL, &value)) {
      GstMavMuxSinkState *state = value;
      state->stream_started = FALSE;
      state->have_segment = FALSE;
      state->eos = FALSE;
      gst_segment_init (&state->segment, GST_FORMAT_UNDEFINED);
    }
    g_mutex_unlock (&self->lock);
  }

  result = GST_ELEMENT_CLASS (gst_mav_mux_parent_class)->change_state (
      element, transition);
  return result;
}

static void
gst_mav_mux_finalize (GObject *object)
{
  GstMavMux *self = GST_MAV_MUX (object);

  g_hash_table_unref (self->sink_states);
  g_clear_pointer (&self->caps, gst_caps_unref);
  g_mutex_clear (&self->lock);
  G_OBJECT_CLASS (gst_mav_mux_parent_class)->finalize (object);
}

static void
gst_mav_mux_class_init (GstMavMuxClass *klass)
{
  GObjectClass *object_class = G_OBJECT_CLASS (klass);
  GstElementClass *element_class = GST_ELEMENT_CLASS (klass);

  object_class->finalize = gst_mav_mux_finalize;
  element_class->request_new_pad = gst_mav_mux_request_new_pad;
  element_class->release_pad = gst_mav_mux_release_pad;
  element_class->change_state = gst_mav_mux_change_state;
  gst_element_class_add_static_pad_template (element_class, &sink_template);
  gst_element_class_add_static_pad_template (element_class, &src_template);
  gst_element_class_set_static_metadata (
      element_class,
      "MAVLink stream mux",
      "Mux/Network",
      "Combines multiple application/x-mavlink inputs onto one output stream",
      "mavstream contributors");
}

static void
gst_mav_mux_init (GstMavMux *self)
{
  g_mutex_init (&self->lock);
  self->sink_states = g_hash_table_new_full (
      g_direct_hash, g_direct_equal, NULL, g_free);
  gst_segment_init (&self->segment, GST_FORMAT_UNDEFINED);
  self->srcpad = gst_pad_new_from_static_template (&src_template, "src");
  gst_element_add_pad (GST_ELEMENT (self), self->srcpad);
}