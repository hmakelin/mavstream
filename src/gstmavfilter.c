#include "gstmavfilter.h"

#include "gstmavframeheader.h"

struct _GstMavFilter {
  GstElement parent;
  GstPad *sinkpad;
  GstPad *srcpad;
  gchar *allow_msgids;
  gchar *drop_msgids;
  gchar *allow_sysids;
  gchar *drop_sysids;
  gchar *allow_compids;
  gchar *drop_compids;
  GHashTable *allowed_ids;
  GHashTable *dropped_ids;
  GHashTable *allowed_sysids;
  GHashTable *dropped_sysids;
  GHashTable *allowed_compids;
  GHashTable *dropped_compids;
};

enum
{
  PROP_0,
  PROP_ALLOW_MSGIDS,
  PROP_DROP_MSGIDS,
  PROP_ALLOW_SYSIDS,
  PROP_DROP_SYSIDS,
  PROP_ALLOW_COMPIDS,
  PROP_DROP_COMPIDS,
  N_PROPERTIES,
};

static GParamSpec *properties[N_PROPERTIES];

G_DEFINE_TYPE (GstMavFilter, gst_mav_filter, GST_TYPE_ELEMENT)

GST_ELEMENT_REGISTER_DEFINE (
    mavfilter,
    "mavfilter",
    GST_RANK_NONE,
    GST_TYPE_MAV_FILTER)

static GstStaticPadTemplate sink_template = GST_STATIC_PAD_TEMPLATE (
    "sink",
    GST_PAD_SINK,
    GST_PAD_ALWAYS,
    GST_STATIC_CAPS ("application/x-mavlink"));

static GstStaticPadTemplate src_template = GST_STATIC_PAD_TEMPLATE (
    "src",
    GST_PAD_SRC,
    GST_PAD_ALWAYS,
    GST_STATIC_CAPS ("application/x-mavlink"));

static void gst_mav_filter_set_property (
    GObject *object,
    guint prop_id,
    const GValue *value,
    GParamSpec *pspec);
static void gst_mav_filter_get_property (
    GObject *object,
    guint prop_id,
    GValue *value,
    GParamSpec *pspec);
static void gst_mav_filter_finalize (GObject *object);

static GHashTable *
gst_mav_filter_parse_id_list (
    const gchar *value,
  const gchar *property_name,
  guint max_value)
{
  GHashTable *ids;
  gchar **tokens;
  guint index;

  ids = g_hash_table_new (g_direct_hash, g_direct_equal);
  if (value == NULL || *value == '\0') {
    return ids;
  }

  tokens = g_strsplit (value, ",", -1);
  for (index = 0; tokens[index] != NULL; index++) {
    gchar *token;
    gchar *end = NULL;
    guint64 parsed;

    token = g_strstrip (tokens[index]);
    if (*token == '\0') {
      continue;
    }

    parsed = g_ascii_strtoull (token, &end, 10);
    if (end == token || *end != '\0' || parsed > max_value) {
      GST_WARNING (
        "%s contains invalid id '%s'; ignoring entry",
          property_name,
          token);
      continue;
    }

    g_hash_table_add (ids, GUINT_TO_POINTER ((guint) parsed));
  }

  g_strfreev (tokens);

  return ids;
}

static gboolean
gst_mav_filter_value_is_dropped (
    GHashTable *allowed_values,
    GHashTable *dropped_values,
    guint value)
{
  if (g_hash_table_contains (dropped_values, GUINT_TO_POINTER (value))) {
    return TRUE;
  }

  if (g_hash_table_size (allowed_values) == 0) {
    return FALSE;
  }

  return !g_hash_table_contains (allowed_values, GUINT_TO_POINTER (value));
}

static gboolean
gst_mav_filter_should_drop (
    GstMavFilter *self,
    const GstMavFrameHeader *fields)
{
  return gst_mav_filter_value_is_dropped (
          self->allowed_ids,
          self->dropped_ids,
          fields->msgid)
      || gst_mav_filter_value_is_dropped (
          self->allowed_sysids,
          self->dropped_sysids,
          fields->sysid)
      || gst_mav_filter_value_is_dropped (
          self->allowed_compids,
          self->dropped_compids,
          fields->compid);
}

static GstFlowReturn
gst_mav_filter_chain (GstPad *pad, GstObject *parent, GstBuffer *buffer)
{
  GstMavFilter *self = GST_MAV_FILTER (parent);
  GstMavFrameHeader fields = {0};

  (void) pad;

  if (!gst_mav_frame_header_parse (buffer, &fields)) {
    GST_WARNING_OBJECT (self, "Dropping buffer with invalid MAVLink header");
    gst_buffer_unref (buffer);
    return GST_FLOW_OK;
  }

  if (gst_mav_filter_should_drop (self, &fields)) {
    GST_LOG_OBJECT (
        self,
        "Dropped MAVLink v%u frame msgid=%u sysid=%u compid=%u",
        fields.version,
        fields.msgid,
        fields.sysid,
        fields.compid);
    gst_buffer_unref (buffer);
    return GST_FLOW_OK;
  }

  return gst_pad_push (self->srcpad, buffer);
}

static gboolean
gst_mav_filter_sink_event (GstPad *pad, GstObject *parent, GstEvent *event)
{
  return gst_pad_event_default (pad, parent, event);
}

static void
gst_mav_filter_set_property (
    GObject *object,
    guint prop_id,
    const GValue *value,
    GParamSpec *pspec)
{
  GstMavFilter *self = GST_MAV_FILTER (object);
  const gchar *string_value;

  string_value = g_value_get_string (value);

  switch (prop_id) {
    case PROP_ALLOW_MSGIDS:
      g_clear_pointer (&self->allow_msgids, g_free);
      g_clear_pointer (&self->allowed_ids, g_hash_table_unref);
      self->allow_msgids = g_strdup (string_value);
      self->allowed_ids = gst_mav_filter_parse_id_list (string_value, "allow-msgids", 0xFFFFFFu);
      break;
    case PROP_DROP_MSGIDS:
      g_clear_pointer (&self->drop_msgids, g_free);
      g_clear_pointer (&self->dropped_ids, g_hash_table_unref);
      self->drop_msgids = g_strdup (string_value);
      self->dropped_ids = gst_mav_filter_parse_id_list (string_value, "drop-msgids", 0xFFFFFFu);
      break;
    case PROP_ALLOW_SYSIDS:
      g_clear_pointer (&self->allow_sysids, g_free);
      g_clear_pointer (&self->allowed_sysids, g_hash_table_unref);
      self->allow_sysids = g_strdup (string_value);
      self->allowed_sysids = gst_mav_filter_parse_id_list (string_value, "allow-sysids", 0xFFu);
      break;
    case PROP_DROP_SYSIDS:
      g_clear_pointer (&self->drop_sysids, g_free);
      g_clear_pointer (&self->dropped_sysids, g_hash_table_unref);
      self->drop_sysids = g_strdup (string_value);
      self->dropped_sysids = gst_mav_filter_parse_id_list (string_value, "drop-sysids", 0xFFu);
      break;
    case PROP_ALLOW_COMPIDS:
      g_clear_pointer (&self->allow_compids, g_free);
      g_clear_pointer (&self->allowed_compids, g_hash_table_unref);
      self->allow_compids = g_strdup (string_value);
      self->allowed_compids = gst_mav_filter_parse_id_list (string_value, "allow-compids", 0xFFu);
      break;
    case PROP_DROP_COMPIDS:
      g_clear_pointer (&self->drop_compids, g_free);
      g_clear_pointer (&self->dropped_compids, g_hash_table_unref);
      self->drop_compids = g_strdup (string_value);
      self->dropped_compids = gst_mav_filter_parse_id_list (string_value, "drop-compids", 0xFFu);
      break;
    default:
      G_OBJECT_WARN_INVALID_PROPERTY_ID (object, prop_id, pspec);
      break;
  }
}

static void
gst_mav_filter_get_property (
    GObject *object,
    guint prop_id,
    GValue *value,
    GParamSpec *pspec)
{
  GstMavFilter *self = GST_MAV_FILTER (object);

  switch (prop_id) {
    case PROP_ALLOW_MSGIDS:
      g_value_set_string (value, self->allow_msgids);
      break;
    case PROP_DROP_MSGIDS:
      g_value_set_string (value, self->drop_msgids);
      break;
    case PROP_ALLOW_SYSIDS:
      g_value_set_string (value, self->allow_sysids);
      break;
    case PROP_DROP_SYSIDS:
      g_value_set_string (value, self->drop_sysids);
      break;
    case PROP_ALLOW_COMPIDS:
      g_value_set_string (value, self->allow_compids);
      break;
    case PROP_DROP_COMPIDS:
      g_value_set_string (value, self->drop_compids);
      break;
    default:
      G_OBJECT_WARN_INVALID_PROPERTY_ID (object, prop_id, pspec);
      break;
  }
}

static void
gst_mav_filter_finalize (GObject *object)
{
  GstMavFilter *self = GST_MAV_FILTER (object);

  g_clear_pointer (&self->allow_msgids, g_free);
  g_clear_pointer (&self->drop_msgids, g_free);
  g_clear_pointer (&self->allow_sysids, g_free);
  g_clear_pointer (&self->drop_sysids, g_free);
  g_clear_pointer (&self->allow_compids, g_free);
  g_clear_pointer (&self->drop_compids, g_free);
  g_clear_pointer (&self->allowed_ids, g_hash_table_unref);
  g_clear_pointer (&self->dropped_ids, g_hash_table_unref);
  g_clear_pointer (&self->allowed_sysids, g_hash_table_unref);
  g_clear_pointer (&self->dropped_sysids, g_hash_table_unref);
  g_clear_pointer (&self->allowed_compids, g_hash_table_unref);
  g_clear_pointer (&self->dropped_compids, g_hash_table_unref);

  G_OBJECT_CLASS (gst_mav_filter_parent_class)->finalize (object);
}

static void
gst_mav_filter_init (GstMavFilter *self)
{
  self->allowed_ids = g_hash_table_new (g_direct_hash, g_direct_equal);
  self->dropped_ids = g_hash_table_new (g_direct_hash, g_direct_equal);
  self->allowed_sysids = g_hash_table_new (g_direct_hash, g_direct_equal);
  self->dropped_sysids = g_hash_table_new (g_direct_hash, g_direct_equal);
  self->allowed_compids = g_hash_table_new (g_direct_hash, g_direct_equal);
  self->dropped_compids = g_hash_table_new (g_direct_hash, g_direct_equal);

  self->sinkpad = gst_pad_new_from_static_template (&sink_template, "sink");
  gst_pad_set_event_function (self->sinkpad, gst_mav_filter_sink_event);
  gst_pad_set_chain_function (self->sinkpad, gst_mav_filter_chain);
  gst_element_add_pad (GST_ELEMENT (self), self->sinkpad);

  self->srcpad = gst_pad_new_from_static_template (&src_template, "src");
  gst_element_add_pad (GST_ELEMENT (self), self->srcpad);
}

static void
gst_mav_filter_class_init (GstMavFilterClass *klass)
{
  GObjectClass *object_class = G_OBJECT_CLASS (klass);
  GstElementClass *element_class = GST_ELEMENT_CLASS (klass);

  object_class->set_property = gst_mav_filter_set_property;
  object_class->get_property = gst_mav_filter_get_property;
  object_class->finalize = gst_mav_filter_finalize;

  properties[PROP_ALLOW_MSGIDS] = g_param_spec_string (
    "allow-msgids",
    "Allow Message IDs",
    "Comma-separated MAVLink message ids to pass; empty means allow all",
    NULL,
    G_PARAM_READWRITE | G_PARAM_STATIC_STRINGS);
  properties[PROP_DROP_MSGIDS] = g_param_spec_string (
    "drop-msgids",
    "Drop Message IDs",
    "Comma-separated MAVLink message ids to drop; overrides allow-msgids",
    NULL,
    G_PARAM_READWRITE | G_PARAM_STATIC_STRINGS);
  properties[PROP_ALLOW_SYSIDS] = g_param_spec_string (
    "allow-sysids",
    "Allow System IDs",
    "Comma-separated MAVLink system ids to pass; empty means allow all",
    NULL,
    G_PARAM_READWRITE | G_PARAM_STATIC_STRINGS);
  properties[PROP_DROP_SYSIDS] = g_param_spec_string (
    "drop-sysids",
    "Drop System IDs",
    "Comma-separated MAVLink system ids to drop; overrides allow-sysids",
    NULL,
    G_PARAM_READWRITE | G_PARAM_STATIC_STRINGS);
  properties[PROP_ALLOW_COMPIDS] = g_param_spec_string (
    "allow-compids",
    "Allow Component IDs",
    "Comma-separated MAVLink component ids to pass; empty means allow all",
    NULL,
    G_PARAM_READWRITE | G_PARAM_STATIC_STRINGS);
  properties[PROP_DROP_COMPIDS] = g_param_spec_string (
    "drop-compids",
    "Drop Component IDs",
    "Comma-separated MAVLink component ids to drop; overrides allow-compids",
    NULL,
    G_PARAM_READWRITE | G_PARAM_STATIC_STRINGS);
  g_object_class_install_properties (object_class, N_PROPERTIES, properties);

  gst_element_class_set_static_metadata (
      element_class,
      "MAVLink filter",
      "Filter/Network",
    "Filter MAVLink frames by message id, system id, and component id",
      "mavstream contributors");

  gst_element_class_add_pad_template (
      element_class,
      gst_static_pad_template_get (&sink_template));
  gst_element_class_add_pad_template (
      element_class,
      gst_static_pad_template_get (&src_template));
}
