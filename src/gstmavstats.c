#include "gstmavstats.h"

#include "gstmavframeheader.h"

struct _GstMavStats {
  GstElement parent;
  GstPad *sinkpad;
  GstPad *srcpad;
  GMutex lock;
  guint64 frames_total;
  guint64 parsed_frames;
  guint64 unparsed_frames;
  guint64 frames_v1;
  guint64 frames_v2;
  guint32 last_msgid;
  guint8 last_sysid;
  guint8 last_compid;
  GHashTable *msgid_counts;
  GHashTable *sysid_counts;
  GHashTable *compid_counts;
};

enum
{
  PROP_0,
  PROP_STATS,
  N_PROPERTIES,
};

static GParamSpec *properties[N_PROPERTIES];

static void gst_mav_stats_get_property (
    GObject *object,
    guint prop_id,
    GValue *value,
    GParamSpec *pspec);
static void gst_mav_stats_finalize (GObject *object);

G_DEFINE_TYPE (GstMavStats, gst_mav_stats, GST_TYPE_ELEMENT)

GST_ELEMENT_REGISTER_DEFINE (
    mavstats,
    "mavstats",
    GST_RANK_NONE,
    GST_TYPE_MAV_STATS)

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

/* TODO:
 * - Add explicit reset semantics for the accumulated stats property.
 * - Expose per-id counters instead of only distinct msgid/sysid/compid counts.
 * - Optionally emit periodic bus messages so applications do not need to poll.
 */

static void
gst_mav_stats_increment_count (GHashTable *counts, guint key)
{
  guint64 *count;

  count = g_hash_table_lookup (counts, GUINT_TO_POINTER (key));
  if (count == NULL) {
    count = g_new0 (guint64, 1);
    g_hash_table_insert (counts, GUINT_TO_POINTER (key), count);
  }

  (*count)++;
}

static GstStructure *
gst_mav_stats_build_structure (GstMavStats *self)
{
  GstStructure *stats;

  stats = gst_structure_new (
      "mavstats",
      "frames-total",
      G_TYPE_UINT64,
      self->frames_total,
      "parsed-frames",
      G_TYPE_UINT64,
      self->parsed_frames,
      "unparsed-frames",
      G_TYPE_UINT64,
      self->unparsed_frames,
      "mavlink-v1-frames",
      G_TYPE_UINT64,
      self->frames_v1,
      "mavlink-v2-frames",
      G_TYPE_UINT64,
      self->frames_v2,
      "distinct-msgids",
      G_TYPE_UINT,
      g_hash_table_size (self->msgid_counts),
      "distinct-sysids",
      G_TYPE_UINT,
      g_hash_table_size (self->sysid_counts),
      "distinct-compids",
      G_TYPE_UINT,
      g_hash_table_size (self->compid_counts),
      "last-msgid",
      G_TYPE_UINT,
      self->last_msgid,
      "last-sysid",
      G_TYPE_UINT,
      self->last_sysid,
      "last-compid",
      G_TYPE_UINT,
      self->last_compid,
      NULL);

  return stats;
}

static GstFlowReturn
gst_mav_stats_chain (GstPad *pad, GstObject *parent, GstBuffer *buffer)
{
  GstMavStats *self = GST_MAV_STATS (parent);
  GstMavFrameHeader header = {0};

  (void) pad;

  g_mutex_lock (&self->lock);
  self->frames_total++;
  if (gst_mav_frame_header_parse (buffer, &header)) {
    self->parsed_frames++;
    if (header.version == 1) {
      self->frames_v1++;
    } else if (header.version == 2) {
      self->frames_v2++;
    }
    self->last_msgid = header.msgid;
    self->last_sysid = header.sysid;
    self->last_compid = header.compid;
    gst_mav_stats_increment_count (self->msgid_counts, header.msgid);
    gst_mav_stats_increment_count (self->sysid_counts, header.sysid);
    gst_mav_stats_increment_count (self->compid_counts, header.compid);
  } else {
    self->unparsed_frames++;
    GST_WARNING_OBJECT (self, "Could not parse MAVLink header while collecting stats");
  }
  g_mutex_unlock (&self->lock);

  return gst_pad_push (self->srcpad, buffer);
}

static gboolean
gst_mav_stats_sink_event (GstPad *pad, GstObject *parent, GstEvent *event)
{
  return gst_pad_event_default (pad, parent, event);
}

static void
gst_mav_stats_get_property (
    GObject *object,
    guint prop_id,
    GValue *value,
    GParamSpec *pspec)
{
  GstMavStats *self = GST_MAV_STATS (object);

  switch (prop_id) {
    case PROP_STATS:
    {
      GstStructure *stats;

      g_mutex_lock (&self->lock);
      stats = gst_mav_stats_build_structure (self);
      g_mutex_unlock (&self->lock);
      g_value_take_boxed (value, stats);
      break;
    }
    default:
      G_OBJECT_WARN_INVALID_PROPERTY_ID (object, prop_id, pspec);
      break;
  }
}

static void
gst_mav_stats_finalize (GObject *object)
{
  GstMavStats *self = GST_MAV_STATS (object);

  g_clear_pointer (&self->msgid_counts, g_hash_table_unref);
  g_clear_pointer (&self->sysid_counts, g_hash_table_unref);
  g_clear_pointer (&self->compid_counts, g_hash_table_unref);
  g_mutex_clear (&self->lock);

  G_OBJECT_CLASS (gst_mav_stats_parent_class)->finalize (object);
}

static void
gst_mav_stats_init (GstMavStats *self)
{
  g_mutex_init (&self->lock);
  self->msgid_counts = g_hash_table_new_full (g_direct_hash, g_direct_equal, NULL, g_free);
  self->sysid_counts = g_hash_table_new_full (g_direct_hash, g_direct_equal, NULL, g_free);
  self->compid_counts = g_hash_table_new_full (g_direct_hash, g_direct_equal, NULL, g_free);

  self->sinkpad = gst_pad_new_from_static_template (&sink_template, "sink");
  gst_pad_set_event_function (self->sinkpad, gst_mav_stats_sink_event);
  gst_pad_set_chain_function (self->sinkpad, gst_mav_stats_chain);
  gst_element_add_pad (GST_ELEMENT (self), self->sinkpad);

  self->srcpad = gst_pad_new_from_static_template (&src_template, "src");
  gst_element_add_pad (GST_ELEMENT (self), self->srcpad);
}

static void
gst_mav_stats_class_init (GstMavStatsClass *klass)
{
  GObjectClass *object_class = G_OBJECT_CLASS (klass);
  GstElementClass *element_class = GST_ELEMENT_CLASS (klass);

  object_class->get_property = gst_mav_stats_get_property;
  object_class->finalize = gst_mav_stats_finalize;

  properties[PROP_STATS] = g_param_spec_boxed (
      "stats",
      "Stats",
      "Aggregate MAVLink frame statistics collected by the element",
      GST_TYPE_STRUCTURE,
      G_PARAM_READABLE | G_PARAM_STATIC_STRINGS);
  g_object_class_install_properties (object_class, N_PROPERTIES, properties);

  gst_element_class_set_static_metadata (
      element_class,
      "MAVLink statistics",
      "Analysis/Network",
      "Collect aggregate statistics for MAVLink frames while passing them through unchanged",
      "mavstream contributors");
  gst_element_class_add_pad_template (
      element_class,
      gst_static_pad_template_get (&sink_template));
  gst_element_class_add_pad_template (
      element_class,
      gst_static_pad_template_get (&src_template));
}