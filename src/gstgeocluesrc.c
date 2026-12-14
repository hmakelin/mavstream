#include "gstgeocluesrc.h"
#include "gstmavframeparser.h"

#include <gio/gio.h>
#include <math.h>
#include <float.h>

#define GEO_SERVICE "org.freedesktop.GeoClue2"
#define GEO_MANAGER_PATH "/org/freedesktop/GeoClue2/Manager"
#define GEO_MANAGER GEO_SERVICE ".Manager"
#define GEO_CLIENT GEO_SERVICE ".Client"
#define GEO_LOCATION GEO_SERVICE ".Location"
#define DBUS_PROPERTIES "org.freedesktop.DBus.Properties"
#define MAX_PENDING 256

struct _GstGeoclueSrc {
  GstPushSrc parent;
  gchar *desktop_id;
  guint accuracy, distance, interval, timeout, sysid, compid;
  GMainContext *context;
  GDBusConnection *bus;
  GCancellable *cancel;
  GMutex mutex;
  gboolean unlocked, lost;
  gchar *client_path;
  guint location_subscription, owner_subscription;
  GQueue locations;
  guint8 sequence;
};

enum {
  PROP_0, PROP_DESKTOP_ID, PROP_ACCURACY, PROP_DISTANCE, PROP_INTERVAL,
  PROP_TIMEOUT, PROP_SYSID, PROP_COMPID
};

G_DEFINE_TYPE (GstGeoclueSrc, gst_geoclue_src, GST_TYPE_PUSH_SRC)
GST_ELEMENT_REGISTER_DEFINE (geocluesrc, "geocluesrc", GST_RANK_NONE, GST_TYPE_GEOCLUE_SRC)

static GstStaticPadTemplate src_template = GST_STATIC_PAD_TEMPLATE (
    "src", GST_PAD_SRC, GST_PAD_ALWAYS, GST_STATIC_CAPS ("application/x-mavlink"));

static GVariant *
geoclue_call (GstGeoclueSrc *self, const gchar *path, const gchar *interface,
    const gchar *method, GVariant *parameters, const GVariantType *reply_type,
    GCancellable *cancel, gint timeout, GError **error)
{
  return g_dbus_connection_call_sync (self->bus, GEO_SERVICE, path, interface,
      method, parameters, reply_type, G_DBUS_CALL_FLAGS_NONE, timeout, cancel, error);
}

static void
location_updated (GDBusConnection *connection, const gchar *sender,
    const gchar *path, const gchar *interface, const gchar *signal,
    GVariant *parameters, gpointer data)
{
  GstGeoclueSrc *self = GST_GEOCLUE_SRC (data);
  const gchar *old_path, *new_path;
  (void) connection; (void) sender; (void) path; (void) interface; (void) signal;
  if (!g_variant_is_of_type (parameters, G_VARIANT_TYPE ("(oo)")))
    return;
  g_variant_get (parameters, "(&o&o)", &old_path, &new_path);
  if (g_str_equal (new_path, "/"))
    return;
  if (g_queue_get_length (&self->locations) >= MAX_PENDING) {
    g_free (g_queue_pop_head (&self->locations));
    GST_WARNING_OBJECT (self, "GeoClue update queue full; dropping oldest update");
  }
  g_queue_push_tail (&self->locations, g_strdup (new_path));
}

static void
owner_changed (GDBusConnection *connection, const gchar *sender,
    const gchar *path, const gchar *interface, const gchar *signal,
    GVariant *parameters, gpointer data)
{
  GstGeoclueSrc *self = GST_GEOCLUE_SRC (data);
  const gchar *name, *old_owner, *new_owner;
  (void) connection; (void) sender; (void) path; (void) interface; (void) signal;
  g_variant_get (parameters, "(&s&s&s)", &name, &old_owner, &new_owner);
  if (*old_owner != '\0' && g_strcmp0 (old_owner, new_owner) != 0)
    self->lost = TRUE;
}

static void
bus_closed (GDBusConnection *connection, gboolean remote_peer_vanished,
    GError *error, gpointer data)
{
  GstGeoclueSrc *self = GST_GEOCLUE_SRC (data);
  (void) connection; (void) remote_peer_vanished; (void) error;
  self->lost = TRUE;
}

static void
disconnect_client (GstGeoclueSrc *self)
{
  GVariant *reply;
  if (self->bus != NULL) {
    if (self->client_path != NULL && !g_dbus_connection_is_closed (self->bus)) {
      reply = geoclue_call (self, self->client_path, GEO_CLIENT, "Stop", NULL,
          G_VARIANT_TYPE_UNIT, NULL, MIN (self->timeout, 1000), NULL);
      if (reply != NULL)
        g_variant_unref (reply);
    }
    if (self->location_subscription)
      g_dbus_connection_signal_unsubscribe (self->bus, self->location_subscription);
    if (self->owner_subscription)
      g_dbus_connection_signal_unsubscribe (self->bus, self->owner_subscription);
    g_signal_handlers_disconnect_by_func (self->bus, G_CALLBACK (bus_closed), self);
    g_dbus_connection_close_sync (self->bus, NULL, NULL);
    g_clear_object (&self->bus);
  }
  self->location_subscription = self->owner_subscription = 0;
  g_clear_pointer (&self->client_path, g_free);
  g_queue_clear_full (&self->locations, g_free);
  self->lost = FALSE;
}

static gboolean
set_client_property (GstGeoclueSrc *self, const gchar *name, GVariant *value,
    GError **error)
{
  GVariant *reply = geoclue_call (self, self->client_path, DBUS_PROPERTIES, "Set",
      g_variant_new ("(ssv)", GEO_CLIENT, name, value), G_VARIANT_TYPE_UNIT,
      self->cancel, self->timeout, error);
  if (reply == NULL)
    return FALSE;
  g_variant_unref (reply);
  return TRUE;
}

static gboolean
connect_client (GstGeoclueSrc *self)
{
  GError *error = NULL;
  GVariant *reply;
  gchar *address;
  const gchar *path;

  address = g_dbus_address_get_for_bus_sync (G_BUS_TYPE_SYSTEM, self->cancel, &error);
  if (address == NULL)
    goto failed;
  self->bus = g_dbus_connection_new_for_address_sync (address,
      G_DBUS_CONNECTION_FLAGS_AUTHENTICATION_CLIENT |
      G_DBUS_CONNECTION_FLAGS_MESSAGE_BUS_CONNECTION, NULL, self->cancel, &error);
  g_free (address);
  if (self->bus == NULL)
    goto failed;
  g_dbus_connection_set_exit_on_close (self->bus, FALSE);
  g_signal_connect (self->bus, "closed", G_CALLBACK (bus_closed), self);
  self->owner_subscription = g_dbus_connection_signal_subscribe (self->bus,
      "org.freedesktop.DBus", "org.freedesktop.DBus", "NameOwnerChanged",
      "/org/freedesktop/DBus", GEO_SERVICE, G_DBUS_SIGNAL_FLAGS_NONE,
      owner_changed, self, NULL);
  reply = geoclue_call (self, GEO_MANAGER_PATH, GEO_MANAGER, "GetClient", NULL,
      G_VARIANT_TYPE ("(o)"), self->cancel, self->timeout, &error);
  if (reply == NULL)
    goto failed;
  g_variant_get (reply, "(&o)", &path);
  self->client_path = g_strdup (path);
  g_variant_unref (reply);
  if (!set_client_property (self, "DesktopId", g_variant_new_string (self->desktop_id), &error) ||
      !set_client_property (self, "RequestedAccuracyLevel", g_variant_new_uint32 (self->accuracy), &error) ||
      !set_client_property (self, "DistanceThreshold", g_variant_new_uint32 (self->distance), &error) ||
      !set_client_property (self, "TimeThreshold", g_variant_new_uint32 (self->interval), &error))
    goto failed;
  self->location_subscription = g_dbus_connection_signal_subscribe (self->bus,
      GEO_SERVICE, GEO_CLIENT, "LocationUpdated", self->client_path, NULL,
      G_DBUS_SIGNAL_FLAGS_NONE, location_updated, self, NULL);
  reply = geoclue_call (self, self->client_path, GEO_CLIENT, "Start", NULL,
      G_VARIANT_TYPE_UNIT, self->cancel, self->timeout, &error);
  if (reply == NULL)
    goto failed;
  g_variant_unref (reply);
  GST_INFO_OBJECT (self, "Connected to GeoClue");
  return TRUE;
failed:
  if (error != NULL && !g_error_matches (error, G_IO_ERROR, G_IO_ERROR_CANCELLED))
    GST_WARNING_OBJECT (self, "GeoClue unavailable (desktop-id %s): %s", self->desktop_id, error->message);
  g_clear_error (&error);
  disconnect_client (self);
  return FALSE;
}

static GstBuffer *
location_frame (GstGeoclueSrc *self, const gchar *path)
{
  GVariant *reply, *properties;
  GError *error = NULL;
  gdouble latitude, longitude, altitude = -DBL_MAX, speed = -1, heading = -1;
  guint8 frame[40] = {0};
  guint16 crc;
  gint32 altitude_mm = 0;
  gint16 north = 0, east = 0;
  GstBuffer *buffer;

  reply = geoclue_call (self, path, DBUS_PROPERTIES, "GetAll",
      g_variant_new ("(s)", GEO_LOCATION), G_VARIANT_TYPE ("(a{sv})"),
      self->cancel, self->timeout, &error);
  if (reply == NULL) {
    if (error != NULL && !g_error_matches (error, G_IO_ERROR, G_IO_ERROR_CANCELLED))
      GST_WARNING_OBJECT (self, "GeoClue location read failed: %s", error->message);
    g_clear_error (&error);
    return NULL;
  }
  g_variant_get (reply, "(@a{sv})", &properties);
  if (!g_variant_lookup (properties, "Latitude", "d", &latitude) ||
      !g_variant_lookup (properties, "Longitude", "d", &longitude) ||
      !isfinite (latitude) || !isfinite (longitude) ||
      fabs (latitude) > 90 || fabs (longitude) > 180) {
    GST_WARNING_OBJECT (self, "Ignoring invalid GeoClue coordinates");
    g_variant_unref (properties);
    g_variant_unref (reply);
    return NULL;
  }
  g_variant_lookup (properties, "Altitude", "d", &altitude);
  g_variant_lookup (properties, "Speed", "d", &speed);
  g_variant_lookup (properties, "Heading", "d", &heading);
  if (isfinite (altitude) && altitude != -DBL_MAX &&
      altitude >= (double) G_MININT32 / 1000 && altitude <= (double) G_MAXINT32 / 1000)
    altitude_mm = (gint32) llround (altitude * 1000);
  if (isfinite (speed) && speed >= 0 && isfinite (heading) && heading >= 0 && heading < 360) {
    double radians = heading * G_PI / 180;
    double vx = speed * 100 * cos (radians), vy = speed * 100 * sin (radians);
    if (vx >= G_MININT16 && vx <= G_MAXINT16 && vy >= G_MININT16 && vy <= G_MAXINT16) {
      north = (gint16) lround (vx);
      east = (gint16) lround (vy);
    }
  }
  g_variant_unref (properties);
  g_variant_unref (reply);
  frame[0] = 0xfd;
  frame[1] = 28;
  frame[4] = self->sequence++;
  frame[5] = self->sysid;
  frame[6] = self->compid;
  frame[7] = 33;
  GST_WRITE_UINT32_LE (frame + 10, (guint32) (g_get_monotonic_time () / 1000));
  GST_WRITE_UINT32_LE (frame + 14, (guint32) (gint32) llround (latitude * 10000000));
  GST_WRITE_UINT32_LE (frame + 18, (guint32) (gint32) llround (longitude * 10000000));
  GST_WRITE_UINT32_LE (frame + 22, (guint32) altitude_mm);
  GST_WRITE_UINT16_LE (frame + 30, (guint16) north);
  GST_WRITE_UINT16_LE (frame + 32, (guint16) east);
  GST_WRITE_UINT16_LE (frame + 36, G_MAXUINT16);
  crc = gst_mav_frame_parser_crc_calculate (frame + 1, 37);
  crc = gst_mav_frame_parser_crc_accumulate (crc, 104);
  GST_WRITE_UINT16_LE (frame + 38, crc);
  buffer = gst_buffer_new_allocate (NULL, sizeof frame, NULL);
  gst_buffer_fill (buffer, 0, frame, sizeof frame);
  return buffer;
}

static gboolean
start (GstBaseSrc *base)
{
  GstGeoclueSrc *self = GST_GEOCLUE_SRC (base);
  if (self->desktop_id == NULL || *self->desktop_id == '\0') {
    GST_ELEMENT_ERROR (self, RESOURCE, SETTINGS, ("desktop-id must not be empty"), (NULL));
    return FALSE;
  }
  self->context = g_main_context_new ();
  self->cancel = g_cancellable_new ();
  self->sequence = 0;
  g_mutex_lock (&self->mutex);
  self->unlocked = FALSE;
  g_mutex_unlock (&self->mutex);
  return TRUE;
}

static gboolean
stop (GstBaseSrc *base)
{
  GstGeoclueSrc *self = GST_GEOCLUE_SRC (base);
  disconnect_client (self);
  g_clear_object (&self->cancel);
  g_clear_pointer (&self->context, g_main_context_unref);
  return TRUE;
}

static gboolean
unlock (GstBaseSrc *base)
{
  GstGeoclueSrc *self = GST_GEOCLUE_SRC (base);
  g_mutex_lock (&self->mutex);
  self->unlocked = TRUE;
  if (self->cancel != NULL)
    g_cancellable_cancel (self->cancel);
  if (self->context != NULL)
    g_main_context_wakeup (self->context);
  g_mutex_unlock (&self->mutex);
  return TRUE;
}

static gboolean
unlock_stop (GstBaseSrc *base)
{
  GstGeoclueSrc *self = GST_GEOCLUE_SRC (base);
  g_mutex_lock (&self->mutex);
  self->unlocked = FALSE;
  if (self->cancel != NULL)
    g_cancellable_reset (self->cancel);
  g_mutex_unlock (&self->mutex);
  return TRUE;
}

static gboolean
is_unlocked (GstGeoclueSrc *self)
{
  gboolean result;
  g_mutex_lock (&self->mutex);
  result = self->unlocked;
  g_mutex_unlock (&self->mutex);
  return result;
}

static gboolean
retry_wakeup (gpointer data)
{
  (void) data;
  return G_SOURCE_REMOVE;
}

static GstFlowReturn
create (GstPushSrc *push, GstBuffer **buffer)
{
  GstGeoclueSrc *self = GST_GEOCLUE_SRC (push);
  GstFlowReturn result = GST_FLOW_FLUSHING;

  g_main_context_push_thread_default (self->context);
  while (!is_unlocked (self)) {
    if (self->bus != NULL && (self->lost || g_dbus_connection_is_closed (self->bus)))
      disconnect_client (self);
    if (self->bus == NULL && !connect_client (self)) {
      GSource *timer;
      if (is_unlocked (self))
        break;
      timer = g_timeout_source_new_seconds (5);
      g_source_set_callback (timer, retry_wakeup, NULL, NULL);
      g_source_attach (timer, self->context);
      while (!is_unlocked (self) && !g_source_is_destroyed (timer))
        g_main_context_iteration (self->context, TRUE);
      g_source_destroy (timer);
      g_source_unref (timer);
      continue;
    }
    if (!g_queue_is_empty (&self->locations)) {
      gchar *path = g_queue_pop_head (&self->locations);
      *buffer = location_frame (self, path);
      g_free (path);
      if (*buffer != NULL) {
        result = GST_FLOW_OK;
        break;
      }
      continue;
    }
    g_main_context_iteration (self->context, TRUE);
  }
  g_main_context_pop_thread_default (self->context);
  return result;
}

static void
set_property (GObject *object, guint prop, const GValue *value, GParamSpec *spec)
{
  GstGeoclueSrc *self = GST_GEOCLUE_SRC (object);
  switch (prop) {
    case PROP_DESKTOP_ID: g_free (self->desktop_id); self->desktop_id = g_value_dup_string (value); break;
    case PROP_ACCURACY: self->accuracy = g_value_get_uint (value); break;
    case PROP_DISTANCE: self->distance = g_value_get_uint (value); break;
    case PROP_INTERVAL: self->interval = g_value_get_uint (value); break;
    case PROP_TIMEOUT: self->timeout = g_value_get_uint (value); break;
    case PROP_SYSID: self->sysid = g_value_get_uint (value); break;
    case PROP_COMPID: self->compid = g_value_get_uint (value); break;
    default: G_OBJECT_WARN_INVALID_PROPERTY_ID (object, prop, spec);
  }
}

static void
get_property (GObject *object, guint prop, GValue *value, GParamSpec *spec)
{
  GstGeoclueSrc *self = GST_GEOCLUE_SRC (object);
  switch (prop) {
    case PROP_DESKTOP_ID: g_value_set_string (value, self->desktop_id); break;
    case PROP_ACCURACY: g_value_set_uint (value, self->accuracy); break;
    case PROP_DISTANCE: g_value_set_uint (value, self->distance); break;
    case PROP_INTERVAL: g_value_set_uint (value, self->interval); break;
    case PROP_TIMEOUT: g_value_set_uint (value, self->timeout); break;
    case PROP_SYSID: g_value_set_uint (value, self->sysid); break;
    case PROP_COMPID: g_value_set_uint (value, self->compid); break;
    default: G_OBJECT_WARN_INVALID_PROPERTY_ID (object, prop, spec);
  }
}

static void
finalize (GObject *object)
{
  GstGeoclueSrc *self = GST_GEOCLUE_SRC (object);
  g_free (self->desktop_id);
  g_mutex_clear (&self->mutex);
  G_OBJECT_CLASS (gst_geoclue_src_parent_class)->finalize (object);
}

static void
gst_geoclue_src_class_init (GstGeoclueSrcClass *klass)
{
  GObjectClass *object = G_OBJECT_CLASS (klass);
  GstElementClass *element = GST_ELEMENT_CLASS (klass);
  GstBaseSrcClass *base = GST_BASE_SRC_CLASS (klass);
  GParamFlags flags = G_PARAM_READWRITE | G_PARAM_STATIC_STRINGS | GST_PARAM_MUTABLE_READY;
  object->set_property = set_property;
  object->get_property = get_property;
  object->finalize = finalize;
  g_object_class_install_property (object, PROP_DESKTOP_ID, g_param_spec_string ("desktop-id", "Desktop ID", "GeoClue application desktop file ID", "mavstream-desktop", flags));
  g_object_class_install_property (object, PROP_ACCURACY, g_param_spec_uint ("accuracy-level", "Accuracy level", "GeoClue requested accuracy level", 0, 8, 8, flags));
  g_object_class_install_property (object, PROP_DISTANCE, g_param_spec_uint ("distance-threshold-m", "Distance threshold", "Minimum GeoClue distance threshold in metres", 0, G_MAXUINT, 0, flags));
  g_object_class_install_property (object, PROP_INTERVAL, g_param_spec_uint ("time-threshold-s", "Time threshold", "Minimum GeoClue time threshold in seconds", 0, G_MAXUINT, 0, flags));
  g_object_class_install_property (object, PROP_TIMEOUT, g_param_spec_uint ("dbus-timeout-ms", "D-Bus timeout", "D-Bus call timeout in milliseconds", 1, G_MAXINT, 5000, flags));
  g_object_class_install_property (object, PROP_SYSID, g_param_spec_uint ("system-id", "System ID", "MAVLink system ID", 1, 255, 1, flags));
  g_object_class_install_property (object, PROP_COMPID, g_param_spec_uint ("component-id", "Component ID", "MAVLink component ID", 1, 255, 1, flags));
  gst_element_class_add_static_pad_template (element, &src_template);
  gst_element_class_set_static_metadata (element, "GeoClue source", "Source/Sensor",
      "Read GeoClue positions as MAVLink frames", "mavstream contributors");
  base->start = start;
  base->stop = stop;
  base->unlock = unlock;
  base->unlock_stop = unlock_stop;
  GST_PUSH_SRC_CLASS (klass)->create = create;
}

static void
gst_geoclue_src_init (GstGeoclueSrc *self)
{
  self->desktop_id = g_strdup ("mavstream-desktop");
  self->accuracy = 8;
  self->timeout = 5000;
  self->sysid = self->compid = 1;
  g_mutex_init (&self->mutex);
  g_queue_init (&self->locations);
  gst_base_src_set_live (GST_BASE_SRC (self), TRUE);
  gst_base_src_set_format (GST_BASE_SRC (self), GST_FORMAT_TIME);
  gst_base_src_set_do_timestamp (GST_BASE_SRC (self), TRUE);
}