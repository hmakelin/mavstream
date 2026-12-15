#pragma once

#include <glib.h>

G_BEGIN_DECLS

typedef struct _MavWeatherClient MavWeatherClient;

MavWeatherClient *mav_weather_client_new (const gchar *endpoint,
    guint refresh_seconds, guint max_age_seconds);
void mav_weather_client_set_location (MavWeatherClient *client,
    double lat, double lon);
gboolean mav_weather_client_get_pressure (MavWeatherClient *client,
    double *pressure_hpa);
void mav_weather_client_free (MavWeatherClient *client);

G_END_DECLS