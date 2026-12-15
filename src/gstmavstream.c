#include "gstmavdemux.h"
#include "gstmavfilter.h"
#include "gstmavmadgwick.h"
#include "gstmavsitljson.h"
#include "gstmavweather.h"
#include "gstmavgimbal.h"
#include "gstmavmux.h"
#include "gstmavparser.h"
#include "gstmavsink.h"
#include "gstmavstats.h"
#include "gstmavsrc.h"
#include "gstsensorfwsrc.h"
#include "gstgeocluesrc.h"

#ifndef PACKAGE
#define PACKAGE "mavstream"
#endif

#ifndef MAVSTREAM_VERSION
#define MAVSTREAM_VERSION "1.0.0"
#endif

static gboolean
plugin_init (GstPlugin *plugin)
{
  return GST_ELEMENT_REGISTER (geocluesrc, plugin)
  && GST_ELEMENT_REGISTER (sensorfwsrc, plugin)
  && GST_ELEMENT_REGISTER (mavsrc, plugin)
  && GST_ELEMENT_REGISTER (mavparse, plugin)
  && GST_ELEMENT_REGISTER (mavmux, plugin)
  && GST_ELEMENT_REGISTER (mavsink, plugin)
  && GST_ELEMENT_REGISTER (mavdemux, plugin)
      && GST_ELEMENT_REGISTER (mavmadgwick, plugin)
      && GST_ELEMENT_REGISTER (mavsitljson, plugin)
      && GST_ELEMENT_REGISTER (mavweather, plugin)
      && GST_ELEMENT_REGISTER (mavfilter, plugin)
      && GST_ELEMENT_REGISTER (mavgimbal, plugin)
      && GST_ELEMENT_REGISTER (mavstats, plugin);
}

GST_PLUGIN_DEFINE (
    GST_VERSION_MAJOR,
    GST_VERSION_MINOR,
    mavstream,
    "mavstream plugin collection",
    plugin_init,
    MAVSTREAM_VERSION,
    "MIT",
    "mavstream",
    "https://example.com/mavstream")
