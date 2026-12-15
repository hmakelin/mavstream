# mavstream

`mavstream` is a standalone GStreamer plugin package built with Meson and Ninja.

`mavstream` provides MAVLink framing, validation, transport, filtering, routing,
statistics, and a video virtual-gimbal element.

## Implemented Elements

- `mavsrc` receives MAVLink over UDP, TCP client/server, and serial transports.
  It validates MAVLink v1/v2 framing and checksums and outputs
  `application/x-mavlink` frames.
- `mavparse` converts arbitrary raw byte streams into validated MAVLink frames
  independently of transport.
- `mavsink` sends `application/x-mavlink` buffers over UDP, TCP client/server,
  and serial transports without changing frame bytes.
- `mavfilter` filters by message ID, system ID, and component ID. Explicit drop
  rules override allow rules.
- `mavdemux` routes frames to dynamic source pads by message ID, system ID, or
  component ID.
- `mavmux` combines complete MAVLink frames from request sink pads onto one
  output stream without changing individual frame bytes.
- `mavstats` passes frames through unchanged and exposes aggregate frame and
  distinct-header-field counts through its `stats` property.
- `mavgimbal` warps raw video into an ENU-nadir view using the latest MAVLink
  `ATTITUDE` or `ATTITUDE_QUATERNION` on its `attitude` sink pad.
- `sensorfwsrc` reads selected SensorFW sensors from system D-Bus and outputs
  MAVLink sensor frames, including on Droidian devices.
- `geocluesrc` receives GeoClue location updates over system D-Bus and emits
  MAVLink `GLOBAL_POSITION_INT` frames.
- `mavmadgwick` estimates body-to-NED attitude from MAVLink `HIGHRES_IMU`
  frames and emits `ATTITUDE_QUATERNION` frames alongside its input.
- `mavweather` adds weather-referenced pressure altitude to `HIGHRES_IMU`.

The public frame contract is one complete, validated MAVLink frame per
`application/x-mavlink` buffer. Frames parsed from a timestamped byte stream
inherit the most recent PTS and DTS at the start of the frame, including
multiple frames packed into one buffer. These are transport-buffer timestamps,
not synchronized vehicle measurement timestamps; untimestamped input may
reuse an earlier timestamp.

## Follow-Up Work

These are optional extensions or hardening tasks, not missing elements from the
current target:

- Add CRC-extra support for MAVLink dialects beyond the bundled common dialect
  and cryptographic verification of MAVLink 2 signatures.
- Extend serial configuration with parity, stop bits, and flow control.
- Refine reconnect and error policies, and decide whether to expose transport
  timestamps or other metadata.
- Consider TCP-server recovery controls and optional validation of outgoing
  frames in `mavsink`.
- Add support for MAVLink gimbal messages to `mavgimbal`; currently it uses
  vehicle attitude and a fixed camera-to-body mount rotation only.

## SensorFW Source

`sensorfwsrc` uses the SensorFW system D-Bus service; it does not require the
service or SensorFW development files to build. The running user needs access
to the service. Missing sensors are retried every five seconds while available
sensors continue; if none are available the source waits for them. The service
and actual sensor behavior still need verification on a Droidian device.

```sh
gst-launch-1.0 sensorfwsrc sensors=accel,gyro,magnetometer,pressure ! \
  mavsink transport=udp host=127.0.0.1 port=14550
```

`sensors` defaults to `accel,gyro,magnetometer,compass,pressure`; unknown,
duplicate, or empty names are rejected. `poll-rate-hz` defaults to 10,
`sensor-interval-ms` to 50 (0 leaves it unchanged), and `dbus-timeout-ms` to
2000. `system-id` and `component-id` default to 1. Configure these properties
before starting the source.

Accelerometer, gyro, calibrated magnetometer and absolute pressure readings
are emitted as MAVLink 2 `HIGHRES_IMU` (105), with `fields_updated` marking
only newly read samples; other fields retain their last values. The unit
conversions follow the tested SensorFW Python example: milli-g,
millidegrees/s, nanotesla and pascals become m/s², rad/s, gauss and hPa
respectively. SensorFW values and axis conventions can depend on the device
and should be checked against physical measurements.

`mount-roll-deg`, `mount-pitch-deg`, and `mount-yaw-deg` apply a sensor-to-body
rotation `Rz(yaw) Ry(pitch) Rx(roll)` to all three vector sensors. All default
to zero, which assumes sensor axes already match MAVLink's forward-right-down
body axes; set them for the actual mounting. Compass is emitted separately as
`NAMED_VALUE_FLOAT` (251), named `heading`, in degrees. Its north reference
can depend on SensorFW declination settings; its accuracy level is not
emitted, and mounting rotation is not applied to this scalar heading.

SensorFW monotonic timestamps are used as MAVLink boot-relative microseconds;
duplicate readings are suppressed, while timestamp regressions are forwarded.
A combined IMU message uses the gyro
timestamp when present, otherwise the last updated sensor's timestamp. The
values are polled sequentially and are not synchronized; the single MAVLink
timestamp does not represent every field's individual measurement time.
GStreamer buffer timestamps are assigned from pipeline running time instead.

## GeoClue Source

`geocluesrc` subscribes to GeoClue location-change notifications rather than
polling. By default it requests exact accuracy (`accuracy-level=8`), with
`time-threshold-s=0` and `distance-threshold-m=0` to request every available
update. GeoClue, its provider, hardware, and authorization policy determine the
actual frequency and accuracy; this does not guarantee a particular rate.

```sh
gst-launch-1.0 geocluesrc desktop-id=mavstream-desktop ! \
  mavsink transport=udp host=127.0.0.1 port=14550
```

`desktop-id` is the application identity GeoClue uses for authorization,
written without the `.desktop` suffix (default `mavstream-desktop`). GeoClue
must authorize this ID through its agent or local policy. Depending on the
agent and policy, a matching desktop file may also be required; the source
does not provide or install one. `dbus-timeout-ms` defaults to 5000. `system-id` and
`component-id` default to 1; configure a distinct component ID when merging
independent MAVLink producers. Properties should be set before starting the
source. The source retries unavailable GeoClue connections and waits for
notifications, and stops its client on shutdown.

Each notification emits a MAVLink 2 `GLOBAL_POSITION_INT` (33) with latitude and
longitude in degrees times 10⁷ and GeoClue altitude in millimetres. GeoClue's
altitude datum is not specified by its D-Bus API: verify that the provider uses
MSL before treating the MAVLink altitude as MSL. North/east velocity is computed
from GeoClue speed and heading, interpreted as direction of travel. GeoClue
heading is not assumed to be vehicle yaw, so MAVLink heading is always 65535
(unknown).

MAVLink defines no unknown sentinel for altitude, relative altitude, or velocity
in this message. Unknown or out-of-range altitude and unavailable or
out-of-range horizontal velocity are therefore encoded as zero; relative
altitude and vertical velocity are always zero because GeoClue does not supply
them. These zeros must not be interpreted as measured values. Accuracy and the
GeoClue measurement timestamp are not represented in this message. Its
`time_boot_ms` is the local monotonic time at retrieval, not GeoClue's fix time;
buffer PTS uses pipeline running time. Old cached fixes may still be delivered.
Invalid latitude or longitude is dropped. A bounded queue of 256 pending
location notifications drops the oldest entry on overflow.

## Weather Altitude Filter

`mavweather` accepts MAVLink on `imu` and `position` sink pads. It passes
position frames unchanged through `position_src` when linked and sends IMU
frames through `imu_src`. Valid, unsigned `HIGHRES_IMU` frames with a fresh
absolute-pressure update receive a calculated `pressure_alt` and its update
flag; other frames pass through unchanged. Signed frames are not modified or
re-signed. Input timestamps, system and component IDs, and sequence numbers
are retained. The position source pad may be left unlinked.

```sh
gst-launch-1.0 mavweather name=weather \
  sensorfwsrc sensors=accel,gyro,magnetometer,pressure ! queue ! weather.imu \
  geocluesrc ! queue ! weather.position \
  weather.imu_src ! mavsink transport=udp host=127.0.0.1 port=14550
```

The filter asynchronously requests Open-Meteo's current `pressure_msl` for the
latest valid `GLOBAL_POSITION_INT` coordinates. The default request interval
is 1800 seconds; `refresh-interval-s` can be set no lower than 60 seconds,
including after failures or movement. `max-weather-age-s` defaults to 7200:
weather observations, cached values, and the most recently received position
must be within this age. Cached weather is also discarded for a position more
than 50 km from its lookup location. Weather pressure comes from a model and
is not necessarily a local station measurement.

When weather or position is unavailable, the filter still calculates altitude
using `fallback-pressure-hpa` (default 1013.25). The read-only
`weather-available` property reports whether a fresh nearby weather value is
currently usable. Weather availability is not encoded in MAVLink, so a
downstream consumer cannot distinguish fallback from weather-based altitude
from the frame alone. Setting `OPEN_METEO_API_KEY` selects Open-Meteo's
commercial customer endpoint and supplies its API key; without it, the public
endpoint is used, subject to Open-Meteo's usage terms. `api-url` optionally
overrides the endpoint; when a key is set it is sent to that endpoint, so only
configure a trusted HTTPS server. Do not put credentials in the URL.

Altitude uses the standard-atmosphere pressure ratio formula. It is an
approximate weather-referenced altitude, not a surveyed MSL altitude; the
fallback is standard pressure altitude. Switching reference or updating weather
can cause jumps, and the filter does not smooth them. It does not replace
`GLOBAL_POSITION_INT.alt`. The existing SensorFW combined message timestamp
can describe gyro rather than pressure, so do not assume it is a precise
pressure-sample timestamp when differentiating altitude to obtain velocity.

## Madgwick Attitude Filter

`mavmadgwick` passes every input frame through unchanged and appends a MAVLink 2
`ATTITUDE_QUATERNION` (31) after each usable gyro update. It uses a local C
implementation of Madgwick's gradient-descent filter; no external AHRS library
is needed. The output quaternion is body-FRD to earth-NED, in `w,x,y,z` order,
and the angular rates are in rad/s. Incoming frames must be complete MAVLink
frames; `HIGHRES_IMU` checksums are verified before using their measurements.

```sh
gst-launch-1.0 sensorfwsrc sensors=accel,gyro,magnetometer ! \
  mavmadgwick declination-deg=10 ! mavfilter allow-msgids=31 ! \
  mavsink transport=udp host=127.0.0.1 port=14550
```

The filter selects the first valid `HIGHRES_IMU` source by system, component
and IMU ID, and ignores measurements from other sources until reset. Use
`input-system-id` and `input-component-id` (0 means first) and `input-imu-id`
(-1 means first; MAVLink 1 or a missing extension means 0) to select explicitly.
The output `system-id` defaults to 0, inheriting the selected input system;
`component-id` defaults to 191. Set it to a component ID unique within the
output stream, and do not share that ID with another independent producer.
These and the following properties should be configured before starting.

`beta` is the correction gain (default 0.1). Initialization requires a valid
accelerometer sample and a complete gyro update. It assumes gravity is the
dominant acceleration, with a level stationary FRD sensor reading negative Z.
A fresh magnetometer establishes magnetic north; without one, yaw starts at
zero and can drift. The filter does not estimate gyro bias or reject magnetic
disturbances. `declination-deg` defaults to zero and is east positive: it
rotates magnetic north toward true north when the local declination is known.
Zero does not obtain local declination automatically. Without a usable
magnetometer, yaw remains arbitrary even when declination is set.

Only complete, finite vector updates marked in `fields_updated` are used.
The most recent accelerometer and magnetometer are reused for at most
`max-sample-age-ms` (default 200); after that, fusion falls back to gyro-only
or IMU-only operation as applicable. A compass heading is not a 3-axis
magnetometer. Samples in a `HIGHRES_IMU` share its one timestamp, so upstream
producers must account for sensor synchronization and calibration.

Integration uses `HIGHRES_IMU.time_usec`; zero timestamps and duplicate gyro
timestamps produce no attitude. A timestamp regression or gyro gap greater
than `max-gap-ms` (default 1000) resets the estimate and requires a fresh
accelerometer to initialize again. Stream starts, segments, flushes, and buffer
discontinuities also reset it. Boot-relative times are converted to MAVLink
milliseconds; Unix-epoch timestamps instead use elapsed time since the first
accepted gyro sample because boot time is unavailable. Generated buffers copy
the triggering buffer's PTS, DTS, and duration.

## Prerequisites

- Meson
- Ninja
- A C toolchain
- GStreamer 1.22+ development packages
- GLib/GIO development packages
- libcurl and json-c development packages
- OpenCV 4 development packages

On Debian or Ubuntu-like systems, that usually means packages similar to:

```sh
sudo apt install build-essential meson ninja-build pkg-config \
  libcurl4-openssl-dev libjson-c-dev libglib2.0-dev libgstreamer1.0-dev \
  libgstreamer-plugins-base1.0-dev libopencv-dev
```

## Build

```sh
meson setup build
meson compile -C build
```

## Run In A Development Environment

```sh
meson devenv -C build
gst-inspect-1.0 mavstream
gst-inspect-1.0 mavsrc
gst-inspect-1.0 mavparse
gst-inspect-1.0 mavsink
gst-inspect-1.0 mavfilter
gst-inspect-1.0 mavdemux
gst-inspect-1.0 mavmux
gst-inspect-1.0 mavgimbal
```

## Examples

Warp video using the latest vehicle attitude from a MAVLink source:

```sh
gst-launch-1.0 \
  mavgimbal name=gimbal camera-mount-yaw-deg=90 \
    focal-length-x=640 focal-length-y=640 ! videoconvert ! autovideosink \
  v4l2src ! videoconvert ! video/x-raw,format=GRAY8 ! queue ! gimbal.sink \
  mavsrc transport=udp address=0.0.0.0 port=14550 ! \
    mavfilter allow-msgids=30,31 ! queue ! gimbal.attitude
```

`sink` and `src` carry raw GRAY8, RGB, BGR, RGBA, or BGRA video; `attitude`
accepts complete `application/x-mavlink` frames. Before an attitude arrives,
video passes through unchanged. Thereafter the latest valid attitude is used,
without timestamp synchronization. Other messages are ignored and telemetry
EOS does not end video. MAVLink transport belongs to upstream elements:
`mavgimbal` opens no network sockets.

The vehicle attitude is body-to-NED and the camera-mount properties specify
camera-to-body roll, pitch, and yaw in degrees. Calibrate the mount and focal
length/principal-point properties for the physical camera. Zero-valued
intrinsics use the frame center and half-frame focal lengths as an approximate
90-degree field of view. The output retains the input dimensions and format.

Filter a MAVLink stream down to a few message ids and drop one noisy system id:

```sh
gst-launch-1.0 \
  mavsrc transport=udp address=0.0.0.0 port=14550 ! \
  mavfilter allow-msgids=0,30,33 drop-sysids=255 ! \
  fakesink
```

Parse a raw byte stream into validated MAVLink frames before downstream routing:

```sh
gst-launch-1.0 \
  filesrc location=raw-mavlink.bin ! \
  mavparse ! \
  mavstats ! \
  fakesink
```

Combine MAVLink sources and send the merged stream through one UDP sink:

```sh
gst-launch-1.0 \
  mavsrc transport=udp address=0.0.0.0 port=14550 ! queue ! mux.sink_0 \
  mavsrc transport=udp address=0.0.0.0 port=14551 ! queue ! mux.sink_1 \
  mavmux name=mux ! mavsink transport=udp host=127.0.0.1 port=14560
```

`mavmux` interleaves complete input buffers as they arrive. It does not decode or
combine MAVLink payloads, and it does not guarantee a global ordering between
independent inputs. Inputs must negotiate identical caps and time segments. EOS
is sent downstream after all requested input pads reach EOS. Put a `queue` on
each branch so a slow source does not block the others.

Write validated MAVLink frames out over UDP:

```sh
gst-launch-1.0 \
  filesrc location=frames.mavlink ! \
  application/x-mavlink ! \
  mavsink transport=udp host=127.0.0.1 port=14550
```

Serve validated MAVLink frames to TCP clients:

```sh
gst-launch-1.0 \
  filesrc location=frames.mavlink ! \
  application/x-mavlink ! \
  mavsink transport=tcp-server address=0.0.0.0 port=14550
```

`mavsink transport=tcp-server` uses GStreamer's `tcpserversink`, so multiple
clients can connect over time and receive future buffers once the server has
registered them. Late-joining clients are not guaranteed to see data that was
already pushed before they connected.

`mavdemux` creates dynamic source pads, so applications need to handle the
`pad-added` signal and link pads as they appear. A small C example for routing
by system id looks like this:

```c
static void
on_demux_pad_added (GstElement *demux, GstPad *new_pad, gpointer user_data)
{
  GstElement *sink = GST_ELEMENT (user_data);
  GstPad *sink_pad;
  gchar *pad_name;

  (void) demux;

  pad_name = gst_pad_get_name (new_pad);
  if (g_strcmp0 (pad_name, "src_sysid_42") != 0) {
    g_free (pad_name);
    return;
  }

  sink_pad = gst_element_get_static_pad (sink, "sink");
  if (!gst_pad_is_linked (sink_pad)) {
    gst_pad_link (new_pad, sink_pad);
  }

  gst_object_unref (sink_pad);
  g_free (pad_name);
}

/* ... build pipeline ... */
g_object_set (demux, "split-by", 1 /* sysid */, NULL);
g_signal_connect (demux, "pad-added", G_CALLBACK (on_demux_pad_added), sink);
```

## Install

```sh
meson install -C build
```

## Debian Packaging

The repository includes a `debian/` directory for building a Debian package for
the plugin. To build packages for both amd64 and arm64 without installing the
build dependencies on the host, install Docker and run:

```sh
sh docker/build-debs.sh
```

The first run builds a Debian Trixie builder image and may take a few minutes.
The resulting `.deb` files are written to `dist/deb/`. The arm64 package is
cross-compiled, so its tests are skipped; the amd64 package tests run normally.
To choose a different output directory, pass it as the first argument:

```sh
sh docker/build-debs.sh /path/to/output
```

To build only for the host architecture without Docker, install the packaging
prerequisites:

```sh
sudo apt install build-essential debhelper devscripts dpkg-dev meson ninja-build \
  pkg-config \
  libcurl4-openssl-dev libjson-c-dev libglib2.0-dev \
  libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev \
  libopencv-dev
```

Then build from the repository root:

```sh
dpkg-buildpackage -us -uc -b
```

That produces a `gstreamer1.0-mavstream` binary package in the parent directory.

## License

This repository is licensed under the MIT License.