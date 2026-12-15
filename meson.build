project(
  'mavstream',
  'c',
  'cpp',
  version: '1.1.1',
  license: 'MIT',
  meson_version: '>=0.62.0',
  default_options: [
    'c_std=c11',
    'cpp_std=c++17',
    'warning_level=2',
  ],
)

gst_req = '>=1.22.0'
gst_dep = dependency('gstreamer-1.0', version: gst_req)
gst_base_dep = dependency('gstreamer-base-1.0', version: gst_req)
gst_app_dep = dependency('gstreamer-app-1.0', version: gst_req)
gst_video_dep = dependency('gstreamer-video-1.0', version: gst_req)
opencv_dep = dependency('opencv4')
math_dep = meson.get_compiler('c').find_library('m')
gio_dep = dependency('gio-2.0')
curl_dep = dependency('libcurl')
json_dep = dependency('json-c')

gst_plugin_dir = gst_dep.get_variable(
  pkgconfig: 'pluginsdir',
  default_value: join_paths(get_option('libdir'), 'gstreamer-1.0'),
)

mavstream_build_plugin_dir = join_paths(meson.current_build_dir(), 'src')

add_project_arguments(
  '-DG_LOG_DOMAIN="mavstream"',
  language: 'c',
)

subdir('src')
subdir('tests')

summary(
  {
    'version': meson.project_version(),
    'gstreamer requirement': gst_req,
    'plugin install dir': gst_plugin_dir,
  },
  section: 'mavstream',
)
