test_include_dir = include_directories('../src')

mavmadgwick_math_test = executable(
	'mavmadgwick_math_test',
	files('mavmadgwick_math_test.c', '../src/mavmadgwick.c'),
	dependencies: [dependency('glib-2.0'), math_dep],
	include_directories: [test_include_dir],
)

test('mavmadgwick-math', mavmadgwick_math_test)

mavmadgwick_test = executable(
	'mavmadgwick_test',
	files('mavmadgwick_test.c', '../src/gstmavframeparser.c'),
	dependencies: [gst_dep, gst_base_dep, gst_app_dep, math_dep],
	include_directories: [test_include_dir],
	c_args: [
		'-DMAVSTREAM_PLUGIN_FILE="@0@"'.format(join_paths(mavstream_build_plugin_dir, 'libgstmavstream.so')),
	],
)

test('mavmadgwick', mavmadgwick_test, depends: mavstream_plugin, timeout: 30)

mavweather_test = executable(
	'mavweather_test',
	files('mavweather_test.c', '../src/gstmavframeparser.c'),
	dependencies: [gst_dep, gst_base_dep, gst_app_dep, gio_dep, math_dep],
	include_directories: [test_include_dir],
	c_args: [
		'-DMAVSTREAM_PLUGIN_FILE="@0@"'.format(join_paths(mavstream_build_plugin_dir, 'libgstmavstream.so')),
	],
)

test('mavweather', mavweather_test, depends: mavstream_plugin, timeout: 30)

mavweatherclient_test = executable(
	'mavweatherclient_test',
	files('mavweatherclient_test.c', '../src/mavweatherclient.c'),
	dependencies: [gio_dep, curl_dep, json_dep, math_dep],
	include_directories: [test_include_dir],
)

test('mavweatherclient', mavweatherclient_test, timeout: 45, is_parallel: false)

sensorfwsrc_test = executable(
	'sensorfwsrc_test',
	files('sensorfwsrc_test.c', '../src/gstmavframeparser.c'),
	dependencies: [gst_dep, gst_base_dep, gst_app_dep, gio_dep, math_dep],
	include_directories: [test_include_dir],
	c_args: [
		'-DMAVSTREAM_PLUGIN_FILE="@0@"'.format(join_paths(mavstream_build_plugin_dir, 'libgstmavstream.so')),
	],
)

test('sensorfwsrc', sensorfwsrc_test, timeout: 30, is_parallel: false,
	depends: mavstream_plugin)

geocluesrc_test = executable(
	'geocluesrc_test',
	files('geocluesrc_test.c', '../src/gstmavframeparser.c'),
	dependencies: [gst_dep, gst_base_dep, gst_app_dep, gio_dep, math_dep],
	include_directories: [test_include_dir],
	c_args: [
		'-DMAVSTREAM_PLUGIN_FILE="@0@"'.format(join_paths(mavstream_build_plugin_dir, 'libgstmavstream.so')),
	],
)

test('geocluesrc', geocluesrc_test, timeout: 30, is_parallel: false,
	depends: mavstream_plugin)

mavgimbal_test = executable(
	'mavgimbal_test',
	files('mavgimbal_test.c'),
	dependencies: [gst_dep, gst_app_dep, gst_video_dep, math_dep],
	c_args: [
		'-DMAVSTREAM_PLUGIN_FILE="@0@"'.format(join_paths(mavstream_build_plugin_dir, 'libgstmavstream.so')),
	],
)

mavframeparser_test = executable(
	'mavframeparser_test',
	files('mavframeparser_test.c', '../src/gstmavframeparser.c'),
	dependencies: [gst_dep, gst_base_dep],
	include_directories: [test_include_dir],
)

mavparse_test = executable(
	'mavparse_test',
	files('mavparse_test.c'),
	dependencies: [gst_dep, gst_app_dep],
	include_directories: [test_include_dir],
	c_args: [
		'-DMAVSTREAM_PLUGIN_FILE="@0@"'.format(join_paths(mavstream_build_plugin_dir, 'libgstmavstream.so')),
	],
)

mavsrc_udp_test = executable(
	'mavsrc_udp_test',
	files('mavsrc_udp_test.c'),
	dependencies: [gst_dep, gst_app_dep, gio_dep],
	include_directories: [test_include_dir],
	c_args: [
		'-DMAVSTREAM_PLUGIN_FILE="@0@"'.format(join_paths(mavstream_build_plugin_dir, 'libgstmavstream.so')),
	],
)

mavsrc_tcp_test = executable(
	'mavsrc_tcp_test',
	files('mavsrc_tcp_test.c'),
	dependencies: [gst_dep, gst_app_dep, gio_dep],
	include_directories: [test_include_dir],
	c_args: [
		'-DMAVSTREAM_PLUGIN_FILE="@0@"'.format(join_paths(mavstream_build_plugin_dir, 'libgstmavstream.so')),
	],
)

mavsrc_tcp_server_test = executable(
	'mavsrc_tcp_server_test',
	files('mavsrc_tcp_server_test.c'),
	dependencies: [gst_dep, gst_app_dep, gio_dep],
	include_directories: [test_include_dir],
	c_args: [
		'-DMAVSTREAM_PLUGIN_FILE="@0@"'.format(join_paths(mavstream_build_plugin_dir, 'libgstmavstream.so')),
	],
)

mavsrc_serial_test = executable(
	'mavsrc_serial_test',
	files('mavsrc_serial_test.c'),
	dependencies: [gst_dep, gst_app_dep],
	include_directories: [test_include_dir],
	c_args: [
		'-DMAVSTREAM_PLUGIN_FILE="@0@"'.format(join_paths(mavstream_build_plugin_dir, 'libgstmavstream.so')),
	],
)

mavsink_udp_test = executable(
	'mavsink_udp_test',
	files('mavsink_udp_test.c'),
	dependencies: [gst_dep, gst_app_dep, gio_dep],
	include_directories: [test_include_dir],
	c_args: [
		'-DMAVSTREAM_PLUGIN_FILE="@0@"'.format(join_paths(mavstream_build_plugin_dir, 'libgstmavstream.so')),
	],
)

mavsink_tcp_test = executable(
	'mavsink_tcp_test',
	files('mavsink_tcp_test.c'),
	dependencies: [gst_dep, gst_app_dep, gio_dep],
	include_directories: [test_include_dir],
	c_args: [
		'-DMAVSTREAM_PLUGIN_FILE="@0@"'.format(join_paths(mavstream_build_plugin_dir, 'libgstmavstream.so')),
	],
)

mavsink_tcp_server_test = executable(
	'mavsink_tcp_server_test',
	files('mavsink_tcp_server_test.c'),
	dependencies: [gst_dep, gst_app_dep, gio_dep],
	include_directories: [test_include_dir],
	c_args: [
		'-DMAVSTREAM_PLUGIN_FILE="@0@"'.format(join_paths(mavstream_build_plugin_dir, 'libgstmavstream.so')),
	],
)

mavsink_serial_test = executable(
	'mavsink_serial_test',
	files('mavsink_serial_test.c'),
	dependencies: [gst_dep, gst_app_dep],
	include_directories: [test_include_dir],
	c_args: [
		'-DMAVSTREAM_PLUGIN_FILE="@0@"'.format(join_paths(mavstream_build_plugin_dir, 'libgstmavstream.so')),
	],
)

mavfilter_test = executable(
	'mavfilter_test',
	files('mavfilter_test.c'),
	dependencies: [gst_dep, gst_app_dep],
	include_directories: [test_include_dir],
	c_args: [
		'-DMAVSTREAM_PLUGIN_FILE="@0@"'.format(join_paths(mavstream_build_plugin_dir, 'libgstmavstream.so')),
	],
)

mavdemux_test = executable(
	'mavdemux_test',
	files('mavdemux_test.c'),
	dependencies: [gst_dep, gst_app_dep],
	include_directories: [test_include_dir],
	c_args: [
		'-DMAVSTREAM_PLUGIN_FILE="@0@"'.format(join_paths(mavstream_build_plugin_dir, 'libgstmavstream.so')),
	],
)

mavmux_test = executable(
	'mavmux_test',
	files('mavmux_test.c'),
	dependencies: [gst_dep, gst_app_dep],
	include_directories: [test_include_dir],
	c_args: [
		'-DMAVSTREAM_PLUGIN_FILE="@0@"'.format(join_paths(mavstream_build_plugin_dir, 'libgstmavstream.so')),
	],
)

mavstats_test = executable(
	'mavstats_test',
	files('mavstats_test.c'),
	dependencies: [gst_dep, gst_app_dep],
	include_directories: [test_include_dir],
	c_args: [
		'-DMAVSTREAM_PLUGIN_FILE="@0@"'.format(join_paths(mavstream_build_plugin_dir, 'libgstmavstream.so')),
	],
)

test(
	'mavgimbal',
	mavgimbal_test,
)

test(
	'mavframeparser',
	mavframeparser_test,
)

test(
	'mavparse',
	mavparse_test,
)

test(
	'mavsrc-udp',
	mavsrc_udp_test,
)

test(
	'mavsrc-tcp',
	mavsrc_tcp_test,
)

test(
	'mavsrc-tcp-server',
	mavsrc_tcp_server_test,
)

test(
	'mavsrc-serial',
	mavsrc_serial_test,
)

test(
	'mavsink-udp',
	mavsink_udp_test,
)

test(
	'mavsink-tcp',
	mavsink_tcp_test,
)

test(
	'mavsink-tcp-server',
	mavsink_tcp_server_test,
)

test(
	'mavsink-serial',
	mavsink_serial_test,
)

test(
	'mavfilter',
	mavfilter_test,
)

test(
	'mavdemux',
	mavdemux_test,
)

test(
	'mavmux',
	mavmux_test,
)

test(
	'mavstats',
	mavstats_test,
)

mavsitlstate_test = executable(
	'mavsitlstate_test',
	files('mavsitlstate_test.c', '../src/mavsitlstate.c', '../src/gstmavframeparser.c'),
	dependencies: [gst_dep, gst_base_dep, math_dep],
	include_directories: [test_include_dir],
)

test('mavsitlstate', mavsitlstate_test)

mavsitljson_test = executable(
	'mavsitljson_test',
	files('mavsitljson_test.c', '../src/gstmavframeparser.c'),
	dependencies: [gst_dep, gst_base_dep, gst_app_dep, gio_dep, json_dep, math_dep],
	include_directories: [test_include_dir],
	c_args: [
		'-DMAVSTREAM_PLUGIN_FILE="@0@"'.format(join_paths(mavstream_build_plugin_dir, 'libgstmavstream.so')),
	],
)

test('mavsitljson', mavsitljson_test, depends: mavstream_plugin, timeout: 60)
