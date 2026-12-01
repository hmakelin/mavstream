#include "gstmavframeparser.h"

#include <gst/base/gstadapter.h>

#define MAVLINK_V1_MAGIC 0xFE
#define MAVLINK_V2_MAGIC 0xFD
#define MAVLINK_V1_HEADER_SIZE 6
#define MAVLINK_V2_HEADER_SIZE 10
#define MAVLINK_CHECKSUM_SIZE 2
#define MAVLINK_SIGNATURE_SIZE 13
#define MAVLINK_V2_IFLAG_SIGNED 0x01

typedef struct {
  guint32 msgid;
  guint8 crc_extra;
} GstMavMessageEntry;

static const GstMavMessageEntry gst_mav_common_message_entries[] = {
  {0, 50}, {1, 124}, {2, 137}, {4, 237}, {5, 217}, {6, 104}, {7, 119},
  {8, 117}, {11, 89}, {20, 214}, {21, 159}, {22, 220}, {23, 168}, {24, 24},
  {25, 23}, {26, 170}, {27, 144}, {28, 67}, {29, 115}, {30, 39}, {31, 246},
  {32, 185}, {33, 104}, {34, 237}, {35, 244}, {36, 222}, {37, 212}, {38, 9},
  {39, 254}, {40, 230}, {41, 28}, {42, 28}, {43, 132}, {44, 221}, {45, 232},
  {46, 11}, {47, 153}, {48, 41}, {49, 39}, {50, 78}, {51, 196}, {54, 15},
  {55, 3}, {61, 167}, {62, 183}, {63, 119}, {64, 191}, {65, 118}, {66, 148},
  {67, 21}, {69, 243}, {70, 124}, {73, 38}, {74, 20}, {75, 158}, {76, 152},
  {77, 143}, {80, 14}, {81, 106}, {82, 49}, {83, 22}, {84, 143}, {85, 140},
  {86, 5}, {87, 150}, {89, 231}, {90, 183}, {91, 63}, {92, 54}, {93, 47},
  {100, 175}, {101, 102}, {102, 158}, {103, 208}, {104, 56}, {105, 93},
  {106, 138}, {107, 108}, {108, 32}, {109, 185}, {110, 84}, {111, 34},
  {112, 174}, {113, 124}, {114, 237}, {115, 4}, {116, 76}, {117, 128},
  {118, 56}, {119, 116}, {120, 134}, {121, 237}, {122, 203}, {123, 250},
  {124, 87}, {125, 203}, {126, 220}, {127, 25}, {128, 226}, {129, 46},
  {130, 29}, {131, 223}, {132, 85}, {133, 6}, {134, 229}, {135, 203},
  {136, 1}, {137, 195}, {138, 109}, {139, 168}, {140, 181}, {141, 47},
  {142, 72}, {143, 131}, {144, 127}, {146, 103}, {147, 154}, {148, 178},
  {149, 200}, {162, 189}, {192, 36}, {225, 208}, {230, 163}, {231, 105},
  {232, 151}, {233, 35}, {234, 150}, {235, 179}, {241, 90}, {242, 104},
  {243, 85}, {244, 95}, {245, 130}, {246, 184}, {247, 81}, {248, 8},
  {249, 204}, {250, 49}, {251, 170}, {252, 44}, {253, 83}, {254, 46},
  {256, 71}, {257, 131}, {258, 187}, {259, 92}, {260, 146}, {261, 179},
  {262, 12}, {263, 133}, {264, 49}, {265, 26}, {266, 193}, {267, 35},
  {268, 14}, {269, 109}, {270, 59}, {271, 22}, {275, 126}, {276, 18},
  {277, 62}, {280, 70}, {281, 48}, {282, 123}, {283, 74}, {284, 99},
  {285, 137}, {286, 210}, {287, 1}, {288, 20}, {290, 251}, {291, 10},
  {295, 234}, {296, 158}, {299, 19}, {300, 217}, {301, 243}, {310, 28},
  {311, 95}, {320, 243}, {321, 88}, {322, 243}, {323, 78}, {324, 132},
  {330, 23}, {331, 91}, {332, 236}, {333, 231}, {334, 72}, {335, 225},
  {336, 245}, {339, 199}, {340, 99}, {345, 209}, {350, 232}, {360, 11},
  {361, 93}, {370, 75}, {371, 10}, {372, 26}, {373, 117}, {375, 251},
  {376, 199}, {380, 232}, {385, 147}, {386, 132}, {387, 4}, {388, 8},
  {390, 156}, {395, 0}, {396, 50}, {397, 182}, {400, 110}, {401, 183},
  {410, 160}, {411, 106}, {412, 33}, {413, 77}, {435, 134}, {436, 193},
  {437, 30}, {440, 66}, {9000, 113}, {9005, 117}, {12900, 114},
  {12901, 254}, {12902, 140}, {12903, 249}, {12904, 77}, {12905, 49},
  {12915, 94}, {12918, 139}, {12919, 7}, {12920, 20},
};

struct _GstMavFrameParser {
  GstAdapter *adapter;
};

static guint16 gst_mav_frame_parser_crc_accumulate (guint16 crc, guint8 value);
static guint16 gst_mav_frame_parser_crc_calculate (const guint8 *data, gsize size);
static gboolean gst_mav_frame_parser_lookup_crc_extra (guint32 msgid, guint8 *crc_extra);
static gboolean gst_mav_frame_parser_validate_frame (
    const guint8 *data,
    gsize size,
    guint32 *msgid,
    guint8 *version,
    gchar **reason);

static guint16
gst_mav_frame_parser_crc_accumulate (guint16 crc, guint8 value)
{
  guint8 tmp;

  tmp = value ^ (crc & 0xff);
  tmp ^= tmp << 4;

  return (crc >> 8) ^ ((guint16) tmp << 8) ^ ((guint16) tmp << 3)
      ^ ((guint16) tmp >> 4);
}

static guint16
gst_mav_frame_parser_crc_calculate (const guint8 *data, gsize size)
{
  guint16 crc = 0xffff;
  gsize index;

  for (index = 0; index < size; index++) {
    crc = gst_mav_frame_parser_crc_accumulate (crc, data[index]);
  }

  return crc;
}

static gboolean
gst_mav_frame_parser_lookup_crc_extra (guint32 msgid, guint8 *crc_extra)
{
  guint left = 0;
  guint right = G_N_ELEMENTS (gst_mav_common_message_entries);

  while (left < right) {
    guint mid = left + ((right - left) / 2);
    const GstMavMessageEntry *entry = &gst_mav_common_message_entries[mid];

    if (entry->msgid == msgid) {
      *crc_extra = entry->crc_extra;
      return TRUE;
    }

    if (entry->msgid < msgid) {
      left = mid + 1;
    } else {
      right = mid;
    }
  }

  return FALSE;
}

static gboolean
gst_mav_frame_parser_validate_frame (
    const guint8 *data,
    gsize size,
    guint32 *msgid,
    guint8 *version,
    gchar **reason)
{
  guint8 payload_length;
  guint8 crc_extra;
  guint16 received_crc;
  guint16 calculated_crc;
  gsize expected_size;

  *reason = NULL;

  if (size < MAVLINK_V1_HEADER_SIZE + MAVLINK_CHECKSUM_SIZE) {
    *reason = g_strdup ("buffer shorter than the minimum MAVLink frame");
    return FALSE;
  }

  payload_length = data[1];

  if (data[0] == MAVLINK_V1_MAGIC) {
    *version = 1;
    expected_size = MAVLINK_V1_HEADER_SIZE + payload_length + MAVLINK_CHECKSUM_SIZE;
    *msgid = data[5];
    if (size != expected_size) {
      *reason = g_strdup ("buffer size does not match MAVLink v1 payload length");
      return FALSE;
    }

    if (!gst_mav_frame_parser_lookup_crc_extra (*msgid, &crc_extra)) {
      *reason = g_strdup ("message id is unknown to the bundled MAVLink common dialect");
      return FALSE;
    }

    calculated_crc = gst_mav_frame_parser_crc_calculate (data + 1, 5 + payload_length);
    calculated_crc = gst_mav_frame_parser_crc_accumulate (calculated_crc, crc_extra);
    received_crc = (guint16) data[6 + payload_length]
        | ((guint16) data[7 + payload_length] << 8);
  } else if (data[0] == MAVLINK_V2_MAGIC) {
    guint8 incompat_flags;
    gboolean signed_frame;

    *version = 2;
    incompat_flags = data[2];
    signed_frame = (incompat_flags & MAVLINK_V2_IFLAG_SIGNED) != 0;

    if ((incompat_flags & ~MAVLINK_V2_IFLAG_SIGNED) != 0) {
      *reason = g_strdup ("frame uses unsupported MAVLink v2 incompatibility flags");
      return FALSE;
    }

    expected_size = MAVLINK_V2_HEADER_SIZE + payload_length + MAVLINK_CHECKSUM_SIZE;
    if (signed_frame) {
      expected_size += MAVLINK_SIGNATURE_SIZE;
    }

    *msgid = (guint32) data[7] | ((guint32) data[8] << 8)
        | ((guint32) data[9] << 16);

    if (size != expected_size) {
      *reason = g_strdup ("buffer size does not match MAVLink v2 payload length");
      return FALSE;
    }

    if (!gst_mav_frame_parser_lookup_crc_extra (*msgid, &crc_extra)) {
      *reason = g_strdup ("message id is unknown to the bundled MAVLink common dialect");
      return FALSE;
    }

    calculated_crc = gst_mav_frame_parser_crc_calculate (data + 1, 9 + payload_length);
    calculated_crc = gst_mav_frame_parser_crc_accumulate (calculated_crc, crc_extra);
    received_crc = (guint16) data[10 + payload_length]
        | ((guint16) data[11 + payload_length] << 8);
  } else {
    *reason = g_strdup ("buffer does not start with a MAVLink v1 or v2 magic byte");
    return FALSE;
  }

  if (received_crc != calculated_crc) {
    *reason = g_strdup ("checksum validation failed");
    return FALSE;
  }

  return TRUE;
}

GstMavFrameParser *
gst_mav_frame_parser_new (void)
{
  GstMavFrameParser *parser;

  parser = g_new0 (GstMavFrameParser, 1);
  parser->adapter = gst_adapter_new ();

  return parser;
}

void
gst_mav_frame_parser_free (GstMavFrameParser *parser)
{
  if (parser == NULL) {
    return;
  }

  g_clear_object (&parser->adapter);
  g_free (parser);
}

void
gst_mav_frame_parser_reset (GstMavFrameParser *parser)
{
  g_return_if_fail (parser != NULL);

  gst_adapter_clear (parser->adapter);
}

void
gst_mav_frame_parser_push_buffer (GstMavFrameParser *parser, GstBuffer *buffer)
{
  g_return_if_fail (parser != NULL);
  g_return_if_fail (buffer != NULL);

  gst_adapter_push (parser->adapter, gst_buffer_ref (buffer));
}

GstMavFrameParserResult
gst_mav_frame_parser_next (
    GstMavFrameParser *parser,
    GstBuffer **out_buffer,
    guint32 *out_msgid,
    guint8 *out_version,
    guint *out_dropped_bytes,
    gchar **out_reason)
{
  gsize available;
  guint skip;
  guint8 header[MAVLINK_V2_HEADER_SIZE];
  guint8 magic;
  gsize expected_size;
  guint8 *frame_bytes;
  gchar *reason = NULL;

  g_return_val_if_fail (parser != NULL, GST_MAV_FRAME_PARSER_NEED_MORE_DATA);

  if (out_buffer != NULL) {
    *out_buffer = NULL;
  }
  if (out_msgid != NULL) {
    *out_msgid = 0;
  }
  if (out_version != NULL) {
    *out_version = 0;
  }
  if (out_dropped_bytes != NULL) {
    *out_dropped_bytes = 0;
  }
  if (out_reason != NULL) {
    *out_reason = NULL;
  }

  available = gst_adapter_available (parser->adapter);
  if (available == 0) {
    return GST_MAV_FRAME_PARSER_NEED_MORE_DATA;
  }

  for (skip = 0; skip < available; skip++) {
    guint8 byte;

    gst_adapter_copy (parser->adapter, &byte, skip, 1);
    if (byte == MAVLINK_V1_MAGIC || byte == MAVLINK_V2_MAGIC) {
      break;
    }
  }

  if (skip > 0) {
    gst_adapter_flush (parser->adapter, skip);
    if (out_dropped_bytes != NULL) {
      *out_dropped_bytes = skip;
    }
    if (out_reason != NULL) {
      *out_reason = g_strdup ("discarded bytes before the next MAVLink sync byte");
    }
    return GST_MAV_FRAME_PARSER_DROPPED_BYTES;
  }

  available = gst_adapter_available (parser->adapter);
  if (available < 2) {
    return GST_MAV_FRAME_PARSER_NEED_MORE_DATA;
  }

  gst_adapter_copy (parser->adapter, header, 0, MIN (available, (gsize) sizeof (header)));
  magic = header[0];

  if (magic == MAVLINK_V1_MAGIC) {
    if (available < MAVLINK_V1_HEADER_SIZE) {
      return GST_MAV_FRAME_PARSER_NEED_MORE_DATA;
    }

    expected_size = MAVLINK_V1_HEADER_SIZE + header[1] + MAVLINK_CHECKSUM_SIZE;
  } else {
    gboolean signed_frame;

    if (available < MAVLINK_V2_HEADER_SIZE) {
      return GST_MAV_FRAME_PARSER_NEED_MORE_DATA;
    }

    if ((header[2] & ~MAVLINK_V2_IFLAG_SIGNED) != 0) {
      gst_adapter_flush (parser->adapter, 1);
      if (out_dropped_bytes != NULL) {
        *out_dropped_bytes = 1;
      }
      if (out_reason != NULL) {
        *out_reason = g_strdup ("discarded a frame with unsupported MAVLink v2 incompatibility flags");
      }
      return GST_MAV_FRAME_PARSER_DROPPED_BYTES;
    }

    signed_frame = (header[2] & MAVLINK_V2_IFLAG_SIGNED) != 0;
    expected_size = MAVLINK_V2_HEADER_SIZE + header[1] + MAVLINK_CHECKSUM_SIZE;
    if (signed_frame) {
      expected_size += MAVLINK_SIGNATURE_SIZE;
    }
  }

  if (available < expected_size) {
    return GST_MAV_FRAME_PARSER_NEED_MORE_DATA;
  }

  frame_bytes = g_malloc (expected_size);
  gst_adapter_copy (parser->adapter, frame_bytes, 0, expected_size);

  if (!gst_mav_frame_parser_validate_frame (
          frame_bytes,
          expected_size,
          out_msgid,
          out_version,
          &reason)) {
    g_free (frame_bytes);
    gst_adapter_flush (parser->adapter, 1);
    if (out_dropped_bytes != NULL) {
      *out_dropped_bytes = 1;
    }
    if (out_reason != NULL) {
      *out_reason = reason;
    } else {
      g_free (reason);
    }
    return GST_MAV_FRAME_PARSER_DROPPED_BYTES;
  }

  g_free (frame_bytes);
  if (out_buffer != NULL) {
    GstClockTime pts = gst_adapter_prev_pts (parser->adapter, NULL);
    GstClockTime dts = gst_adapter_prev_dts (parser->adapter, NULL);
    *out_buffer = gst_adapter_take_buffer (parser->adapter, expected_size);
    *out_buffer = gst_buffer_make_writable (*out_buffer);
    GST_BUFFER_PTS (*out_buffer) = pts;
    GST_BUFFER_DTS (*out_buffer) = dts;
  } else {
    gst_adapter_flush (parser->adapter, expected_size);
  }

  return GST_MAV_FRAME_PARSER_HAVE_FRAME;
}