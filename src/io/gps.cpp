#include "gps.h"

#include <stdlib.h>
#include <string.h>

#include "control/control.h"
#include "core/profile.h"
#include "core/project.h"
#include "core/tasks.h"
#include "driver/serial.h"
#include "driver/time.h"
#include "util/cbor_helper.h"
#include "util/datetime.h"
#include "util/ring_buffer.h"

#ifdef USE_GPS

typedef enum {
  VER_INVALID,
  VER_M5 = 0x00040005,
  VER_M6 = 0x00040007,
  VER_M7 = 0x00070000,
  VER_M8 = 0x00080000,
  VER_M9 = 0x00190000,
  VER_M10 = 0x000A0000,
  VER_MAX = 0xFFFFFFFF,
} gps_version_t;

#define UBX_SYNC1_CHAR 0xb5
#define UBX_SYNC2_CHAR 0x62

#define UBX_MON_VER 0x0a04
#define UBX_MON_RF 0x0a38
#define UBX_SEC_SIG 0x2709
#define UBX_NAV_PVT 0x0107
#define UBX_NAV_SAT 0x0135
#define UBX_CFG_MSG 0x0601
#define UBX_CFG_RATE 0x0608
#define UBX_CFG_NAV5 0x0624
#define UBX_CFG_SBAS 0x0616
#define UBX_CFG_VALGET 0x068b
#define UBX_CFG_VALSET 0x068a
#define UBX_ACK_ACK 0x0501
#define UBX_ACK_NAK 0x0500

// Configuration database keys for M9/M10.
#define CFG_PM_OPERATEMODE 0x20d00001 // Power management: 0=Full power
#define CFG_SIGNAL_GPS_ENA 0x1031001f // GPS enable
#define CFG_SIGNAL_GLO_ENA 0x10310025 // GLONASS enable
#define CFG_SIGNAL_GAL_ENA 0x10310021 // Galileo enable
#define CFG_SIGNAL_BDS_ENA 0x10310022 // BeiDou enable
#define CFG_SIGNAL_GPS_L1CA_ENA 0x10310001
#define CFG_SIGNAL_GAL_E1_ENA 0x10310007
#define CFG_SIGNAL_BDS_B1_ENA 0x1031000d
#define CFG_SIGNAL_BDS_B1C_ENA 0x1031000f // M10 only
#define CFG_SIGNAL_GLO_L1_ENA 0x10310018
#define CFG_ITFM_ENABLE 0x1041000d // Interference (jamming) monitor

// Ground assistance configuration keys
#define CFG_NAVSPG_DYNMODEL 0x20110021 // Dynamic platform model
#define CFG_RATE_MEAS 0x30210001       // Measurement interval, U2 milliseconds
#define CFG_RATE_NAV 0x30210002        // Measurements per navigation solution, U2
#define CFG_RATE_TIMEREF 0x20210003    // Time reference, U1

#define CFG_MSGOUT_UBX_NAV_PVT_UART1 0x20910007 // UBX-NAV-PVT output rate on UART1
#define CFG_MSGOUT_UBX_NAV_SAT_UART1 0x20910016 // UBX-NAV-SAT output rate on UART1
#define CFG_MSGOUT_UBX_MON_RF_UART1 0x2091035a  // UBX-MON-RF output rate on UART1
#define CFG_MSGOUT_UBX_SEC_SIG_UART1 0x20910635 // UBX-SEC-SIG output rate on UART1

// At the 5 ms task period, this exceeds 115200-baud throughput.
static constexpr uint32_t GPS_RX_BYTES_PER_UPDATE = 128;
// Without a NAV-PVT for this long the fix no longer counts as locked.
static constexpr uint32_t GPS_SOLUTION_STALE_MS = 500;
// A configuration request without a reply for this long is passed over.
static constexpr uint32_t GPS_CONFIG_TIMEOUT_MS = 500;
// A solution delivered later than this behind the fastest one is treated as a
// receiver clock jump (time resolution, week rollover) rather than a delay.
static constexpr int32_t GPS_EPOCH_MAX_DELAY_MS = 1000;
// Interference reports arrive at 1 Hz; older ones no longer describe the signal.
static constexpr uint32_t GPS_INTERFERENCE_STALE_MS = 3000;
// Navigation rate on M8 and before the receiver generation is known.
static constexpr uint8_t GPS_DEFAULT_RATE_HZ = 10;
// Silence at a rate for this long moves detection to the next one. Receivers
// stream NMEA at 1 Hz by default, so the window spans an output epoch.
static constexpr uint32_t GPS_DETECT_LISTEN_MS = 1200;
// NMEA 0183 caps a sentence at 82 characters, "$" and "\r\n" included.
static constexpr uint8_t GPS_NMEA_MAX_LENGTH = 82;
// Longest UBX payload taken, but for NAV-SAT: a corrupted length costs the
// solutions that arrive within it.
static constexpr uint16_t GPS_UBX_MAX_LENGTH = 256;
// Satellites a NAV-SAT may list, across all constellations.
static constexpr uint8_t GPS_NAV_SAT_MAX_SATS = 64;

// Dynamic platform models: stationary for ground acquisition, airborne <4g armed.
static constexpr uint8_t GPS_DYN_MODEL_STATIONARY = 2;
static constexpr uint8_t GPS_DYN_MODEL_AIRBORNE_4G = 8;
static constexpr uint8_t GPS_DYN_MODEL_UNKNOWN = 0xff;
// Tracked when the profile selects nothing or the receiver rejects its selection.
static constexpr uint8_t GPS_FALLBACK_CONSTELLATIONS = GPS_CONSTELLATION_GPS | GPS_CONSTELLATION_GALILEO;

typedef struct {
  uint32_t baud;
  const char *pubx;
} gps_baudrate_t;

// One configuration database value; the key's size bits select its width.
typedef struct {
  uint32_t key;
  uint32_t value;
} gps_cfg_item_t;

typedef enum {
  CONSTELLATIONS_UNSENT,
  CONSTELLATIONS_SELECTED, // the profile selection, with explicit signals
  CONSTELLATIONS_FALLBACK, // GPS + Galileo after the receiver rejected the selection
} gps_constellation_request_t;

typedef enum {
  REPLY_NONE,
  REPLY_ACK,
  REPLY_NAK,
} gps_reply_t;

typedef enum {
  UBX_SYNC1,
  UBX_SYNC2,
  UBX_CLASS,
  UBX_ID,
  UBX_LENGTH,
  UBX_PAYLOAD,
  UBX_CHECKSUM,
} gps_ubx_parser_state_t;

typedef struct {
  uint16_t measRate;
  uint16_t navRate;
  uint16_t timeRef;
} ubx_cfg_rate_t;

typedef struct {
  uint16_t mask;              // Parameters bitmask
  uint8_t dynModel;           // Dynamic platform model
  uint8_t fixMode;            // Position fixing mode
  int32_t fixedAlt;           // Fixed altitude for 2D fix mode [cm]
  uint32_t fixedAltVar;       // Fixed altitude variance [cm^2]
  int8_t minElev;             // Minimum elevation for a GNSS satellite [deg]
  uint8_t drLimit;            // Max time to perform dead reckoning [s]
  uint16_t pDop;              // Position DOP mask [0.1]
  uint16_t tDop;              // Time DOP mask [0.1]
  uint16_t pAcc;              // Position accuracy mask [m]
  uint16_t tAcc;              // Time accuracy mask [m]
  uint8_t staticHoldThresh;   // Static hold threshold [cm/s]
  uint8_t dgnssTimeout;       // DGNSS timeout [s]
  uint8_t cnoThreshNumSVs;    // Number of satellites required above CNO mask
  uint8_t cnoThresh;          // CNO threshold for deciding satellites [dBHz]
  uint8_t reserved0[2];       // Reserved
  uint16_t staticHoldMaxDist; // Static hold max distance [m]
  uint8_t utcStandard;        // UTC standard to be used
  uint8_t reserved1[5];       // Reserved
} ubx_cfg_nav5_t;

typedef struct {
  uint8_t mode;
  uint8_t usage;
  uint8_t maxSBAS;
  uint8_t scanmode2;
  uint32_t scanmode1;
} ubx_cfg_sbas_t;

typedef struct {
  uint8_t version;
  uint8_t layer;
  uint8_t reserved[2];
  uint32_t cfgDataKey;
} ubx_cfg_valget_t;

// Satellite info for NAV-SAT message
typedef struct {
  uint8_t gnssId; // GNSS identifier (0=GPS, 1=SBAS, 2=Galileo, 3=BeiDou, 5=QZSS, 6=GLONASS)
  uint8_t svId;   // Satellite identifier
  uint8_t cno;    // Carrier to noise ratio (dBHz)
  int8_t elev;    // Elevation (deg)
  int16_t azim;   // Azimuth (deg)
  int16_t prRes;  // Pseudorange residual (0.1m)
  uint32_t flags; // Flags
} ubx_nav_sat_info_t;

#define NAV_SAT_FLAGS_SV_USED 0x08 // Satellite is used in the navigation solution

typedef struct {
  uint32_t iTOW;   // GPS time of week [ms]
  uint8_t version; // Message version (1)
  uint8_t numSvs;  // Number of satellites
  uint8_t reserved1[2];
  ubx_nav_sat_info_t sats[]; // Variable length array
} ubx_nav_sat_t;

/* Valid field bits */
#define VALID_DATE 0x01           // Valid UTC Date
#define VALID_TIME 0x02           // Valid UTC Time of Day
#define VALID_FULLY_RESOLVED 0x04 // UTC Time of Day has been fully resolved
#define VALID_MAG 0x08            // Valid Magnetic Declination

/* Flags field bits */
#define FLAGS_GNSS_FIX_OK 0x01    // Valid fix (i.e. within DOP & accuracy masks)
#define FLAGS_DIFF_SOLN 0x02      // Differential corrections were applied
#define FLAGS_PSM_STATE_MASK 0x1C // Power Save Mode state (3 bits)
#define FLAGS_PSM_STATE_SHIFT 2   // PSM state bit shift
#define FLAGS_HEAD_VEH_VALID 0x20 // heading of vehicle is valid
#define FLAGS_CARR_SOLN_MASK 0xC0 // Carrier phase range solution status (2 bits)
#define FLAGS_CARR_SOLN_SHIFT 6   // Carrier solution bit shift
// Carrier phase solution status:
// 0: no carrier phase solution
// 1: float solution (no fixed integer carrier phase)
// 2: fixed solution (integer carrier phase)

/* Flags2 field bits */
#define FLAGS2_CONFIRMED_AVAI 0x01 // Information about UTC Date and Time of Day validity confirmation is available
#define FLAGS2_CONFIRMED_DATE 0x02 // UTC Date validity could be confirmed
#define FLAGS2_CONFIRMED_TIME 0x04 // UTC Time of Day validity could be confirmed
#define FLAGS2_DR_SOLUTION_OK 0x08 // If the odometer dead-reckoning solution is valid

/* Flags3 field bits */
#define FLAGS3_INVALID_LLAT 0x01 // Invalid lon/lat
#define FLAGS3_INVALID_ALT 0x02  // Invalid altitude
#define FLAGS3_INVALID_VEL 0x04  // Invalid velocity
#define FLAGS3_INVALID_MAG 0x08  // Invalid magnetic declination
#define FLAGS3_INVALID_POS 0x10  // Position invalid
#define FLAGS3_INVALID_DAGE 0x20 // Differential age exceeded age limit - non-RTK
#define FLAGS3_INVALID_BASE 0x40 // Invalid baseline - RTK
#define FLAGS3_INVALID_HEAD 0x80 // Invalid heading

typedef struct {
  uint32_t iTOW;        // GPS time of week [ms]
  uint16_t year;        // Year (UTC)
  uint8_t month;        // Month, range 1..12 (UTC)
  uint8_t day;          // Day of month, range 1..31 (UTC)
  uint8_t hour;         // Hour of day, range 0..23 (UTC)
  uint8_t min;          // Minute of hour, range 0..59 (UTC)
  uint8_t sec;          // Seconds of minute, range 0..60 (UTC)
  uint8_t valid;        // Validity flags
  uint32_t tAcc;        // Time accuracy estimate [ns]
  int32_t nano;         // Fraction of second, range -1e9..1e9 (UTC) [ns]
  uint8_t fixType;      // GNSSfix Type: 0=no fix, 1=DR only, 2=2D, 3=3D, 4=GNSS+DR, 5=Time only
  uint8_t flags;        // Fix status flags
  uint8_t flags2;       // Additional flags
  uint8_t numSV;        // Number of satellites used in Nav Solution
  int32_t lon;          // Longitude [1e-7 deg]
  int32_t lat;          // Latitude [1e-7 deg]
  int32_t height;       // Height above ellipsoid [mm]
  int32_t hMSL;         // Height above mean sea level [mm]
  uint32_t hAcc;        // Horizontal accuracy estimate [mm]
  uint32_t vAcc;        // Vertical accuracy estimate [mm]
  int32_t velN;         // NED north velocity [mm/s]
  int32_t velE;         // NED east velocity [mm/s]
  int32_t velD;         // NED down velocity [mm/s]
  int32_t gSpeed;       // Ground Speed (2-D) [mm/s]
  int32_t headMot;      // Heading of motion (2-D) [1e-5 deg]
  uint32_t sAcc;        // Speed accuracy estimate [mm/s]
  uint32_t headAcc;     // Heading accuracy estimate [1e-5 deg]
  uint16_t pDOP;        // Position DOP [0.01]
  uint16_t flags3;      // Additional flags
  uint8_t reserved1[4]; // Reserved
  int32_t headVeh;      // Heading of vehicle (2-D), only valid when headVehValid is set [1e-5 deg]
  int16_t magDec;       // Magnetic declination [1e-2 deg]
  uint16_t magAcc;      // Magnetic declination accuracy [1e-2 deg]
} ubx_nav_pvt_t;

static uint8_t tx_data[128];
static ring_buffer_t tx_buffer = {
    .buffer = tx_data,
    .head = 0,
    .tail = 0,
    .size = 128,
};

static DMA_RAM uint8_t rx_data[512];
static ring_buffer_t rx_buffer = {
    .buffer = rx_data,
    .head = 0,
    .tail = 0,
    .size = 512,
};

serial_port_t serial_gps = {
    .rx_buffer = &rx_buffer,
    .tx_buffer = &tx_buffer,

    .tx_done = true,
};

// UBX frame being received. Handlers read the payload through the UBX
// structs, so it is aligned for their widest field.
static struct {
  gps_ubx_parser_state_t state;
  uint16_t class_id;
  uint16_t offset; // payload bytes stored, or length and checksum bytes seen
  uint16_t length;
  uint8_t ck_a;
  uint8_t ck_b;
  alignas(4) uint8_t payload[sizeof(ubx_nav_sat_t) + GPS_NAV_SAT_MAX_SATS * sizeof(ubx_nav_sat_info_t)];
} ubx = {};
// NMEA sentence being checked; NMEA only identifies the receiver's baud rate.
static struct {
  uint8_t length;   // characters since '$', 0 outside a sentence
  uint8_t star;     // length at '*', 0 before it
  uint8_t checksum; // XOR of the characters between '$' and '*'
  uint8_t received; // checksum digits after '*'
} nmea = {};

// Driver state for the attached receiver.
static struct {
  bool is_init;
  uint8_t baud_index;  // into baudrates; entry 0 is the operating rate
  bool baud_detected;  // a valid frame arrived at this rate
  uint32_t wait_start_ms; // start of the current state's wait or last request
  gps_reply_t reply;      // latest ACK/NAK since the last request
  gps_constellation_request_t constellation_request;
  uint8_t nav_rate_hz;
  uint8_t dynamic_model; // running, or requested in GPS_CONFIG_FLIGHT_MODEL
  // time_millis() minus NAV-PVT iTOW at the fastest recent delivery.
  bool epoch_offset_valid;
  uint32_t epoch_offset_ms;
  uint32_t last_itow;
  uint32_t jamming_update_ms;
  uint32_t spoofing_update_ms;
} receiver = {
    .nav_rate_hz = GPS_DEFAULT_RATE_HZ,
    .dynamic_model = GPS_DYN_MODEL_UNKNOWN,
};

// GPS status tracking
gps_status_t gps_status = {
    .state = GPS_DETECT_BAUD,
    .version = VER_INVALID,
    .fix_type = GPS_FIX_NONE,
    .power_mode = GPS_POWER_UNKNOWN,
};

static const gps_baudrate_t baudrates[] = {
    {115200, "$PUBX,41,1,0003,0001,115200,0*1E\r\n"},
    {230400, "$PUBX,41,1,0003,0001,230400,0*1C\r\n"},
    {460800, "$PUBX,41,1,0003,0001,460800,0*13\r\n"},
    {57600, "$PUBX,41,1,0003,0001,57600,0*2D\r\n"},
    {38400, "$PUBX,41,1,0003,0001,38400,0*26\r\n"},
    {19200, "$PUBX,41,1,0003,0001,19200,0*23\r\n"},
    {9600, "$PUBX,41,1,0003,0001,9600,0*16\r\n"},
};

static void gps_crc(uint8_t *ck_a, uint8_t *ck_b, uint8_t data) {
  *ck_a = *ck_a + data;
  *ck_b = *ck_b + *ck_a;
}

static bool gps_send_message(const uint16_t class_id, const uint8_t *payload, const uint16_t size) {
  if (serial_bytes_free(&serial_gps) < 8u + size)
    return false;

  const uint8_t header[] = {
      UBX_SYNC1_CHAR,
      UBX_SYNC2_CHAR,
      uint8_t(class_id >> 8),
      uint8_t(class_id & 0xff),
      uint8_t(size & 0xFF),
      uint8_t(size >> 8),
  };

  uint8_t crc[2] = {0, 0};
  for (uint32_t i = 0; i < sizeof(header) - 2; i++) {
    gps_crc(&crc[0], &crc[1], header[2 + i]);
  }
  for (uint32_t i = 0; i < size; i++) {
    gps_crc(&crc[0], &crc[1], payload[i]);
  }

  serial_write_bytes(&serial_gps, header, sizeof(header));
  serial_write_bytes(&serial_gps, payload, size);
  serial_write_bytes(&serial_gps, crc, sizeof(crc));

  return true;
}

// M9 and M10 are configured through the configuration database (CFG-VALSET);
// the M8 takes the legacy CFG messages.
static bool gps_has_cfg_database() {
  return gps_status.version == VER_M9 || gps_status.version == VER_M10;
}

// Send M9/M10 configuration values to RAM as one CFG-VALSET transaction: the
// receiver applies all of them or rejects the message with a NAK.
static bool gps_send_cfg_items(const gps_cfg_item_t *items, uint32_t count) {
  if (!gps_has_cfg_database())
    return false;
  uint8_t config[4 + 12 * 8] = {0, 0x01, 0, 0};
  uint32_t size = 4;
  for (uint32_t i = 0; i < count; i++) {
    // Size bits 28-30: 1 = bit and 2 = byte take one byte, 3 two, 4 four.
    const uint32_t size_id = (items[i].key >> 28) & 0x7;
    const uint32_t width = size_id >= 3 ? 1u << (size_id - 2) : 1;
    if (size + 4 + width > sizeof(config))
      return false;
    for (uint32_t b = 0; b < 4; b++)
      config[size++] = uint8_t(items[i].key >> (8 * b));
    for (uint32_t b = 0; b < width; b++)
      config[size++] = uint8_t(items[i].value >> (8 * b));
  }
  return gps_send_message(UBX_CFG_VALSET, config, size);
}

static bool gps_send_cfg_valset(uint32_t key, uint8_t value) {
  const gps_cfg_item_t item = {key, value};
  return gps_send_cfg_items(&item, 1);
}

// Starts the wait for the reply to the configuration just sent.
static void gps_await_reply() {
  receiver.reply = REPLY_NONE;
  receiver.wait_start_ms = time_millis();
}

static bool gps_config_timed_out() {
  return (time_millis() - receiver.wait_start_ms) > GPS_CONFIG_TIMEOUT_MS;
}

// The receiver answered the pending configuration, or will not.
static bool gps_config_settled() {
  return receiver.reply != REPLY_NONE || gps_config_timed_out();
}

// Output rate of a message on UART1, in navigation solutions per message.
static void gps_set_message_rate(uint16_t class_id, uint8_t rate, uint32_t cfg_key) {
  if (gps_has_cfg_database()) {
    gps_send_cfg_valset(cfg_key, rate);
    return;
  }
  // Class, id, then the rate on each of the six ports; UART1 is the second.
  const uint8_t cfg_msg[] = {uint8_t(class_id >> 8), uint8_t(class_id & 0xff), 0, rate, 0, 0, 0, 0};
  gps_send_message(UBX_CFG_MSG, cfg_msg, sizeof(cfg_msg));
}

// Fastest navigation rate the receiver sustains for the tracked selection
// without its optional high-performance mode. M10 rates follow the MAX-M10S
// datasheet (R06) with BeiDou on B1C; the M9 tracks four GNSS at 25 Hz.
static uint8_t gps_nav_rate_for(uint8_t selection) {
  if (gps_status.version == VER_M9)
    return 25;
  if (gps_status.version != VER_M10)
    return GPS_DEFAULT_RATE_HZ;
  switch (__builtin_popcount(selection)) {
  case 1:
    return 18;
  case 2:
    return 10;
  case 3:
    return (selection & GPS_CONSTELLATION_GLONASS) ? 6 : 8;
  default:
    return 4;
  }
}

static void gps_set_update_rate() {
  // Round the interval up so the receiver never runs above its limit.
  const uint16_t interval_ms = (1000 + receiver.nav_rate_hz - 1) / receiver.nav_rate_hz;
  if (gps_has_cfg_database()) {
    const gps_cfg_item_t config[] = {
        {CFG_RATE_MEAS, interval_ms},
        {CFG_RATE_NAV, 1},
        {CFG_RATE_TIMEREF, 1},
    };
    gps_send_cfg_items(config, 3);
  } else {
    const ubx_cfg_rate_t rate = {.measRate = interval_ms, .navRate = 1, .timeRef = 1};
    gps_send_message(UBX_CFG_RATE, (const uint8_t *)&rate, sizeof(rate));
  }
}

static uint8_t gps_profile_constellations() {
  const uint8_t selection = profile.gps.constellations & 0x0f;
  return selection ? selection : GPS_FALLBACK_CONSTELLATIONS;
}

// Select the tracked GNSS in RAM; no receiver flash writes. With signals, each
// constellation's L1 signal is set explicitly: the M10 tracks BeiDou B1I only
// without GLONASS and then at 3 Hz with GPS and Galileo, so it uses B1C, which
// combines with GLONASS and allows 8 Hz. Without signals only the
// constellation switches are sent, which every M9/M10 firmware accepts.
static bool gps_set_constellations(uint8_t selection, bool signals) {
  const bool gps = selection & GPS_CONSTELLATION_GPS;
  const bool glonass = selection & GPS_CONSTELLATION_GLONASS;
  const bool galileo = selection & GPS_CONSTELLATION_GALILEO;
  const bool beidou = selection & GPS_CONSTELLATION_BEIDOU;
  const bool m10 = gps_status.version == VER_M10;
  const gps_cfg_item_t config[] = {
      {CFG_SIGNAL_GPS_ENA, gps},
      {CFG_SIGNAL_GLO_ENA, glonass},
      {CFG_SIGNAL_GAL_ENA, galileo},
      {CFG_SIGNAL_BDS_ENA, beidou},
      {CFG_SIGNAL_GPS_L1CA_ENA, gps},
      {CFG_SIGNAL_GLO_L1_ENA, glonass},
      {CFG_SIGNAL_GAL_E1_ENA, galileo},
      {CFG_SIGNAL_BDS_B1_ENA, beidou && !m10},
      {CFG_SIGNAL_BDS_B1C_ENA, beidou && m10}, // last: the M9 has no B1C key
  };
  const uint32_t count = !signals ? 4 : m10 ? 9 : 8;
  return gps_send_cfg_items(config, count);
}

// Satellite diagnostics at about 2 Hz, whatever the navigation rate.
static void gps_set_nav_sat_messages(bool enable) {
  const uint8_t every = MAX(receiver.nav_rate_hz / 2, 1);
  gps_set_message_rate(UBX_NAV_SAT, enable ? every : 0, CFG_MSGOUT_UBX_NAV_SAT_UART1);
}

// Interference reports at 1 Hz. MON-RF carries the jamming state, antenna
// status and noise; on the M10, SEC-SIG adds spoofing detection. The SEC-SIG
// output goes in its own transaction so a rejection leaves MON-RF configured.
static void gps_set_interference_messages() {
  const gps_cfg_item_t rf[] = {
      {CFG_ITFM_ENABLE, 1},
      {CFG_MSGOUT_UBX_MON_RF_UART1, receiver.nav_rate_hz},
  };
  gps_send_cfg_items(rf, 2);
  if (gps_status.version == VER_M10)
    gps_send_cfg_valset(CFG_MSGOUT_UBX_SEC_SIG_UART1, receiver.nav_rate_hz);
}

static uint8_t gps_wanted_dynamic_model() {
  return flags.arm_state ? GPS_DYN_MODEL_AIRBORNE_4G : GPS_DYN_MODEL_STATIONARY;
}

static bool gps_request_dynamic_model(uint8_t model) {
  if (gps_has_cfg_database())
    return gps_send_cfg_valset(CFG_NAVSPG_DYNMODEL, model);
  const ubx_cfg_nav5_t cfg_nav5 = {
      .mask = 0x0001, // Only update dynModel; preserve receiver defaults.
      .dynModel = model,
  };
  return gps_send_message(UBX_CFG_NAV5, (const uint8_t *)&cfg_nav5, sizeof(cfg_nav5));
}

// Stamp a solution by its receiver epoch instead of its delivery. UART
// transfer and IO scheduling only ever delay delivery, so the smallest
// arrival-minus-iTOW offset carries just the clock difference and the
// receiver's fixed output latency. Consecutive stamps are then spaced by the
// measurement interval, and a delayed burst keeps its real age. Each delayed
// delivery raises the offset by 1 ms: far faster than the clocks drift apart,
// yet it shifts a stamp by at most 1 ms however long the delay.
static uint32_t gps_epoch_ms(uint32_t itow, uint32_t arrival_ms) {
  const uint32_t offset = arrival_ms - itow;
  const int32_t delay = int32_t(offset - receiver.epoch_offset_ms);
  if (!receiver.epoch_offset_valid || delay < 0 || delay > GPS_EPOCH_MAX_DELAY_MS) {
    receiver.epoch_offset_ms = offset;
    receiver.epoch_offset_valid = true;
  } else if (delay > 0) {
    receiver.epoch_offset_ms++;
  }
  return itow + receiver.epoch_offset_ms;
}

// Fix quality in percent, from the satellites used, DOP and accuracy.
static uint8_t gps_fix_quality(const ubx_nav_pvt_t *nav_pvt) {
  if (nav_pvt->fixType < GPS_FIX_3D)
    return 0;
  const uint8_t sat_quality = (nav_pvt->numSV > 12) ? 40 : (nav_pvt->numSV * 40 / 12);
  const uint8_t dop_quality = (nav_pvt->pDOP < 200) ? 30 : (30 * 200 / nav_pvt->pDOP);
  const uint8_t acc_quality = (nav_pvt->hAcc < 5000) ? 30 : (30 * 5000 / nav_pvt->hAcc);
  return sat_quality + dop_quality + acc_quality;
}

static void gps_handle_nav_pvt(const uint8_t *payload, const uint16_t size) {
  if (size < sizeof(ubx_nav_pvt_t))
    return;

  const ubx_nav_pvt_t *nav_pvt = (const ubx_nav_pvt_t *)payload;
  // Report the rate the receiver delivers, not the one requested.
  const uint32_t interval_ms = nav_pvt->iTOW - receiver.last_itow;
  if (receiver.epoch_offset_valid && interval_ms > 0 && interval_ms <= 1000)
    gps_status.update_rate = (1000 + interval_ms / 2) / interval_ms;
  receiver.last_itow = nav_pvt->iTOW;
  const uint32_t epoch_ms = gps_epoch_ms(nav_pvt->iTOW, time_millis());

  // Publish one complete solution before Flight can consume navigation data.
  taskENTER_CRITICAL();
  state.gps_health.lock = (nav_pvt->flags & FLAGS_GNSS_FIX_OK) &&
                          (nav_pvt->fixType == GPS_FIX_3D || nav_pvt->fixType == GPS_FIX_GNSS_DR) &&
                          (nav_pvt->numSV >= GPS_MIN_SATS_FOR_LOCK);
  state.gps_sats = nav_pvt->numSV;
  state.gps_coord.lon = nav_pvt->lon;
  state.gps_coord.lat = nav_pvt->lat;
  state.gps_altitude = nav_pvt->hMSL / 1000.0f;
  state.gps_heading = nav_pvt->headMot / 100000.0f;
  state.gps_heading_accuracy = nav_pvt->headAcc / 100000.0f;
  state.gps_horizontal_accuracy = nav_pvt->hAcc * 0.001f;
  state.gps_speed_accuracy = nav_pvt->sAcc * 0.001f; // mm/s to m/s
  state.gps_vertical_accuracy = nav_pvt->vAcc * 0.001f;
  state.gps_last_update_ms = epoch_ms;
  state.gps_speed = nav_pvt->gSpeed * 0.001f; // mm/s to m/s
  state.gps_velocity = {{nav_pvt->velN * 0.001f, nav_pvt->velE * 0.001f, nav_pvt->velD * -0.001f}};
  taskEXIT_CRITICAL();

  const uint8_t time_valid = VALID_DATE | VALID_TIME | VALID_FULLY_RESOLVED;
  if ((nav_pvt->valid & time_valid) == time_valid) {
    const datetime_t utc = {
        .year = nav_pvt->year,
        .month = nav_pvt->month,
        .day = nav_pvt->day,
        .hour = nav_pvt->hour,
        .minute = nav_pvt->min,
        .second = nav_pvt->sec,
        .millisecond = 0,
    };
    // nano is signed and rounds the seconds field, so apply it separately.
    datetime_set_epoch_ms(datetime_to_epoch_ms(&utc) + nav_pvt->nano / 1000000);
  }

  gps_status.fix_type = nav_pvt->fixType;
  gps_status.fix_quality = gps_fix_quality(nav_pvt);
  gps_status.sats_used = nav_pvt->numSV;
  gps_status.pdop = nav_pvt->pDOP;
  gps_status.height = nav_pvt->height;
  gps_status.vel_n = nav_pvt->velN;
  gps_status.vel_e = nav_pvt->velE;
  gps_status.vel_d = nav_pvt->velD;
  gps_status.h_acc = nav_pvt->hAcc;
  gps_status.v_acc = nav_pvt->vAcc;
  gps_status.speed_acc = nav_pvt->sAcc;
  gps_status.head_acc = nav_pvt->headAcc;
}

static gps_constellation_t *gps_constellation_for(uint8_t gnss_id) {
  switch (gnss_id) {
  case 0:
    return &gps_status.gps;
  case 2:
    return &gps_status.galileo;
  case 3:
    return &gps_status.beidou;
  case 6:
    return &gps_status.glonass;
  default: // SBAS, QZSS
    return NULL;
  }
}

static void gps_handle_nav_sat(const uint8_t *payload, const uint16_t size) {
  if (size < sizeof(ubx_nav_sat_t))
    return;

  const ubx_nav_sat_t *nav_sat = (const ubx_nav_sat_t *)payload;
  const uint8_t sat_count = MIN(nav_sat->numSvs, (size - sizeof(ubx_nav_sat_t)) / sizeof(ubx_nav_sat_info_t));

  gps_status.gps = {};
  gps_status.glonass = {};
  gps_status.galileo = {};
  gps_status.beidou = {};
  gps_status.sats_in_view = sat_count;

  uint32_t total_cno = 0;
  uint8_t cno_count = 0;
  for (uint8_t i = 0; i < sat_count; i++) {
    const ubx_nav_sat_info_t *sat = &nav_sat->sats[i];
    if (sat->cno > 0) {
      total_cno += sat->cno;
      cno_count++;
    }

    gps_constellation_t *constellation = gps_constellation_for(sat->gnssId);
    if (!constellation)
      continue;
    constellation->sats_in_view++;
    constellation->enabled = 1;
    if (sat->flags & NAV_SAT_FLAGS_SV_USED)
      constellation->sats_used++;
    if (sat->cno > 30) // one good signal makes the constellation healthy
      constellation->healthy = 1;
  }
  gps_status.avg_cno = cno_count > 0 ? total_cno / cno_count : 0;
}

static void gps_handle_mon_rf(const uint8_t *payload, const uint16_t size) {
  // Header, then one 24-byte block per RF band; M9/M10 have only L1.
  if (size < 4 + 24 || payload[1] == 0)
    return;
  const uint8_t *block = payload + 4;
  gps_status.antenna_status = block[2];
  gps_status.noise_per_ms = block[12] | (block[13] << 8);
  gps_status.agc_count = block[14] | (block[15] << 8);
  gps_status.cw_jamming = block[16];
  // Where the receiver reports SEC-SIG, that carries jamming instead. The
  // M10 on SPG 5.10 has no SEC-SIG; its MON-RF state then counts.
  if (time_millis() - receiver.spoofing_update_ms > GPS_INTERFERENCE_STALE_MS) {
    state.gps_health.jamming = block[1] & 0x03;
    receiver.jamming_update_ms = time_millis();
  }
}

static void gps_handle_sec_sig(const uint8_t *payload, const uint16_t size) {
  // Version 1 has separate jamming and spoofing bytes; version 2 packs both.
  uint8_t jamming, spoofing;
  if (size >= 12 && payload[0] == 1) {
    jamming = (payload[4] >> 1) & 0x03;
    spoofing = (payload[8] >> 1) & 0x07;
  } else if (size >= 4 && payload[0] == 2) {
    jamming = (payload[1] >> 1) & 0x03;
    spoofing = (payload[1] >> 4) & 0x07;
  } else {
    return;
  }
  state.gps_health.jamming = jamming;
  state.gps_health.spoofing = spoofing <= GPS_SPOOFING_MULTIPLE ? spoofing : GPS_SPOOFING_UNKNOWN;
  receiver.jamming_update_ms = receiver.spoofing_update_ms = time_millis();
}

static void gps_handle_mon_ver(const uint8_t *payload, const uint16_t size) {
  // 30 bytes of software version, then the hardware version as hex text.
  if (size < 40)
    return;

  uint32_t version = 0;
  uint32_t i = 30;
  while (i < 40 && (payload[i] == ' ' || payload[i] == '\t'))
    i++;
  if (i + 1 < 40 && payload[i] == '0' && (payload[i + 1] == 'x' || payload[i + 1] == 'X'))
    i += 2;
  for (; i < 40 && payload[i] != '\0'; i++) {
    const uint8_t c = payload[i];
    uint8_t nibble = 0;
    if (c >= '0' && c <= '9') {
      nibble = c - '0';
    } else if (c >= 'a' && c <= 'f') {
      nibble = 10 + (c - 'a');
    } else if (c >= 'A' && c <= 'F') {
      nibble = 10 + (c - 'A');
    } else {
      break;
    }
    if (version > 0x0FFFFFFFU) {
      version = 0;
      break;
    }
    version = (version << 4) | nibble;
  }

  if (version != VER_M8 && version != VER_M9 && version != VER_M10) {
    gps_status.version = VER_INVALID;
    gps_status.state = GPS_NOT_DETECTED;
  } else {
    gps_status.version = version;
  }
}

// Answer to the power mode query.
static void gps_handle_cfg_valget(const uint8_t *payload, const uint16_t size) {
  // version, layer, reserved[2], then the little-endian key and its value.
  if (size < 9)
    return;
  const uint32_t key = payload[4] | (payload[5] << 8) | (payload[6] << 16) | (payload[7] << 24);
  if (key != CFG_PM_OPERATEMODE)
    return;
  gps_status.power_mode = payload[8];
}

static void gps_handle_packet(const uint16_t class_id, const uint8_t *payload, const uint16_t size) {
  switch (class_id) {
  case UBX_NAV_PVT:
    gps_handle_nav_pvt(payload, size);
    break;
  case UBX_NAV_SAT:
    gps_handle_nav_sat(payload, size);
    break;
  case UBX_MON_RF:
    gps_handle_mon_rf(payload, size);
    break;
  case UBX_SEC_SIG:
    gps_handle_sec_sig(payload, size);
    break;
  case UBX_MON_VER:
    gps_handle_mon_ver(payload, size);
    break;
  case UBX_CFG_VALGET:
    gps_handle_cfg_valget(payload, size);
    break;
  case UBX_ACK_ACK:
    receiver.reply = REPLY_ACK;
    break;
  case UBX_ACK_NAK:
    receiver.reply = REPLY_NAK;
    break;
  default:
    break;
  }
}

// Reports a complete UBX frame with a valid checksum, after handling it.
static bool gps_parse_ubx(uint8_t data) {
  switch (ubx.state) {
  case UBX_SYNC1:
    if (data == UBX_SYNC1_CHAR)
      ubx.state = UBX_SYNC2;
    break;
  case UBX_SYNC2:
    if (data != UBX_SYNC2_CHAR) {
      ubx.state = UBX_SYNC1;
      break;
    }
    ubx.ck_a = 0;
    ubx.ck_b = 0;
    ubx.state = UBX_CLASS;
    break;
  case UBX_CLASS:
    gps_crc(&ubx.ck_a, &ubx.ck_b, data);
    ubx.class_id = data << 8;
    ubx.state = UBX_ID;
    break;
  case UBX_ID:
    gps_crc(&ubx.ck_a, &ubx.ck_b, data);
    ubx.class_id |= data;
    ubx.offset = 0;
    ubx.state = UBX_LENGTH;
    break;
  case UBX_LENGTH: {
    gps_crc(&ubx.ck_a, &ubx.ck_b, data);
    if (ubx.offset++ == 0) {
      ubx.length = data;
      break;
    }
    ubx.length |= data << 8;
    ubx.offset = 0;
    const uint16_t max_length = ubx.class_id == UBX_NAV_SAT ? sizeof(ubx.payload) : GPS_UBX_MAX_LENGTH;
    if (ubx.length > max_length)
      ubx.state = UBX_SYNC1;
    else
      ubx.state = ubx.length > 0 ? UBX_PAYLOAD : UBX_CHECKSUM;
    break;
  }
  case UBX_PAYLOAD:
    gps_crc(&ubx.ck_a, &ubx.ck_b, data);
    ubx.payload[ubx.offset++] = data;
    if (ubx.offset == ubx.length) {
      ubx.offset = 0;
      ubx.state = UBX_CHECKSUM;
    }
    break;
  case UBX_CHECKSUM:
    if (ubx.offset++ == 0) {
      if (data != ubx.ck_a)
        ubx.state = UBX_SYNC1;
      break;
    }
    ubx.state = UBX_SYNC1;
    if (data != ubx.ck_b)
      break;
    gps_handle_packet(ubx.class_id, ubx.payload, ubx.length);
    return true;
  }
  return false;
}

// Recognises a complete NMEA sentence with a valid checksum.
static bool gps_parse_nmea(uint8_t data) {
  if (data == '$') {
    nmea = {.length = 1};
    return false;
  }
  if (nmea.length == 0)
    return false;
  if (++nmea.length > GPS_NMEA_MAX_LENGTH || data < ' ' || data > '~') {
    nmea.length = 0;
    return false;
  }
  if (nmea.star == 0) {
    if (data == '*')
      nmea.star = nmea.length;
    else
      nmea.checksum ^= data;
    return false;
  }

  uint8_t value = 0;
  if (data >= '0' && data <= '9') {
    value = data - '0';
  } else if (data >= 'A' && data <= 'F') {
    value = data - 'A' + 10;
  } else {
    nmea.length = 0;
    return false;
  }
  nmea.received = (nmea.received << 4) | value;
  if (nmea.length - nmea.star < 2)
    return false;

  nmea.length = 0;
  return nmea.received == nmea.checksum;
}

// Preserves partial frames between calls and handles at most one packet.
static void gps_read_ublox() {
  uint8_t byte = 0;
  for (uint32_t count = 0; count < GPS_RX_BYTES_PER_UPDATE && serial_read_byte(&serial_gps, &byte); count++) {
    if (gps_parse_ubx(byte))
      return;
  }
}

// Reports whether a valid UBX or NMEA frame arrived; UBX replies such as the
// version are handled as usual. A receiver at its defaults can saturate the
// line with NMEA, so drain the whole buffer: a smaller read lets the RX ring
// overrun on every sync, and no frame longer than one read arrives intact.
static bool gps_read_detect() {
  bool detected = false;
  uint8_t byte = 0;
  for (uint32_t count = 0; count < serial_gps.rx_buffer->size && serial_read_byte(&serial_gps, &byte); count++) {
    detected |= gps_parse_ubx(byte);
    detected |= gps_parse_nmea(byte);
  }
  return detected;
}

void gps_init() {
  if (profile.serial.gps == SERIAL_PORT_INVALID) {
    receiver.is_init = false;
    gps_status.version = VER_INVALID;
    return;
  }

  serial_port_config_t config = {};
  config.port = profile.serial.gps;
  config.baudrate = baudrates[receiver.baud_index].baud;
  config.direction = SERIAL_DIR_TX_RX;
  config.stop_bits = SERIAL_STOP_BITS_1;
  config.invert = false;
  config.half_duplex = false;
  config.half_duplex_pp = false;
  config.dma_mode = SERIAL_DMA_RX;
  serial_init(&serial_gps, config);

  receiver.is_init = true;
  ubx.state = UBX_SYNC1;
  nmea = {};
  receiver.baud_detected = false;
  receiver.dynamic_model = GPS_DYN_MODEL_UNKNOWN;
  receiver.epoch_offset_valid = false;
  receiver.constellation_request = CONSTELLATIONS_UNSENT;
  receiver.nav_rate_hz = GPS_DEFAULT_RATE_HZ;
}

// Bytes sent at a wrong rate reach the receiver as framing errors, and after
// 100 a u-blox disables its RX until power-cycled. Receivers stream NMEA by
// default, so listen at each rate and poll the version only at one that
// delivered a valid frame. The answer switches the receiver to the operating
// rate from the detected one.
static void gps_detect_baud() {
  if (gps_status.version != VER_INVALID) {
    receiver.baud_index = 0;
    const char *pubx = baudrates[receiver.baud_index].pubx;
    serial_write_bytes(&serial_gps, (const uint8_t *)pubx, strlen(pubx));
    receiver.wait_start_ms = time_millis();
    gps_status.state = GPS_CHANGE_BAUD;
    return;
  }

  const bool first_frame = gps_read_detect() && !receiver.baud_detected;
  receiver.baud_detected |= first_frame;

  if (!receiver.baud_detected) {
    if ((time_millis() - receiver.wait_start_ms) > GPS_DETECT_LISTEN_MS) {
      receiver.baud_index = (receiver.baud_index + 1) % (sizeof(baudrates) / sizeof(baudrates[0]));
      gps_init();
      receiver.wait_start_ms = time_millis();
    }
    return;
  }

  if (serial_gps.tx_done && (first_frame || (time_millis() - receiver.wait_start_ms) > 50)) {
    gps_send_message(UBX_MON_VER, NULL, 0);
    receiver.wait_start_ms = time_millis();
  }
}

// Reopens the port once the receiver has switched to the operating rate.
static void gps_change_baud() {
  if ((time_millis() - receiver.wait_start_ms) <= 1500)
    return;
  gps_init();

  if (gps_status.version == VER_M10) {
    // Only the M10 has a power mode; query the RAM layer before setting rates.
    // The mode stays unknown until the receiver answers.
    const ubx_cfg_valget_t cfg_valget = {
        .version = 0,
        .layer = 0,
        .reserved = {0, 0},
        .cfgDataKey = CFG_PM_OPERATEMODE,
    };
    gps_send_message(UBX_CFG_VALGET, (const uint8_t *)&cfg_valget, sizeof(cfg_valget));
    gps_status.power_mode = GPS_POWER_UNKNOWN;
    gps_status.state = GPS_CHECK_PERFORMANCE;
  } else {
    gps_status.state = GPS_CONFIG_CONSTELLATIONS;
  }
  gps_await_reply();
}

static void gps_config_constellations() {
  if (!gps_has_cfg_database()) {
    receiver.nav_rate_hz = GPS_DEFAULT_RATE_HZ;
    gps_status.state = GPS_CONFIG_UPDATE_RATE;
    return;
  }
  if (receiver.constellation_request == CONSTELLATIONS_UNSENT) {
    if (gps_set_constellations(gps_profile_constellations(), true)) {
      receiver.constellation_request = CONSTELLATIONS_SELECTED;
      gps_await_reply();
    }
    return;
  }
  gps_read_ublox();
  // A rejected selection leaves the receiver on its previous constellations.
  if (receiver.reply == REPLY_NAK && receiver.constellation_request == CONSTELLATIONS_SELECTED) {
    if (gps_set_constellations(GPS_FALLBACK_CONSTELLATIONS, false)) {
      receiver.constellation_request = CONSTELLATIONS_FALLBACK;
      gps_await_reply();
    }
    return;
  }
  if (gps_config_settled()) {
    // Only an ACK confirms the selection. Otherwise the receiver may track
    // all four, so run at the rate it sustains for them.
    const uint8_t requested = receiver.constellation_request == CONSTELLATIONS_FALLBACK ? GPS_FALLBACK_CONSTELLATIONS : gps_profile_constellations();
    receiver.nav_rate_hz = gps_nav_rate_for(receiver.reply == REPLY_ACK ? requested : 0x0f);
    receiver.constellation_request = CONSTELLATIONS_UNSENT;
    gps_status.state = GPS_CONFIG_UPDATE_RATE;
  }
}

TickType_t gps_task() {
  if (!receiver.is_init)
    return portMAX_DELAY;

  // Keep ground acquisition settings until arming, even after the first fix.
  // Arming without a fix must still select airborne tracking. On disarm,
  // restore the stationary model and satellite diagnostics without a restart.
  // Only an acknowledgement settles the model; otherwise it is sent again.
  const uint8_t wanted_model = gps_wanted_dynamic_model();
  if (gps_status.state >= GPS_WAITING_FOR_LOCK && gps_status.state <= GPS_RUNNING_NAV_SAT_OFF &&
      gps_status.state != GPS_CONFIG_FLIGHT_MODEL &&
      receiver.dynamic_model != wanted_model && serial_bytes_free(&serial_gps) >= 64) {
    if (gps_request_dynamic_model(wanted_model)) {
      receiver.dynamic_model = wanted_model;
      gps_await_reply();
      gps_status.state = GPS_CONFIG_FLIGHT_MODEL;
    }
  }

  switch (gps_status.state) {
  case GPS_DETECT_BAUD:
    gps_detect_baud();
    break;
  case GPS_CHANGE_BAUD:
    gps_change_baud();
    break;
  case GPS_CHECK_PERFORMANCE:
    gps_read_ublox();
    if (gps_status.power_mode != GPS_POWER_UNKNOWN) {
      if (gps_status.power_mode != GPS_POWER_FULL)
        gps_send_cfg_valset(CFG_PM_OPERATEMODE, GPS_POWER_FULL);
      gps_status.state = GPS_CONFIG_CONSTELLATIONS;
    } else if (gps_config_timed_out()) {
      gps_status.state = GPS_CONFIG_CONSTELLATIONS;
    }
    break;
  case GPS_CONFIG_CONSTELLATIONS:
    gps_config_constellations();
    break;
  case GPS_CONFIG_UPDATE_RATE:
    gps_set_update_rate();
    gps_status.update_rate = 0; // measured from the delivered solutions
    gps_await_reply();
    gps_status.state = GPS_CONFIG_NAV_MODEL;
    break;
  case GPS_CONFIG_NAV_MODEL:
    if (!gps_config_settled()) {
      gps_read_ublox();
      break;
    }
    gps_request_dynamic_model(wanted_model);
    gps_await_reply();
    gps_status.state = GPS_CONFIG_SBAS;
    break;
  case GPS_CONFIG_SBAS: {
    if (!gps_config_settled()) {
      gps_read_ublox();
      break;
    }
    const ubx_cfg_sbas_t cfg_sbas = {
        .mode = 0b10,
        .usage = 0b011,
        .maxSBAS = 3,
        .scanmode2 = 0,
        .scanmode1 = 0,
    };
    gps_send_message(UBX_CFG_SBAS, (const uint8_t *)&cfg_sbas, sizeof(cfg_sbas));
    gps_await_reply();
    gps_status.state = GPS_CONFIG_MESSAGES;
    break;
  }
  case GPS_CONFIG_MESSAGES:
    if (!gps_config_settled()) {
      gps_read_ublox();
      break;
    }
    // Ensure the configured UART outputs the navigation messages used by the firmware.
    gps_set_message_rate(UBX_NAV_PVT, 1, CFG_MSGOUT_UBX_NAV_PVT_UART1);
    gps_set_nav_sat_messages(true);
    gps_set_interference_messages();
    gps_status.state = GPS_WAITING_FOR_LOCK;
    break;
  case GPS_WAITING_FOR_LOCK:
    gps_read_ublox();
    if (state.gps_health.lock)
      gps_status.state = GPS_RUNNING;
    break;
  case GPS_CONFIG_FLIGHT_MODEL:
    gps_read_ublox();
    // The model goes alone, so the acknowledgement is its own. Satellite
    // diagnostics follow it: on the ground only.
    if (!gps_config_settled())
      break;
    if (receiver.reply == REPLY_ACK)
      gps_set_nav_sat_messages(receiver.dynamic_model == GPS_DYN_MODEL_STATIONARY);
    else
      receiver.dynamic_model = GPS_DYN_MODEL_UNKNOWN;
    gps_status.state = state.gps_health.lock ? GPS_RUNNING : GPS_WAITING_FOR_LOCK;
    break;
  case GPS_RUNNING:
    gps_read_ublox();
    if (!state.gps_health.lock) {
      gps_status.state = GPS_WAITING_FOR_LOCK;
    } else if (flags.arm_state) {
      gps_set_nav_sat_messages(false);
      gps_await_reply();
      gps_status.state = GPS_CONFIG_DISABLE_NAV_SAT;
    }
    break;
  case GPS_CONFIG_DISABLE_NAV_SAT:
    gps_read_ublox();
    if (!state.gps_health.lock)
      gps_status.state = GPS_WAITING_FOR_LOCK;
    else if (gps_config_settled())
      gps_status.state = GPS_RUNNING_NAV_SAT_OFF;
    break;
  case GPS_RUNNING_NAV_SAT_OFF:
    gps_read_ublox();
    if (!state.gps_health.lock)
      gps_status.state = GPS_WAITING_FOR_LOCK;
    break;
  default:
    break;
  }

  // NAV-SAT is optional diagnostics; only fresh NAV-PVT solutions keep the
  // shared fix valid. Retain the last measurements, but make the OSD blink
  // and consumers reject the fix if the receiver stops delivering solutions.
  if (time_millis() - state.gps_last_update_ms > GPS_SOLUTION_STALE_MS)
    state.gps_health.lock = false;
  if (time_millis() - receiver.jamming_update_ms > GPS_INTERFERENCE_STALE_MS)
    state.gps_health.jamming = GPS_JAMMING_UNKNOWN;
  if (time_millis() - receiver.spoofing_update_ms > GPS_INTERFERENCE_STALE_MS)
    state.gps_health.spoofing = GPS_SPOOFING_UNKNOWN;

  // Steady state is fed by serial RX data; the periodic backstop covers
  // config-state retries and a missed notification. The RX ring at 115200
  // baud overflows in ~44 ms, so 20 ms leaves ample margin.
  if (gps_status.state == GPS_RUNNING || gps_status.state == GPS_RUNNING_NAV_SAT_OFF)
    return pdMS_TO_TICKS(20);
  return pdMS_TO_TICKS(50);
}

// CBOR encoding functions
#define MEMBER CBOR_ENCODE_MEMBER
#define START_STRUCT CBOR_START_STRUCT_ENCODER
#define END_STRUCT CBOR_END_STRUCT_ENCODER
GPS_CONSTELLATION_MEMBERS
#undef MEMBER
#undef START_STRUCT
#undef END_STRUCT

#define MEMBER CBOR_ENCODE_MEMBER
#define START_STRUCT CBOR_START_STRUCT_ENCODER
#define END_STRUCT CBOR_END_STRUCT_ENCODER
GPS_STATUS_MEMBERS
#undef MEMBER
#undef START_STRUCT
#undef END_STRUCT

#else
void gps_init(void) {}
TickType_t gps_task(void) { return portMAX_DELAY; }
#endif

COLD_CODE cbor_result_t cbor_encode_gps_health_t(cbor_value_t *enc, const gps_health_t *health) {
  cbor_result_t res = CBOR_OK;
  const bool lock = health->lock;
  const uint8_t jamming = health->jamming;
  const uint8_t spoofing = health->spoofing;

  CBOR_CHECK_ERROR(res = cbor_encode_map(enc, 3));
  CBOR_CHECK_ERROR(res = cbor_encode_str(enc, "lock"));
  CBOR_CHECK_ERROR(res = cbor_encode_bool(enc, &lock));
  CBOR_CHECK_ERROR(res = cbor_encode_str(enc, "jamming"));
  CBOR_CHECK_ERROR(res = cbor_encode_uint8_t(enc, &jamming));
  CBOR_CHECK_ERROR(res = cbor_encode_str(enc, "spoofing"));
  CBOR_CHECK_ERROR(res = cbor_encode_uint8_t(enc, &spoofing));

  return res;
}
