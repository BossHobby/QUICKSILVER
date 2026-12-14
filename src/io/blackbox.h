#pragma once

#include "core/profile.h"
#include "util/util.h"

// BLACKBOX version changelog (log format compatibility):
// 0.2.0: delta-encode I/P frames, scale 100 (was 1000), store the profile with each log
//        and widen the file blackbox_rate to uint32.
//        add GPS coordinate, home and altitude fields; grow debug to 16 entries.
//        replace the four-motor field with per-output values.
//        cpu_load is a percentage 0-100 (was microseconds).
//        add state field with flags, aux switches, failsafe phase, RTH, wing and navigation target states;
//        multirotor RTH states include mission takeoff and landing. Navigation debug 9 carries
//        the land detector checks while landing.
//        the RTH state, named nav_state with its hover home phase named hold, orders aborted
//        after inactive; every phase from climb on owns the controls.
//        add the brake nav_state before a guided hold.
//        add the pilot position hold nav_state after land.
//        add the UTC start datetime to each directory entry.
//        add the attitude field (roll, pitch, yaw in 0.1 degrees) after setpoint, shifting the
//        later field bits; add the GPS velocity (north, east, down) and GPS fix (status,
//        satellites, accuracies, RF noise, AGC and CW interference, navigation GPS trust) fields
//        after state; the GPS fix status carries the navigation GPS glitch.
//        Frames may exceed 255 bytes.
//        the output field carries 16 values (was 8).
//        the altitude field records the fused estimate (was the filtered barometer) and
//        navigation debug 2 the barometer height; accel_filter keeps its magnitude.
//        the GPS fix field ends with the estimated position error, which navigation accepts the fix by.
//        add the RX link field (link quality, RSSI dBm and SNR dB, CRSF antennas, RF mode, TX power
//        and downlink) after GPS fix.
//        the GPS coordinate field is the position field: the navigation position estimate
//        (was the raw GPS fix).
//        add the battery (unfiltered voltage and current, consumed charge) and velocity (north, east, up
//        estimate) fields after RX link.
//        P-frame output and debug arrays end at the last changed value; missing values are unchanged.
//        the GPS fix status carries whether RTH can use the fix.
// 0.1.0: initial versioned blackbox format.
#define BLACKBOX_VERSION MAKE_SEMVER(0, 2, 0)

#define BLACKBOX_SCALE 100
#define BLACKBOX_DEBUG_SIZE 16

typedef enum {
  BBOX_FIELD_LOOP,
  BBOX_FIELD_TIME,
  BBOX_FIELD_PID_P_TERM,
  BBOX_FIELD_PID_I_TERM,
  BBOX_FIELD_PID_D_TERM,
  BBOX_FIELD_RX,
  BBOX_FIELD_SETPOINT,
  BBOX_FIELD_ATTITUDE,
  BBOX_FIELD_ACCEL_RAW,
  BBOX_FIELD_ACCEL_FILTER,
  BBOX_FIELD_GYRO_RAW,
  BBOX_FIELD_GYRO_FILTER,
  BBOX_FIELD_OUTPUT,
  BBOX_FIELD_CPU_LOAD,
  BBOX_FIELD_POSITION,
  BBOX_FIELD_GPS_HOME,
  BBOX_FIELD_ALTITUDE,
  BBOX_FIELD_DEBUG,
  BBOX_FIELD_STATE,
  BBOX_FIELD_GPS_VEL,
  BBOX_FIELD_GPS_FIX,
  BBOX_FIELD_RX_LINK,
  BBOX_FIELD_BATTERY,
  BBOX_FIELD_VELOCITY,

  BBOX_FIELD_MAX,
} blackbox_field_t;

typedef enum {
  BBOX_DEBUG_DYN_NOTCH = 0x1 << 0,
  BBOX_DEBUG_ROVER = 0x1 << 1,
  BBOX_DEBUG_NAVIGATION = 0x1 << 2,
  BBOX_DEBUG_WING = 0x1 << 3,
} blackbox_debug_flag_t;

// State word. Bits 0-7 are common; bits from 8 belong to the recording
// vehicle, whose modes derive from these states and the aux bits.
typedef enum {
  BBOX_STATE_IN_AIR = 0x1 << 0,
  BBOX_STATE_ON_GROUND = 0x1 << 1,
  BBOX_STATE_FAILSAFE = 0x1 << 2,
  BBOX_STATE_RX_LOST = 0x1 << 3,
  BBOX_STATE_LOWBATT = 0x1 << 4,
  // failsafe_phase_t, 3 bits at BBOX_STATE_FAILSAFE_PHASE_SHIFT

#if defined(VEHICLE_WING)
  BBOX_STATE_WING_NAV_FAILSAFE = 0x1 << 8,
  // wing_nav_state_t, wing_launch_state_t and wing_autotrim_state_t at their shifts
#elif defined(VEHICLE_MULTI)
  BBOX_STATE_RTH_ACTIVE = 0x1 << 8,
  BBOX_STATE_RTH_FAILSAFE = 0x1 << 9,
  BBOX_STATE_FAILSAFE_HOLD = 0x1 << 10,
  // nav_state_t at BBOX_STATE_NAV_SHIFT
#endif
  // Multirotors and wings: nav_target_t and the waypoint index at their shifts.
} blackbox_state_flag_t;

static constexpr uint32_t BBOX_STATE_FAILSAFE_PHASE_SHIFT = 5;

// GPS fix status word, the first gps_fix value.
typedef enum {
  BBOX_GPS_LOCK = 0x1 << 0,       // state.gps_health.lock
  BBOX_GPS_VALID = 0x1 << 1,      // flags.gps_valid: navigation accepts the fix
  BBOX_GPS_HOME_VALID = 0x1 << 2, // flags.home_valid
  BBOX_GPS_GLITCH = 0x1 << 3,     // flags.gps_glitch
  // Bits 4-7 are the jamming and spoofing states below.
  BBOX_GPS_USABLE = 0x1 << 8,     // flags.gps_usable: good enough to fly home by
} blackbox_gps_flag_t;
static constexpr uint32_t BBOX_GPS_JAMMING_SHIFT = 4;  // gps_jamming_t, 2 bits
static constexpr uint32_t BBOX_GPS_SPOOFING_SHIFT = 6; // gps_spoofing_t, 2 bits
#if defined(VEHICLE_WING)
static constexpr uint32_t BBOX_STATE_WING_NAV_SHIFT = 9;       // 4 bits
static constexpr uint32_t BBOX_STATE_WING_LAUNCH_SHIFT = 13;   // 4 bits
static constexpr uint32_t BBOX_STATE_WING_AUTOTRIM_SHIFT = 17; // 3 bits
#elif defined(VEHICLE_MULTI)
static constexpr uint32_t BBOX_STATE_NAV_SHIFT = 11; // 4 bits
#endif
#ifndef VEHICLE_ROVER
static constexpr uint32_t BBOX_STATE_NAV_TARGET_SHIFT = 20;    // 2 bits, nav_target_t
static constexpr uint32_t BBOX_STATE_MISSION_INDEX_SHIFT = 22; // 5 bits, active waypoint from 0
#endif

typedef struct {
  int16_t axis[MOTOR_PIN_MAX];
} compact_output_t;

// Logged as int16 members so P-frames carry wrapping int16 deltas like the vectors.
typedef struct {
  int16_t status;     // blackbox_gps_flag_t with the jamming and spoofing states
  int16_t satellites; // used in the solution
  int16_t h_acc;      // horizontal accuracy, cm (saturated)
  int16_t s_acc;      // speed accuracy, cm/s (saturated)
  // Receiver RF monitor (MON-RF), which shows interference where the receiver
  // reports no jamming state, as the M10 does without SEC-SIG.
  int16_t rf_noise; // noise level per millisecond
  int16_t rf_agc;   // AGC monitor, 0-8191 of full gain
  int16_t rf_cw;    // continuous-wave interference, 0 (none) to 255 (strong)
  int16_t trust;    // state.gps_trust, percent
  int16_t error;    // state.gps_position_error, cm (saturated)
} blackbox_gps_fix_t;

// Logged as int16 members like blackbox_gps_fix_t.
typedef struct {
  int16_t lq;   // state.rx_rssi, percent; link quality only with lqi_source DIRECT
  int16_t rssi; // state.rx_rssi_dbm, dBm
  int16_t snr;  // state.rx_snr, dB
  // CRSF link statistics; zero for other protocols, tx_power -1.
  int16_t rssi_1;        // uplink antenna 1, dBm; 0 when absent
  int16_t rssi_2;        // uplink antenna 2, dBm; 0 when absent
  int16_t antenna;       // active uplink antenna, 0 or 1
  int16_t rf_mode;       // crsf_stats.rf_mode
  int16_t tx_power;      // ground transmitter power, mW; -1 when unknown
  int16_t downlink_rssi; // dBm
  int16_t downlink_lq;   // percent
  int16_t downlink_snr;  // dB
} blackbox_rx_link_t;

// Logged as int16 members like blackbox_gps_fix_t.
typedef struct {
  int16_t voltage; // state.vbat, unfiltered, 0.01 V
  int16_t current; // state.ibat, unfiltered, 0.01 A (saturated)
  int16_t drawn;   // state.ibat_drawn, mAh (saturated)
} blackbox_battery_t;

typedef struct {
  uint32_t loop;
  uint32_t time;

  compact_vec3_t pid_p_term;
  compact_vec3_t pid_i_term;
  compact_vec3_t pid_d_term;

  compact_vec4_t rx;
  compact_vec4_t setpoint;

  compact_vec3_t attitude; // state.attitude roll, pitch (positive nose-down), yaw; 0.1 degrees

  compact_vec3_t accel_raw;
  compact_vec3_t accel_filter;

  compact_vec3_t gyro_raw;
  compact_vec3_t gyro_filter;

  compact_output_t output;

  uint16_t cpu_load; // system load percentage 0-100 (since blackbox 0.2.0)

  int32_t position[2]; // state.position latitude, longitude; degrees * 1e7
  int32_t gps_home[2];  // same order and units; captured home used by navigation
  int16_t altitude;     // state.altitude, decimeters above launch; saturated

  int16_t debug[BLACKBOX_DEBUG_SIZE];

  // State field; both stay below 2^31, so P-frame deltas fit int32.
  uint32_t state; // blackbox_state_flag_t bits and packed states
  uint32_t aux;   // state.aux_active, bit per aux_function_t of the recording vehicle

  compact_vec3_t gps_vel; // GPS north, east, down velocity; m/s scaled like other vec3 fields
  blackbox_gps_fix_t gps_fix;
  blackbox_rx_link_t rx_link;
  blackbox_battery_t battery;
  compact_vec3_t velocity; // state.velocity north, east, up; m/s scaled like other vec3 fields
} blackbox_t;

// Frame types for I-frame/P-frame encoding
typedef enum {
  BLACKBOX_FRAME_I = 0,  // Intra frame - complete data
  BLACKBOX_FRAME_P = 1,  // Predicted frame - delta from previous
} blackbox_frame_type_t;

// Special flag to indicate frame type is stored in upper bit of field flags
#define BLACKBOX_FRAME_TYPE_BIT (1UL << 31)

// Blackbox fields (should align with above structure)

cbor_result_t cbor_encode_blackbox_frame(cbor_value_t *enc, const blackbox_t *current, const blackbox_t *previous, blackbox_frame_type_t frame_type, const uint32_t field_flags);

void blackbox_init();
// One storage pass under its mutex; wait becomes the next service deadline.
void blackbox_update(TickType_t &wait);
void blackbox_thread(void *);
void blackbox_reset();
void blackbox_set_debug(blackbox_debug_flag_t flag, uint8_t index, int16_t data);

// Flight captures after control; the Blackbox task encodes and services storage.
void blackbox_capture();
