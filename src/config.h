// config.h ////////////////////////////////////////////////////////////////////

#pragma once

#include <Arduino.h>

// Time units //////////////////////////////////////////////////////////////////

constexpr int32_t SECOND{1};
constexpr int32_t MINUTE{60 * SECOND};
constexpr int32_t HOUR{60 * MINUTE};
constexpr int32_t DAY{24 * HOUR};

// Room configuration //////////////////////////////////////////////////////////

enum Room : uint8_t { BEDROOM, LIVINGROOM, DEMO };

struct RoomConfig {
  const char* mdnsHostname;
  bool        autoOpen;
  bool        middaySunProtect;  // close window 3 midday (see MIDDAY_*_AZIMUTH)
  const char* bedOccupancyUrl;   // open once the bed's been empty (see BED_*), or nullptr
};

constexpr RoomConfig ROOM_CONFIGS[] = {
  {"bedroomblinds",    false, true,  "http://bedoccupancy.local/state"},  // BEDROOM
  {"livingroomblinds", true,  false, nullptr},                            // LIVINGROOM
  {"demoblinds",       true,  true,  nullptr},                            // DEMO
};

// Room is selected per build environment in platformio.ini (-DBLINDS_ROOM=...),
// e.g. `pio run -e living_room_controller`. Actuator builds don't need one.
#ifdef BLINDS_ROOM
constexpr Room ACTIVE_ROOM {BLINDS_ROOM};

constexpr bool        AUTO_OPEN     {ROOM_CONFIGS[ACTIVE_ROOM].autoOpen};
constexpr bool        MIDDAY_SUN_PROTECT {ROOM_CONFIGS[ACTIVE_ROOM].middaySunProtect};
constexpr const char* MDNS_HOSTNAME {ROOM_CONFIGS[ACTIVE_ROOM].mdnsHostname};
constexpr const char* BED_OCCUPANCY_URL {ROOM_CONFIGS[ACTIVE_ROOM].bedOccupancyUrl};
constexpr bool        BED_OCCUPANCY_OPEN {BED_OCCUPANCY_URL != nullptr};
#endif

// LED logical state — active-low: ON = LOW, OFF = HIGH
enum LedState : uint8_t {
  LED_ON  = LOW,
  LED_OFF = HIGH,
};

// Longest command accepted from the browser console
constexpr size_t CONSOLE_CMD_MAX_LEN {64};

// HTTP server port
constexpr uint16_t SERVER_PORT {80};

// Onboard LED pin (GPIO 8 on Adafruit Qt Py ESP32-C3)
constexpr uint8_t LED_PIN {8};

// Serial baud rate
constexpr uint32_t SERIAL_BAUD_RATE {115200};

// Retry delay (ms) for WiFi, geo, and time-sync failures
constexpr uint32_t RETRY_DELAY_MS {5000};

// Interval (ms) between status log messages in the main loop
constexpr uint32_t STATUS_INTERVAL_MS {10000};

// RS485 traffic debug log: cached messages are flushed to the console as one
// block on this interval (independent of STATUS_INTERVAL_MS), only when
// non-empty. Buffer size bounds how much traffic can be cached between
// flushes; excess is dropped rather than overflowing.
constexpr uint32_t TRAFFIC_LOG_INTERVAL_MS {1000};
constexpr size_t   TRAFFIC_LOG_BUF_SIZE    {2048};

// Local hour (24-hour clock) of the daily clock re-sync and sun-schedule
// calculation. Runs once per day at or after this hour.
constexpr int DAILY_REFRESH_HOUR {2};

// Local timezone as a POSIX TZ string. The ESP32 applies the DST rules in it
// on its own -- no network needed -- so local time stays correct across DST
// changes even if NTP is unreachable. US Pacific: standard time UTC-8, DST
// UTC-7 from the 2nd Sunday of March to the 1st Sunday of November.
// Only needs changing if the timezone or the DST law itself changes.
constexpr const char* TIMEZONE_POSIX {"PST8PDT,M3.2.0,M11.1.0"};

// NTP servers used to correct clock drift
constexpr const char* NTP_SERVER_1 {"pool.ntp.org"};
constexpr const char* NTP_SERVER_2 {"time.nist.gov"};

// How long (ms) to wait for an NTP response before giving up on a sync
constexpr uint32_t NTP_SYNC_TIMEOUT_MS {10000};

// Decimal places used when displaying GPS coordinates
constexpr int GEO_COORD_DECIMALS {4};

// How often (ms) to check WiFi connectivity and re-join if disconnected
constexpr uint32_t WIFI_CHECK_INTERVAL_MS {60000};

// Over-the-air updates (ArduinoOTA; upload with `pio run -e <room>_controller
// -t upload`, password OTA_PASSWORD from credentials.h). A newly uploaded
// firmware must run this long with OTA listening before it's marked good;
// if it crashes or reboots sooner, the bootloader rolls back to the previous
// firmware, so a bad upload can't lock out further OTA updates.
constexpr uint32_t OTA_CONFIRM_MS {60000};

// RS485 ///////////////////////////////////////////////////////////////////////

const uint8_t NUM_ACTUATORS  {3};
const uint8_t RX_TIMEOUT  {200};  // ms

#ifndef ACTUATOR_ADDRESS
  constexpr uint32_t ACTUATOR_ADDRESS  {1};
#endif

constexpr uint32_t RS485_DE_RE  {1};
constexpr uint32_t RS485_RX     {2};
constexpr uint32_t RS485_TX     {0};

constexpr uint8_t CMD_QUERY       {0x01};
constexpr uint8_t CMD_OPEN        {0x02};
constexpr uint8_t CMD_CLOSE       {0x03};
constexpr uint8_t CMD_SET_CONFIG  {0x04};
constexpr uint8_t CMD_CLOSE_HALF  {0x05};
constexpr uint8_t RSP_STATE       {0x80};
constexpr uint8_t RSP_COMPLETE    {0x81};
constexpr uint8_t RSP_CONFIG_ACK  {0x82};
constexpr uint8_t RSP_COMMAND_ACK {0x83};
constexpr uint8_t START_BYTE      {0xAA};
constexpr uint8_t END_BYTE        {0x55};

// Retry attempts for a query/config/command send that goes unacknowledged
constexpr uint8_t COMMAND_RETRY_COUNT      {3};
// Delay (ms) between in-operation retries -- short, this is bus recovery,
// not "wait for a slow-booting actuator" like the boot-time retry delay is
constexpr uint32_t COMMAND_RETRY_DELAY_MS  {100};
// How long (ms) to wait before re-attempting a scheduled action that failed
constexpr uint32_t SCHEDULE_RETRY_INTERVAL_MS {60000};

// Configuration packet structure - now with separate open/close speeds
struct ConfigPacket {
    float motion_length;      // motor turns
    float motor_speed_open;   // RPM when opening
    float motor_speed_close;  // RPM when closing
};

// Blinds Behavior /////////////////////////////////////////////////////////////
constexpr float MOTION_LENGTH      {12.6F * 30.0F}; // motor turns
constexpr float MOTOR_SPEED_OPEN   {450.0F};  // Spool RPM
constexpr float MOTOR_SPEED_CLOSE  {600.0F}; // Spool RPM
constexpr float MOTION_TIMEOUT     {60.0F * MOTION_LENGTH / MOTOR_SPEED_OPEN * 1.5F}; // sec (conservative, based on slower open speed)

// Blinds Hardware /////////////////////////////////////////////////////////////
constexpr uint8_t PIN_PHASE_A     {5U};
constexpr uint8_t PIN_PHASE_B     {6U};
constexpr uint8_t PIN_PHASE_C     {7U};
constexpr uint8_t PIN_ENABLE      {10U};
constexpr uint8_t PIN_LIMIT       {4U};
constexpr uint8_t NUM_POLE_PAIRS  {11U};

// Actuator hardware watchdog timeout (sec). Generous margin over the tick
// period -- only needs to catch a stall between motorMove() ticks, not
// bound the whole (up to ~76s) motion, which is fed every tick.
constexpr uint8_t WATCHDOG_TIMEOUT_SEC {15U};

// Scheduling //////////////////////////////////////////////////////////////////

// Timing offsets for sunrise/sunset actions
constexpr int32_t SUNRISE_ACTION_OFFSET{30 * MINUTE};  // 30 minutes after sunrise
constexpr int32_t SUNSET_ACTION_OFFSET{30 * MINUTE};   // 30 minutes before sunset

// Earliest time of day the sunrise action may run — never open blinds before this,
// even if sunrise + offset is earlier (matters in summer at high latitudes).
constexpr int32_t MIN_SUNRISE_ACTION_TIME{7 * HOUR};   // 7:00 AM

// Console `cancel_next_open` cancels scheduled opens from when it's typed until
// this time of day: today's if typed before it, tomorrow's if typed after.
constexpr int32_t CANCEL_OPEN_UNTIL{12 * HOUR};        // noon

// Midday sun-protection window (rooms with middaySunProtect -- the bedroom,
// plus the demo board for testing): window 3 stays closed while the sun is in
// the part of the sky that shines on the desk, even when 1 & 2 are opened
// (manually or automatically) -- it gets excluded rather than opened and
// immediately auto-closed again.
//
// Defined by sun azimuth (degrees clockwise from true north: 90 = east,
// 180 = south). Each morning the controller calculates when the sun
// will pass these azimuths today: window 3 closes when the sun reaches
// MIDDAY_CLOSE_AZIMUTH and reopens when it reaches MIDDAY_OPEN_AZIMUTH.
constexpr double MIDDAY_CLOSE_AZIMUTH {150.0};  // degrees
constexpr double MIDDAY_OPEN_AZIMUTH  {175.0};  // degrees

// Bed-occupancy open (rooms with bedOccupancyUrl -- the bedroom). Opens the
// blinds at most once per day, the first time all of these hold:
//   - more than SUNRISE_ACTION_OFFSET after sunrise
//   - before the sunset close time
//   - at least BED_OPEN_DELAY after the bed's last 5+ minute occupancy
//     ended, and nobody in bed now
//   - the blinds haven't been opened yet today (by anything)
// The open is then enforced for SCHEDULE_ACTION_WINDOW, like other actions.
// During the midday sun-protection window open() leaves window 3 closed.
// The sensor (github.com/TravisLlado/bed-occupancy) is only asked, every
// BED_POLL_INTERVAL_MS, while the onboard time checks pass. An unreachable
// sensor or stale reading means "don't open".
constexpr int32_t  BED_OPEN_DELAY        {1 * HOUR};
constexpr uint32_t BED_POLL_INTERVAL_MS  {10000};
constexpr uint32_t BED_HTTP_TIMEOUT_MS   {1500};
// Reject a reading whose measurement time is further than this from our own
// clock -- the sensor publishes every second, so an old one means it stalled.
constexpr int32_t  BED_MAX_READING_AGE   {30 * SECOND};

// Each scheduled action (bed open, sunrise open, sunset close, midday
// close/open) is enforced -- re-sent until every window confirms -- for
// this long after its start time. A button press or console command during
// the window ends the enforcement.
constexpr int32_t SCHEDULE_ACTION_WINDOW{5 * MINUTE};

// Program /////////////////////////////////////////////////////////////////////

constexpr uint32_t TICK_PERIOD {10U}; // ms

// Button //////////////////////////////////////////////////////////////////////

constexpr uint32_t PIN_BTN {9U};
constexpr uint32_t BUTTON_DEBOUNCE_MS    {100U};  // lower limit for short press
constexpr uint32_t BUTTON_SHORT_PRESS_MS {500U};  // upper limit for short press
constexpr uint32_t BUTTON_LONG_PRESS_MS  {1000U}; // single limit for long press

// End of file /////////////////////////////////////////////////////////////////
