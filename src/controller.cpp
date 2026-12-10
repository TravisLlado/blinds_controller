/*
 * ESP32-C3 RS485 Controller - Window Blind Controller with Scheduling
 */

#include <Arduino.h>
#include <HardwareSerial.h>
#include <WiFi.h>
#include <ESPmDNS.h>
#include <ArduinoOTA.h>
#include <esp_ota_ops.h>
#include <ESPAsyncWebServer.h>
#include <WebConsole.h>
#include <Preferences.h>
#include <time.h>
#include "config.h"
#include "credentials.h"
#include "button.h"
#include "WebInfo.h"
#include "Solar.h"

// Function prototypes
void buttonAction();
void buttonLongPressAction();
void openBlinds();
void closeBlinds();
void toggleBlinds();
void toggleWindow3();
bool operateActuators(const uint8_t* actuatorIndices, uint8_t count, bool openBlinds);
bool commandActuatorReliable(uint8_t actuator, uint8_t cmd, bool& outOpen);
void queryActuators();
void queryActuatorsWithRetries(unsigned long delayMs, uint8_t maxRetries);
bool sendConfig(uint8_t actuator, const ConfigPacket& config);
bool sendConfigRetried(uint8_t actuator, const ConfigPacket& config);
bool waitForResponse(uint8_t actuator, uint8_t expectedCmd, uint8_t &data, uint32_t timeoutMs = RX_TIMEOUT);
void sendCommand(uint8_t actuator, uint8_t cmd);
bool sendCommandConfirmed(uint8_t actuator, uint8_t cmd);
void printTimes();
void formatTimeOfDay(uint32_t timeOfDay, char* buffer);
void checkTimeActions();
void fetchGeoBlocking();
void calculateSunSchedule();
void printMiddayTimes();
void pollBedSensor();
String bedStatusLine();
void onConsoleLine(const char* line, size_t len);
void runPendingCommand();
void handleCommand(String cmd);
const char* rs485CmdName(uint8_t cmd);
void logRs485Traffic(const char* direction, uint8_t actuator, uint8_t cmd, int data);
void logRs485ConfigTx(uint8_t actuator, const ConfigPacket& config);
void flushRs485TrafficLog();

// HTTP server on configured port (URL: http://<MDNS_HOSTNAME>.local/)
AsyncWebServer server(SERVER_PORT);

// RS485 Communication
HardwareSerial rs485(0);

// Browser console at http://<MDNS_HOSTNAME>.local/
WebConsole webConsole;

// The console's line handler runs on the AsyncTCP task. It only copies the
// line here; loop() runs it, so every RS485 exchange happens on the loop task
// and two can never interleave on the bus.
static portMUX_TYPE s_cmdMux = portMUX_INITIALIZER_UNLOCKED;
static char         s_pendingCmd[CONSOLE_CMD_MAX_LEN + 1];
static bool         s_hasPendingCmd{false};

bool actuatorStates[NUM_ACTUATORS] = {false};  // false=closed, true=open
bool actuatorStateValid[NUM_ACTUATORS] = {false};  // Track if we have valid state data

// Reusable actuator-index lists for the different operations below.
static const uint8_t kAllActuators[NUM_ACTUATORS]       = {0, 1, 2};
static const uint8_t kSkipWindow3[NUM_ACTUATORS - 1] = {0, 1};
static const uint8_t kWindow3Only[1]              = {2};

// Button instance (short press = toggleBlinds(); long press = toggleWindow3())
Button button(PIN_BTN, BUTTON_DEBOUNCE_MS, BUTTON_SHORT_PRESS_MS, BUTTON_LONG_PRESS_MS,
              Button::ACTIVE_LOW, buttonAction, buttonLongPressAction);

// Global variables for storing the time data
int32_t g_currentTime{0};  // Current time in seconds since midnight
int32_t g_sunrise{0};      // Sunrise in seconds since midnight
int32_t g_sunset{0};       // Sunset in seconds since midnight

uint32_t lastPrintTime{0};

// RS485 traffic debug log -- see logRs485Traffic()/flushRs485TrafficLog()
char     g_trafficLogBuf[TRAFFIC_LOG_BUF_SIZE];
size_t   g_trafficLogLen{0};
uint32_t g_lastTrafficFlush{0};

// Single config for all actuators (from config.h; never changes at runtime)
static const ConfigPacket kActuatorConfig = {
  MOTION_LENGTH,
  MOTOR_SPEED_OPEN,
  MOTOR_SPEED_CLOSE
};

// Site location, looked up from the public IP at power-on
float geoLat{NAN};
float geoLon{NAN};

// Midday sun-protection window, in local seconds since midnight.
// Calculated each morning from when the sun passes MIDDAY_CLOSE_AZIMUTH and
// MIDDAY_OPEN_AZIMUTH (rooms with MIDDAY_SUN_PROTECT only).
int32_t g_middayClose{0};
int32_t g_middayOpen {0};
bool    g_middayValid{false};

// Bed-occupancy open (rooms with BED_OCCUPANCY_OPEN) -- see config.h.
// g_bedOpenAt is the local time of day today's bed open fired (-1 = not
// yet); it's then enforced for SCHEDULE_ACTION_WINDOW like the other
// scheduled actions. g_openedToday is set by any openBlinds() -- scheduled,
// button or console. Both reset by the daily refresh.
int32_t  g_bedOpenAt   {-1};
bool     g_openedToday {false};
uint32_t lastBedPollMs {0};

// Local time of day of the last manual control (button or console), -1 =
// none today. A scheduled action stops being enforced once someone manually
// controls the blinds during its window. Reset by the daily refresh.
int32_t  g_manualAt    {-1};

// Console overrides of the scheduler, saved in flash (NVS) so a power cut
// doesn't quietly undo them.
//   g_autoDisabled   -- `disable`: no scheduled motion at all until `enable`.
//   g_cancelOpenDate -- `cancel_next_open`: scheduled opens are skipped until
//                       CANCEL_OPEN_UNTIL on this local date (YYYYMMDD);
//                       0 = none.
Preferences prefs;
static const char* kPrefsNamespace   {"schedule"};
static const char* kPrefAutoDisabled {"disabled"};
static const char* kPrefCancelDate   {"cancelDate"};
bool    g_autoDisabled  {false};
int32_t g_cancelOpenDate{0};

// Last good bed-sensor reading, the result of the most recent poll, and how
// many polls have failed since the last good one. The open decision only
// uses a reading from the poll that just succeeded; these are kept around
// for the status output.
WebInfo::BedState g_bed{};
bool     g_bedHaveReading  {false};
int      g_bedLastResult   {0};  // 0 = not polled yet
uint32_t g_bedFailsSinceOk {0};

unsigned long lastWifiCheckMs     {0};
int           lastDailyRefreshDay {-1};

// OTA rollback: tell the Arduino core not to mark a new firmware good at
// boot; loop() does it after OTA_CONFIRM_MS (see config.h).
extern "C" bool verifyRollbackLater() { return true; }
bool g_otaConfirmed {false};

// Sunrise action time, clamped to MIN_SUNRISE_ACTION_TIME (never before 7 AM).
static inline int32_t sunriseActionTimeClamped() {
  const int32_t t{g_sunrise + SUNRISE_ACTION_OFFSET};
  return (t < MIN_SUNRISE_ACTION_TIME) ? MIN_SUNRISE_ACTION_TIME : t;
}

// True during the midday sun-protection window -- window 3 should
// be left closed when opening blinds here (long press can still force it).
static inline bool middayCloseActive() {
  return MIDDAY_SUN_PROTECT && g_middayValid &&
         g_currentTime >= g_middayClose && g_currentTime < g_middayOpen;
}

// Seconds between the last good bed reading's measurement and our clock.
static inline int64_t bedReadingAge() {
  return static_cast<int64_t>(time(nullptr)) - g_bed.time;
}

// True if the last good bed reading was taken within BED_MAX_READING_AGE of
// our own clock (either direction, to tolerate clock skew).
static bool bedReadingFresh() {
  if (!g_bedHaveReading) return false;
  const int64_t age{bedReadingAge()};
  return age <= BED_MAX_READING_AGE && age >= -BED_MAX_READING_AGE;
}

// Local calendar date `daysAhead` days from now, as YYYYMMDD.
static int32_t localDateKey(int daysAhead = 0) {
  const time_t now{time(nullptr)};
  struct tm lt;
  localtime_r(&now, &lt);
  lt.tm_mday += daysAhead;
  lt.tm_hour  = 12;  // midday, so a DST change can't shift the date
  lt.tm_isdst = -1;
  mktime(&lt);       // normalize month/year rollover
  return (lt.tm_year + 1900) * 10000 + (lt.tm_mon + 1) * 100 + lt.tm_mday;
}

static String formatDateKey(int32_t key) {
  char buf[12];
  snprintf(buf, sizeof(buf), "%04ld-%02ld-%02ld", (long)(key / 10000),
           (long)(key / 100 % 100), (long)(key % 100));
  return String(buf);
}

// True while a `cancel_next_open` is in force: before CANCEL_OPEN_UNTIL on
// its date (it's never set more than a day ahead).
static bool openCanceled() {
  if (g_cancelOpenDate == 0) return false;
  const int32_t today{localDateKey(0)};
  return today < g_cancelOpenDate ||
         (today == g_cancelOpenDate && g_currentTime < CANCEL_OPEN_UNTIL);
}

// True while rule 1 could still fire today, so the bed sensor is being
// polled: rule 1 hasn't fired today, the blinds haven't been opened today,
// more than SUNRISE_ACTION_OFFSET after sunrise, and before the sunset close.
// Outside this, polling is paused. Also paused while automation is disabled
// or today's open is canceled.
static bool bedPollingActive() {
  return BED_OCCUPANCY_OPEN && g_bedOpenAt < 0 && !g_openedToday &&
         !g_autoDisabled && !openCanceled() &&
         g_currentTime - g_sunrise > SUNRISE_ACTION_OFFSET &&
         g_currentTime < g_sunset - SUNSET_ACTION_OFFSET;
}

// Asks the bed sensor (network) whether nobody is in bed and the last 5+
// minute bed occupancy ended at least BED_OPEN_DELAY ago. No response, a
// stale reading, or no occupancy since the sensor booted (lastInBed 0) all
// count as "no".
static bool outOfBedLongEnough() {
  pollBedSensor();
  if (g_bedLastResult != WebInfo::BED_FETCH_OK || !bedReadingFresh()) return false;
  if (g_bed.occupied || g_bed.lastInBed == 0) return false;
  const int64_t sinceBed{static_cast<int64_t>(time(nullptr)) - g_bed.lastInBed};
  return sinceBed >= BED_OPEN_DELAY;
}

// ============================================================================
// Sun schedule
// ============================================================================

// Look up site location from the public IP -- blocks with retries until
// success, since the sun calculations need it.
// delay() that keeps answering OTA uploads, for setup()'s retry loops --
// a firmware stuck retrying the network can still be replaced.
static void delayHandlingOta(uint32_t ms) {
  const uint32_t start{millis()};
  while (millis() - start < ms) {
    ArduinoOTA.handle();
    delay(10);
  }
}

// Listen for OTA uploads on <MDNS_HOSTNAME>.local. Our own MDNS.begin()
// already publishes the hostname, so ArduinoOTA's mDNS is turned off.
static void startOta() {
  ArduinoOTA.setHostname(MDNS_HOSTNAME);
  ArduinoOTA.setPassword(OTA_PASSWORD);
  ArduinoOTA.setMdnsEnabled(false);
  ArduinoOTA.onStart([]() { Serial.println("OTA update starting..."); });
  ArduinoOTA.onEnd([]() { Serial.println("OTA update done, rebooting."); });
  ArduinoOTA.onError([](ota_error_t err) { Serial.printf("OTA error %u\n", err); });
  ArduinoOTA.begin();
  Serial.println("OTA ready.");
}

void fetchGeoBlocking() {
  while (!WebInfo::fetchGeo(geoLat, geoLon)) {
    Serial.println("Geo lookup failed, retrying in 5s...");
    delayHandlingOta(RETRY_DELAY_MS);
  }
  Serial.printf("Geo approx: %.*f, %.*f\n", GEO_COORD_DECIMALS, geoLat,
                GEO_COORD_DECIMALS, geoLon);
}

// Local seconds since midnight for a UTC instant.
static int32_t localSecondsOfDay(time_t when) {
  struct tm lt;
  localtime_r(&when, &lt);
  return lt.tm_hour * HOUR + lt.tm_min * MINUTE + lt.tm_sec * SECOND;
}

// Calculate today's sunrise/sunset (and, where MIDDAY_SUN_PROTECT is set, the
// midday window-3 close/open times) onboard from the clock and site location.
// Searches local midnight to the next local midnight, so DST-change days
// (23 or 25 hours long) are handled by the TZ rules. If an event can't be
// found (only possible near the poles) the previous values are kept.
void calculateSunSchedule() {
  const time_t now{time(nullptr)};
  struct tm lt;
  localtime_r(&now, &lt);
  lt.tm_hour  = 0;
  lt.tm_min   = 0;
  lt.tm_sec   = 0;
  lt.tm_isdst = -1;
  const time_t dayStart{mktime(&lt)};
  lt.tm_mday += 1;
  lt.tm_isdst = -1;
  const time_t dayEnd{mktime(&lt)};

  time_t rise, set;
  if (Solar::sunriseSunset(dayStart, dayEnd, geoLat, geoLon, rise, set)) {
    g_sunrise = localSecondsOfDay(rise);
    g_sunset  = localSecondsOfDay(set);
    Serial.printf("Sunrise %s, sunset %s\n",
                  WebInfo::formatLocalTime(g_sunrise).c_str(),
                  WebInfo::formatLocalTime(g_sunset).c_str());
  } else {
    Serial.println("Sunrise/sunset not found today, keeping previous times.");
  }

  if (MIDDAY_SUN_PROTECT) {
    time_t closeAt, openAt;
    g_middayValid =
      Solar::azimuthCrossing(dayStart, dayEnd, geoLat, geoLon,
                             MIDDAY_CLOSE_AZIMUTH, closeAt) &&
      Solar::azimuthCrossing(dayStart, dayEnd, geoLat, geoLon,
                             MIDDAY_OPEN_AZIMUTH, openAt) &&
      closeAt < openAt;
    if (g_middayValid) {
      g_middayClose = localSecondsOfDay(closeAt);
      g_middayOpen  = localSecondsOfDay(openAt);
    }
    printMiddayTimes();
  }
}

// ============================================================================
// Console commands
// ============================================================================

// AsyncTCP task: queue the line for loop(). Dropped if the previous one
// hasn't run yet or it's too long to be a command.
void onConsoleLine(const char* line, size_t len) {
  if (len > CONSOLE_CMD_MAX_LEN) return;
  portENTER_CRITICAL(&s_cmdMux);
  if (!s_hasPendingCmd) {
    memcpy(s_pendingCmd, line, len);
    s_pendingCmd[len] = '\0';
    s_hasPendingCmd = true;
  }
  portEXIT_CRITICAL(&s_cmdMux);
}

// Loop task: run the queued console command, if any.
void runPendingCommand() {
  char line[CONSOLE_CMD_MAX_LEN + 1];
  bool have{false};
  portENTER_CRITICAL(&s_cmdMux);
  if (s_hasPendingCmd) {
    memcpy(line, s_pendingCmd, sizeof(line));
    s_hasPendingCmd = false;
    have = true;
  }
  portEXIT_CRITICAL(&s_cmdMux);
  if (have) handleCommand(String(line));
}

// Restore the console overrides saved by `disable` / `cancel_next_open`.
static void loadScheduleOverrides() {
  prefs.begin(kPrefsNamespace, true);
  g_autoDisabled   = prefs.getBool(kPrefAutoDisabled, false);
  g_cancelOpenDate = prefs.getInt(kPrefCancelDate, 0);
  prefs.end();
}

static void saveScheduleOverrides() {
  prefs.begin(kPrefsNamespace, false);
  prefs.putBool(kPrefAutoDisabled, g_autoDisabled);
  prefs.putInt(kPrefCancelDate, g_cancelOpenDate);
  prefs.end();
}

// Scheduler override state for the status output; empty when none is set.
static String scheduleOverrideStatus() {
  if (g_autoDisabled) return String("AUTO DISABLED (type 'enable' to resume)");
  if (openCanceled()) {
    return String("opens canceled until ") + WebInfo::formatLocalTime(CANCEL_OPEN_UNTIL) +
           " " + formatDateKey(g_cancelOpenDate);
  }
  return String();
}

// cancel_next_open: skip scheduled opens from now until CANCEL_OPEN_UNTIL --
// today's if typed before it, otherwise tomorrow's. Closes and the midday
// moves still run (the midday open only reopens window 3 when windows 1 & 2
// are open anyway).
static void cancelNextOpen() {
  const bool today{g_currentTime < CANCEL_OPEN_UNTIL};
  g_cancelOpenDate = localDateKey(today ? 0 : 1);
  saveScheduleOverrides();
  webConsole.printf("Scheduled opens canceled until %s %s (%s).\n",
                    WebInfo::formatLocalTime(CANCEL_OPEN_UNTIL).c_str(),
                    today ? "today" : "tomorrow",
                    formatDateKey(g_cancelOpenDate).c_str());
  if (g_autoDisabled) {
    webConsole.println("Note: automation is disabled; nothing will move until 'enable'.");
  }
}

// restore_next_open: undo cancel_next_open. Counts as a manual control, so an
// open whose window is in progress right now isn't started -- the schedule
// resumes from its next action.
static void restoreNextOpen() {
  if (!openCanceled()) {
    webConsole.println("No open is canceled.");
    return;
  }
  g_cancelOpenDate = 0;
  g_manualAt = g_currentTime;
  saveScheduleOverrides();
  webConsole.println("Scheduled opens restored.");
}

// disable: stop every scheduled motion, leaving the blinds where they are.
// The button and console open/close/half still work.
static void disableAutomation() {
  g_autoDisabled = true;
  saveScheduleOverrides();
  webConsole.println("Automatic motion disabled until 'enable'. Blinds left as they are.");
}

// enable: resume the schedule from its next action. Counts as a manual
// control, so an action whose window is open right now isn't enforced.
static void enableAutomation() {
  g_autoDisabled = false;
  g_manualAt = g_currentTime;
  saveScheduleOverrides();
  webConsole.println("Automatic motion enabled; resuming from the next scheduled action.");
}

void handleCommand(String cmd) {
  cmd.trim();
  cmd.toLowerCase();

  // Parse optional --one/--two/--three flag from command
  static const char* actuatorNames[] = {"one", "two", "three"};
  int targetActuator = 0;  // 0 = all, 1-3 = specific actuator
  String baseCmd = cmd;
  int dashPos = cmd.indexOf("--");
  if (dashPos >= 0) {
    String flag = cmd.substring(dashPos + 2);
    flag.trim();
    baseCmd = cmd.substring(0, dashPos);
    baseCmd.trim();
    for (int i = 0; i < NUM_ACTUATORS; i++) {
      if (flag == actuatorNames[i]) {
        targetActuator = i + 1;
        break;
      }
    }
    if (targetActuator == 0) {
      webConsole.println("Unknown window. Use --one, --two, or --three.");
      return;
    }
  }

  if (baseCmd == "open" || baseCmd == "close" || baseCmd == "half") {
    g_manualAt = g_currentTime;
  }

  if (baseCmd == "open" || baseCmd == "close") {
    const bool opening = (baseCmd == "open");
    if (targetActuator > 0) {
      webConsole.printf("%s window %s...\n", opening ? "Opening" : "Closing", actuatorNames[targetActuator - 1]);
      const uint8_t idx[1] = {static_cast<uint8_t>(targetActuator - 1)};
      if (!operateActuators(idx, 1, opening)) {
        webConsole.printf("Window %s did not confirm.\n", actuatorNames[targetActuator - 1]);
      }
    } else {
      webConsole.printf("%s blinds...\n", opening ? "Opening" : "Closing");
      if (opening) openBlinds(); else closeBlinds();
    }
  } else if (baseCmd == "half") {
    uint8_t actuator = targetActuator > 0 ? targetActuator : 3;
    webConsole.printf("Closing window %s halfway...\n", actuatorNames[actuator - 1]);
    sendConfigRetried(actuator, kActuatorConfig);
    sendCommand(actuator, CMD_CLOSE_HALF);
  } else if (baseCmd == "cancel_next_open" || baseCmd == "restore_next_open" ||
             baseCmd == "disable" || baseCmd == "enable") {
    if (targetActuator > 0) {
      webConsole.printf("'%s' applies to the whole room; no window flag.\n", baseCmd.c_str());
    } else if (baseCmd == "cancel_next_open") {
      cancelNextOpen();
    } else if (baseCmd == "restore_next_open") {
      restoreNextOpen();
    } else if (baseCmd == "disable") {
      disableAutomation();
    } else {
      enableAutomation();
    }
  } else if (baseCmd == "status") {
    webConsole.print("Blinds=[");
    for (int i = 0; i < NUM_ACTUATORS; i++) {
      if (actuatorStateValid[i]) {
        webConsole.print(actuatorStates[i] ? "OPEN" : "CLOSED");
      } else {
        webConsole.print("?");
      }
      if (i < (NUM_ACTUATORS - 1)) webConsole.print(",");
    }
    webConsole.println("]");
    webConsole.printf("Location %.*f, %.*f (from IP)\n", GEO_COORD_DECIMALS, geoLat,
                      GEO_COORD_DECIMALS, geoLon);
    printTimes();
    const String overrides{scheduleOverrideStatus()};
    webConsole.println(String("Schedule: ") +
                       (overrides.length() ? overrides : String("normal")));
  } else if (baseCmd == "help" || baseCmd == "?") {
    webConsole.println("Commands: open, close, half, status, help");
    webConsole.println("Add --one, --two, --three for individual windows.");
    webConsole.println("Example: open --two");
    webConsole.println("Schedule: cancel_next_open (no scheduled opens until noon),");
    webConsole.println("  restore_next_open (undo it),");
    webConsole.println("  disable (no automatic motion until enable), enable");
  } else if (baseCmd.length() > 0) {
    webConsole.println("Unknown command. Type 'help' for commands.");
  }
}

// ============================================================================
// Button callbacks
// ============================================================================

// open(): all three -- except during the midday sun-protection window, when
// window 3 stays closed and only 1 & 2 open.
void openBlinds() {
  g_openedToday = true;
  if (middayCloseActive()) {
    operateActuators(kSkipWindow3, NUM_ACTUATORS - 1, true);
  } else {
    operateActuators(kAllActuators, NUM_ACTUATORS, true);
  }
}

// close(): all three.
void closeBlinds() {
  operateActuators(kAllActuators, NUM_ACTUATORS, false);
}

// toggle(): any window open -> close(); all closed -> open().
void toggleBlinds() {
  queryActuators();
  bool anyOpen = false;
  bool anyValid = false;
  for (int i = 0; i < NUM_ACTUATORS; i++) {
    if (actuatorStateValid[i]) {
      anyValid = true;
      if (actuatorStates[i]) anyOpen = true;
    }
  }
  if (!anyValid) {
    Serial.println("Controller: Cannot operate - no actuators responding");
    return;
  }
  Serial.printf("Controller: %s\r\n", anyOpen ? "Closing" : "Opening");
  if (anyOpen) closeBlinds(); else openBlinds();
}

// toggle_window_3(): flip window 3, whatever the time.
void toggleWindow3() {
  queryActuators();
  if (!actuatorStateValid[2]) {
    Serial.println("Controller: Window 3 not responding");
    return;
  }
  const bool target{!actuatorStates[2]};
  Serial.printf("Controller: %s window 3\r\n", target ? "Opening" : "Closing");
  operateActuators(kWindow3Only, 1, target);
}

// Button callbacks. Manual control ends enforcement of any scheduled action
// in progress, so the schedule never fights the button.
void buttonAction() {
  Serial.println("Controller: Button short press");
  g_manualAt = g_currentTime;
  toggleBlinds();
}

void buttonLongPressAction() {
  Serial.println("Controller: Button long press");
  g_manualAt = g_currentTime;
  toggleWindow3();
}

// ============================================================================
// Setup
// ============================================================================

void setup() {
  Serial.begin(SERIAL_BAUD_RATE);
  Serial.println("\r\n\r\nRS485 Controller with Scheduling");

  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LED_OFF);

  // Initialize button
  button.begin();

  // Initialize RS485
  pinMode(RS485_DE_RE, OUTPUT);
  digitalWrite(RS485_DE_RE, LOW);  // Receive mode
  rs485.begin(9600, SERIAL_8N1, RS485_RX, RS485_TX);

  delay(1000);

  // Initial actuator query with retries so slow-to-boot actuators get a chance to respond
  queryActuatorsWithRetries(2000, 2);

  // Connect to WiFi — retry indefinitely; nothing works without a network
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  while (WiFi.waitForConnectResult() != WL_CONNECTED) {
    Serial.println("WiFi failed, retrying in 5s...");
    delay(RETRY_DELAY_MS);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  }
  if (MDNS.begin(MDNS_HOSTNAME)) {
    MDNS.addService("http", "tcp", SERVER_PORT);
    Serial.println(String("mDNS: http://") + MDNS_HOSTNAME + ".local/");
  } else {
    Serial.println("mDNS failed");
  }
  // Start OTA as early as possible, right after the network is up
  startOta();
  Serial.println("Console: http://" + WiFi.localIP().toString() + "/");

  // Set the clock from NTP -- there's no battery-backed RTC, so the first
  // sync after boot is required. Retry until it succeeds.
  WebInfo::initTime(TIMEZONE_POSIX);
  while (!WebInfo::clockValid() && !WebInfo::syncClock(NTP_SYNC_TIMEOUT_MS)) {
    Serial.println("Time sync failed, retrying in 5s...");
    delayHandlingOta(RETRY_DELAY_MS);
  }

  // Look up location once at power-on (the house doesn't move)
  fetchGeoBlocking();

  // Sun times are calculated onboard -- no network needed
  calculateSunSchedule();

  // Record today's date so the daily-refresh window doesn't refire until
  // tomorrow. Scheduled actions are entirely time-of-day driven (see
  // checkTimeActions()), so there's no "already ran today" state to set up
  // here -- the first loop() tick enforces whichever action window (if any)
  // is currently open.
  {
    struct tm timeinfo;
    if (getLocalTime(&timeinfo)) {
      Serial.printf(
        "Time set: %04d-%02d-%02d %02d:%02d:%02d\n",
        timeinfo.tm_year + 1900,
        timeinfo.tm_mon + 1,
        timeinfo.tm_mday,
        timeinfo.tm_hour,
        timeinfo.tm_min,
        timeinfo.tm_sec
      );
      lastDailyRefreshDay = timeinfo.tm_mday;
    }
  }
  loadScheduleOverrides();
  Serial.println(g_autoDisabled
    ? "Automatic scheduling DISABLED (console 'enable' to resume)."
    : "Automatic scheduling based on onboard sun calculations active.");

  webConsole.begin(server, "/", onConsoleLine);
  server.begin();

  webConsole.println("Console ready.");
  webConsole.println(String("URL: http://") + MDNS_HOSTNAME + ".local/");
  webConsole.println("Alt: http://" + WiFi.localIP().toString() + "/");
  webConsole.println("Commands: open, close, half, status, help");
  {
    const String overrides{scheduleOverrideStatus()};
    if (overrides.length()) webConsole.println(String("Schedule: ") + overrides);
  }
  printMiddayTimes();

  Serial.println("Ready. Manual button control available.");
}

// ============================================================================
// Main loop
// ============================================================================

void loop() {
  const unsigned long now{millis()};

  // Answer OTA uploads; blocks for the whole upload, then reboots
  ArduinoOTA.handle();

  // A new OTA firmware that's run OTA_CONFIRM_MS is good: cancel rollback.
  // (Harmless no-op for USB-flashed firmware.)
  if (!g_otaConfirmed && now >= OTA_CONFIRM_MS) {
    g_otaConfirmed = true;
    if (esp_ota_mark_app_valid_cancel_rollback() == ESP_OK) {
      Serial.println("Firmware confirmed.");
    }
  }

  // Run any command typed in the browser console
  runPendingCommand();

  // Update button (handles debouncing and triggers callback)
  button.update();

  // Periodic WiFi watchdog: re-join if the connection has dropped
  if (now - lastWifiCheckMs >= WIFI_CHECK_INTERVAL_MS) {
    lastWifiCheckMs = now;
    if (WiFi.status() != WL_CONNECTED) {
      Serial.println("WiFi lost, reconnecting...");
      WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    }
  }

  // Get current time from RTC and update our global current time variable
  struct tm timeinfo;
  bool haveTime{getLocalTime(&timeinfo)};

  if (haveTime) {
    g_currentTime = (timeinfo.tm_hour * HOUR) +
                  (timeinfo.tm_min * MINUTE) +
                    timeinfo.tm_sec * SECOND;

    // Daily refresh: correct clock drift from NTP, then calculate today's
    // sun schedule. An NTP failure isn't fatal -- the clock keeps running
    // from its last sync (drift is well under a second per day) and the TZ
    // rules keep DST correct, so the schedule is calculated either way.
    if (timeinfo.tm_hour >= DAILY_REFRESH_HOUR &&
        timeinfo.tm_mday != lastDailyRefreshDay) {
      Serial.println("Daily refresh...");
      lastDailyRefreshDay = timeinfo.tm_mday;
      if (WebInfo::syncClock(NTP_SYNC_TIMEOUT_MS)) {
        Serial.println("Clock synced from NTP.");
        // Re-read time so subsequent logic uses the fresh sync
        if (getLocalTime(&timeinfo)) {
          g_currentTime = (timeinfo.tm_hour * HOUR) +
                          (timeinfo.tm_min * MINUTE) +
                          timeinfo.tm_sec * SECOND;
        }
      } else {
        Serial.println("NTP sync failed, using onboard clock.");
      }
      calculateSunSchedule();
      // New day: scheduled opens can fire again
      g_bedOpenAt   = -1;
      g_openedToday = false;
      g_manualAt    = -1;
    }

    // Drive blinds toward wherever they should currently be
    checkTimeActions();
  }

  // Status tick: poll actuators and print combined status
  if (now - lastPrintTime >= STATUS_INTERVAL_MS) {
    lastPrintTime = now;

    // Poll actuator state
    queryActuators();

    // Build combined status line
    String msg;

    // Time info
    char currentStr[9];
    formatTimeOfDay(g_currentTime, currentStr);
    msg += currentStr;

    // Sunrise/sunset action times
    char openStr[9], closeStr[9];
    formatTimeOfDay(sunriseActionTimeClamped(), openStr);
    formatTimeOfDay(g_sunset  - SUNSET_ACTION_OFFSET,  closeStr);
    msg += " | open ";
    msg += openStr;
    msg += " close ";
    msg += closeStr;

    if (MIDDAY_SUN_PROTECT) {
      msg += " | midday ";
      if (g_middayValid) {
        char middayCloseStr[9], middayOpenStr[9];
        formatTimeOfDay(g_middayClose, middayCloseStr);
        formatTimeOfDay(g_middayOpen,  middayOpenStr);
        msg += middayCloseStr;
        msg += "-";
        msg += middayOpenStr;
      } else {
        msg += "off";
      }
    }

    // Actuator states
    msg += " | [";
    for (int i = 0; i < NUM_ACTUATORS; i++) {
      if (actuatorStateValid[i]) {
        msg += actuatorStates[i] ? "O" : "C";
      } else {
        msg += "?";
      }
      if (i < (NUM_ACTUATORS - 1)) msg += ",";
    }
    msg += "]";

    const String overrides{scheduleOverrideStatus()};
    if (overrides.length()) {
      msg += " | ";
      msg += overrides;
    }

    Serial.println(msg);
    webConsole.println(msg);

    if (BED_OCCUPANCY_OPEN) {
      const String bedMsg{bedStatusLine()};
      Serial.println(bedMsg);
      webConsole.println(bedMsg);
    }
  }

  // RS485 traffic debug log: independent 1s tick, only published when
  // there was traffic in that window (separate from the 10s status tick above)
  if (now - g_lastTrafficFlush >= TRAFFIC_LOG_INTERVAL_MS) {
    g_lastTrafficFlush = now;
    flushRs485TrafficLog();
  }

  // Send this tick's console output to the browser
  webConsole.loop();

  delay(TICK_PERIOD);
}

// ============================================================================
// RS485 traffic debug log
// ============================================================================
// Caches every RS485 message sent/received by the controller (independent of the
// regular per-actuator Serial/console logging already scattered through the
// send/receive functions) and flushes it to the console as one human-readable
// block on a fixed interval, only when non-empty. Purely for debugging --
// does not affect any control-flow decision.

const char* rs485CmdName(uint8_t cmd) {
  switch (cmd) {
    case CMD_QUERY:       return "QUERY";
    case CMD_OPEN:        return "OPEN";
    case CMD_CLOSE:       return "CLOSE";
    case CMD_CLOSE_HALF:  return "CLOSE_HALF";
    case CMD_SET_CONFIG:  return "SET_CONFIG";
    case RSP_STATE:       return "RSP_STATE";
    case RSP_COMPLETE:    return "RSP_COMPLETE";
    case RSP_CONFIG_ACK:  return "RSP_CONFIG_ACK";
    case RSP_COMMAND_ACK: return "RSP_COMMAND_ACK";
    default:               return "UNKNOWN";
  }
}

// Appends one line to the cache. `data` is the packet's data byte, or -1 for
// packets that don't carry one (e.g. the CMD_OPEN/CMD_CLOSE request itself).
// Silently drops the line if the buffer is full -- this is a debug aid, not
// something that should ever affect control flow or block on space.
void logRs485Traffic(const char* direction, uint8_t actuator, uint8_t cmd, int data) {
  char line[64];
  int n = (data >= 0)
    ? snprintf(line, sizeof(line), "[%8lu] %s actuator=%u %s data=%d\n",
               (unsigned long)millis(), direction, actuator, rs485CmdName(cmd), data)
    : snprintf(line, sizeof(line), "[%8lu] %s actuator=%u %s\n",
               (unsigned long)millis(), direction, actuator, rs485CmdName(cmd));
  if (n <= 0 || (g_trafficLogLen + (size_t)n) >= TRAFFIC_LOG_BUF_SIZE) return;
  memcpy(g_trafficLogBuf + g_trafficLogLen, line, n);
  g_trafficLogLen += n;
  g_trafficLogBuf[g_trafficLogLen] = '\0';
}

// CMD_SET_CONFIG carries a ConfigPacket rather than a single data byte, so it
// gets its own formatting.
void logRs485ConfigTx(uint8_t actuator, const ConfigPacket& config) {
  char line[96];
  int n = snprintf(line, sizeof(line), "[%8lu] TX actuator=%u SET_CONFIG len=%.1f openSpd=%.0f closeSpd=%.0f\n",
                    (unsigned long)millis(), actuator, config.motion_length,
                    config.motor_speed_open, config.motor_speed_close);
  if (n <= 0 || (g_trafficLogLen + (size_t)n) >= TRAFFIC_LOG_BUF_SIZE) return;
  memcpy(g_trafficLogBuf + g_trafficLogLen, line, n);
  g_trafficLogLen += n;
  g_trafficLogBuf[g_trafficLogLen] = '\0';
}

// Publishes the cached traffic as one block and clears it -- but only if
// there's anything to publish. Called on its own fixed interval from loop(),
// independent of the regular STATUS_INTERVAL_MS status tick.
void flushRs485TrafficLog() {
  if (g_trafficLogLen == 0) return;
  webConsole.println("--- RS485 traffic (last 1s) ---");
  webConsole.println(g_trafficLogBuf);
  g_trafficLogLen = 0;
  g_trafficLogBuf[0] = '\0';
}

// ============================================================================
// RS485 Communication
// ============================================================================

bool sendConfig(uint8_t actuator, const ConfigPacket& config) {
  logRs485ConfigTx(actuator, config);
  digitalWrite(RS485_DE_RE, HIGH);
  delayMicroseconds(10);

  // Pack floats into bytes (4 bytes each, now 12 bytes total)
  uint8_t buffer[17];  // START + ADDR + CMD + 12 bytes data + CHECKSUM + END
  buffer[0] = START_BYTE;
  buffer[1] = actuator;
  buffer[2] = CMD_SET_CONFIG;

  // Copy motion_length (4 bytes)
  memcpy(&buffer[3], &config.motion_length, sizeof(float));

  // Copy motor_speed_open (4 bytes)
  memcpy(&buffer[7], &config.motor_speed_open, sizeof(float));

  // Copy motor_speed_close (4 bytes)
  memcpy(&buffer[11], &config.motor_speed_close, sizeof(float));

  // Calculate checksum over all data bytes
  uint8_t checksum = START_BYTE ^ actuator ^ CMD_SET_CONFIG;
  for (int i = 3; i < 15; i++) {
    checksum ^= buffer[i];
  }
  buffer[15] = checksum;
  buffer[16] = END_BYTE;

  // Send the packet
  rs485.write(buffer, 17);
  rs485.flush();
  delayMicroseconds(10);
  digitalWrite(RS485_DE_RE, LOW);

  // Wait for acknowledgment
  uint8_t dummy;
  return waitForResponse(actuator, RSP_CONFIG_ACK, dummy);
}

// Retries sendConfig() up to COMMAND_RETRY_COUNT times if it goes unacknowledged.
bool sendConfigRetried(uint8_t actuator, const ConfigPacket& config) {
  for (uint8_t attempt = 0; attempt < COMMAND_RETRY_COUNT; attempt++) {
    if (sendConfig(actuator, config)) return true;
    if (attempt + 1 < COMMAND_RETRY_COUNT) delay(COMMAND_RETRY_DELAY_MS);
  }
  Serial.printf("Controller: Actuator %d did not ack config after %d attempts\r\n", actuator, COMMAND_RETRY_COUNT);
  return false;
}

// Sends CMD_OPEN/CMD_CLOSE and waits for the actuator's immediate RSP_COMMAND_ACK
// (sent before motion starts), retrying the send up to COMMAND_RETRY_COUNT
// times if unacknowledged. This only confirms receipt -- motion completion
// is confirmed separately, by commandActuatorReliable() below.
bool sendCommandConfirmed(uint8_t actuator, uint8_t cmd) {
  for (uint8_t attempt = 0; attempt < COMMAND_RETRY_COUNT; attempt++) {
    sendCommand(actuator, cmd);
    uint8_t dummy;
    if (waitForResponse(actuator, RSP_COMMAND_ACK, dummy)) return true;
    if (attempt + 1 < COMMAND_RETRY_COUNT) delay(COMMAND_RETRY_DELAY_MS);
  }
  Serial.printf("Controller: Actuator %d did not confirm command 0x%02X after %d attempts\r\n",
                actuator, cmd, COMMAND_RETRY_COUNT);
  return false;
}

// The protocol-layer primitive: reliably gets a CMD_OPEN/CMD_CLOSE through to
// one actuator. Sends the config and command, retrying each until acknowledged,
// then waits for the actuator to report the motion actually finished. Returns
// whether the whole exchange succeeded and, if so, the blind's resulting
// position via outOpen. Callers never need to track retries or completion
// themselves -- this either comes back confirmed or it doesn't.
//
// No resending once the command is acked: per actuator.cpp, the actuator is fully
// synchronous while it moves and won't be listening for a resend anyway.
bool commandActuatorReliable(uint8_t actuator, uint8_t cmd, bool& outOpen) {
  if (!sendConfigRetried(actuator, kActuatorConfig)) return false;
  if (!sendCommandConfirmed(actuator, cmd)) return false;

  const uint32_t motionTimeoutMs{static_cast<uint32_t>(MOTION_TIMEOUT * 1000.0F) + 1000U};
  uint8_t data;
  if (!waitForResponse(actuator, RSP_COMPLETE, data, motionTimeoutMs)) {
    Serial.printf("Controller: Actuator %d did not report motion complete\r\n", actuator);
    return false;
  }
  outOpen = (data == 1);
  return true;
}

// Drives each of the given actuators (0-based indices) toward openBlinds,
// skipping any already known to be there. Safe to call every tick with the
// same target: once every actuator is confirmed in place it's a no-op, and a
// actuator commanded to a state it's already in just gets an immediate
// RSP_COMPLETE back from the actuator without moving (see actuator.cpp).
// Returns true only if every actuator that needed commanding confirmed it.
bool operateActuators(const uint8_t* actuatorIndices, uint8_t count, bool openBlinds) {
  bool allOk = true;
  for (uint8_t j = 0; j < count; j++) {
    const uint8_t i = actuatorIndices[j];
    if (actuatorStateValid[i] && actuatorStates[i] == openBlinds) continue;

    bool nowOpen;
    const uint8_t actuator = i + 1;
    if (commandActuatorReliable(actuator, openBlinds ? CMD_OPEN : CMD_CLOSE, nowOpen)) {
      actuatorStates[i] = nowOpen;
      actuatorStateValid[i] = true;
    } else {
      allOk = false;
    }
  }
  return allOk;
}

void queryActuators() {
  Serial.println("Controller: Querying all actuators...");

  for (int i = 0; i < NUM_ACTUATORS; i++) {
    uint8_t actuator = i + 1;
    sendCommand(actuator, CMD_QUERY);

    uint8_t data;
    if (waitForResponse(actuator, RSP_STATE, data)) {
      actuatorStates[i] = (data == 1);
      actuatorStateValid[i] = true;
      Serial.printf("  Actuator %d: %s\r\n", actuator, (actuatorStates[i] ? "OPEN" : "CLOSED"));
    } else {
      actuatorStateValid[i] = false;
      Serial.printf("  Actuator %d: No response\r\n", actuator);
    }
  }
}

// Query actuators, then retry after delay for any that didn't respond (e.g. slow boot)
void queryActuatorsWithRetries(unsigned long delayMs, uint8_t maxRetries) {
  queryActuators();
  for (uint8_t r = 0; r < maxRetries; r++) {
    bool anyInvalid = false;
    for (int i = 0; i < NUM_ACTUATORS; i++) {
      if (!actuatorStateValid[i]) {
        anyInvalid = true;
        break;
      }
    }
    if (!anyInvalid) break;
    Serial.printf("Controller: Retrying query in %lu ms for unresponsive actuator(s)...\r\n", (unsigned long)delayMs);
    delay(delayMs);
    queryActuators();
  }
}

bool waitForResponse(uint8_t actuator, uint8_t expectedCmd, uint8_t &data, uint32_t timeoutMs) {
  unsigned long start = millis();
  uint8_t rxBuffer[6];
  uint8_t rxIndex = 0;

  while ((millis() - start) < timeoutMs) {
    if (rs485.available()) {
      uint8_t b = rs485.read();

      if (rxIndex == 0 && b != START_BYTE) continue;

      rxBuffer[rxIndex++] = b;

      if (rxIndex == 6) {
        if (rxBuffer[5] == END_BYTE &&
            rxBuffer[1] == actuator &&
            rxBuffer[2] == expectedCmd) {
          uint8_t checksum = START_BYTE ^ actuator ^ expectedCmd ^ rxBuffer[3];
          if (rxBuffer[4] == checksum) {
            data = rxBuffer[3];
            logRs485Traffic("RX", actuator, expectedCmd, data);
            return true;
          }
        }
        rxIndex = 0;
      }
    }
    delay(1);
  }
  return false;
}

void sendCommand(uint8_t actuator, uint8_t cmd) {
  logRs485Traffic("TX", actuator, cmd, -1);

  digitalWrite(RS485_DE_RE, HIGH);
  delayMicroseconds(10);

  uint8_t checksum = START_BYTE ^ actuator ^ cmd;

  rs485.write(START_BYTE);
  rs485.write(actuator);
  rs485.write(cmd);
  rs485.write(checksum);
  rs485.write(END_BYTE);

  rs485.flush();
  delayMicroseconds(10);
  digitalWrite(RS485_DE_RE, LOW);
}

// ============================================================================
// SCHEDULING FUNCTIONALITY
// ============================================================================

// True for SCHEDULE_ACTION_WINDOW starting at the given time of day.
static inline bool inActionWindow(int32_t startTime) {
  return g_currentTime >= startTime &&
         g_currentTime < startTime + SCHEDULE_ACTION_WINDOW;
}

// A scheduled action is enforced -- re-sent every tick until every
// window confirms its target -- for SCHEDULE_ACTION_WINDOW after it starts,
// unless someone manually controls the blinds during that time.
static bool actionDue(int32_t startTime) {
  if (startTime < 0 || !inActionWindow(startTime)) return false;
  const bool manualSinceStart{g_manualAt >= startTime && g_manualAt <= g_currentTime};
  return !manualSinceStart;
}

// The whole scheduler. Every action only acts inside its own 5-minute window,
// so a reboot outside those windows never moves anything.
//   1. Bed open (bedroom), at most once per day: the first time it's more
//      than 30 min after sunrise, at least 60 min after getting out of bed,
//      nobody in bed now, before the sunset close, and not opened yet today
//      -> open() for 5 min
//   2. Midday close: 0-5 min after the sun reaches MIDDAY_CLOSE_AZIMUTH
//      -> close window 3
//   3. Midday open: 0-5 min after the sun reaches MIDDAY_OPEN_AZIMUTH, with
//      windows 1 & 2 open -> open window 3
//   4. Sunset close: 30-25 min before sunset -> close()
// Rooms with AUTO_OPEN (living room, demo) also open() 30-35 min after
// sunrise (never before MIN_SUNRISE_ACTION_TIME).
// Console overrides: `disable` skips all of the above; `cancel_next_open`
// skips the opens (1 and AUTO_OPEN) until CANCEL_OPEN_UNTIL on its date.
void checkTimeActions() {
  if (g_sunrise == 0 || g_sunset == 0 || g_currentTime == 0) return;

  const int32_t closeTime{g_sunset - SUNSET_ACTION_OFFSET};
  const int32_t autoOpenTime{sunriseActionTimeClamped()};

  // LED on during the day (between the morning open and evening close times)
  digitalWrite(LED_PIN, (g_currentTime >= autoOpenTime && g_currentTime < closeTime)
                          ? LED_ON : LED_OFF);

  if (g_autoDisabled) return;
  const bool opensCanceled{openCanceled()};

  // 1. Bed open. The bed sensor is only asked (every BED_POLL_INTERVAL_MS)
  //    while the onboard conditions hold. Setting g_bedOpenAt fires it once;
  //    actionDue() then enforces the open for SCHEDULE_ACTION_WINDOW.
  if (bedPollingActive() &&
      millis() - lastBedPollMs >= BED_POLL_INTERVAL_MS) {
    lastBedPollMs = millis();
    if (outOfBedLongEnough()) {
      g_bedOpenAt = g_currentTime;
      Serial.println("Out of bed an hour -- opening blinds");
      webConsole.println("Out of bed an hour -- opening blinds");
    }
  }
  if (!opensCanceled && actionDue(g_bedOpenAt)) openBlinds();

  // Fixed morning open (rooms with AUTO_OPEN)
  if (AUTO_OPEN && !opensCanceled && actionDue(autoOpenTime)) openBlinds();

  // 2 & 3. Midday window 3
  if (MIDDAY_SUN_PROTECT && g_middayValid) {
    if (actionDue(g_middayClose)) {
      operateActuators(kWindow3Only, 1, false);
    }
    if (actionDue(g_middayOpen) &&
        actuatorStateValid[0] && actuatorStateValid[1] &&
        actuatorStates[0] && actuatorStates[1]) {
      operateActuators(kWindow3Only, 1, true);
    }
  }

  // 4. Sunset close
  if (actionDue(closeTime)) closeBlinds();
}

void printTimes() {
  char currentStr[9], sunriseStr[9], sunsetStr[9];
  char sunriseActionStr[9], sunsetActionStr[9];

  formatTimeOfDay(g_currentTime, currentStr);
  formatTimeOfDay(g_sunrise, sunriseStr);
  formatTimeOfDay(g_sunset, sunsetStr);

  // Format action times
  int32_t sunriseActionTime{sunriseActionTimeClamped()};
  int32_t sunsetActionTime{g_sunset - SUNSET_ACTION_OFFSET};
  formatTimeOfDay(sunriseActionTime, sunriseActionStr);
  formatTimeOfDay(sunsetActionTime, sunsetActionStr);

  // Check if it's daytime
  const bool isDaytime{(g_currentTime >= g_sunrise && g_currentTime < g_sunset)};

  String msg;
  msg += currentStr;
  msg += " | rise ";
  msg += sunriseStr;
  msg += " (open ";
  msg += sunriseActionStr;
  msg += ") | set ";
  msg += sunsetStr;
  msg += " (close ";
  msg += sunsetActionStr;
  msg += ") | ";
  msg += isDaytime ? "Day" : "Night";

  Serial.println(msg);
  webConsole.println(msg);
  printMiddayTimes();
}

// Publish today's midday window-3 close/open times to Serial and webConsole.
// (Console output is dropped while no browser is connected.)
void printMiddayTimes() {
  if (!MIDDAY_SUN_PROTECT) return;
  char msg[96];
  if (g_middayValid) {
    char closeStr[9], openStr[9];
    formatTimeOfDay(g_middayClose, closeStr);
    formatTimeOfDay(g_middayOpen,  openStr);
    snprintf(msg, sizeof(msg), "Midday window 3: close %s, open %s", closeStr, openStr);
  } else {
    snprintf(msg, sizeof(msg), "Midday window 3: off today");
  }
  Serial.println(msg);
  webConsole.println(msg);
}

// Ask the bed sensor for its state; keep it if the request succeeded. A
// failed poll leaves the previous reading in place for the status output.
void pollBedSensor() {
  WebInfo::BedState bed;
  const int result{WebInfo::fetchBedState(BED_OCCUPANCY_URL, BED_HTTP_TIMEOUT_MS, bed)};
  g_bedLastResult = result;
  if (result == WebInfo::BED_FETCH_OK) {
    g_bed = bed;
    g_bedHaveReading = true;
    g_bedFailsSinceOk = 0;
  } else {
    g_bedFailsSinceOk++;
  }
}

// One-line bed-sensor summary for the status output, e.g.
//   bed: empty, last in bed 06:42:10 (2h13m ago), reading 3s old | poll ok | open pending
static String formatDuration(int64_t secs) {
  char buf[24];
  if (secs < 0) secs = -secs;
  if (secs < MINUTE) {
    snprintf(buf, sizeof(buf), "%llds", (long long)secs);
  } else if (secs < HOUR) {
    snprintf(buf, sizeof(buf), "%lldm%02llds", (long long)(secs / MINUTE), (long long)(secs % MINUTE));
  } else {
    snprintf(buf, sizeof(buf), "%lldh%02lldm", (long long)(secs / HOUR), (long long)((secs % HOUR) / MINUTE));
  }
  return String(buf);
}

String bedStatusLine() {
  String msg{"bed: "};
  if (!g_bedHaveReading) {
    msg += "no reading yet";
  } else {
    msg += g_bed.occupied ? "occupied" : "empty";
    msg += ", last in bed ";
    if (g_bed.lastInBed == 0) {
      msg += "none since sensor boot";
    } else {
      msg += WebInfo::formatLocalTime(localSecondsOfDay(static_cast<time_t>(g_bed.lastInBed)));
      msg += " (";
      msg += formatDuration(static_cast<int64_t>(time(nullptr)) - g_bed.lastInBed);
      msg += " ago)";
    }
    const int64_t age{bedReadingAge()};
    msg += ", reading ";
    msg += formatDuration(age);
    msg += age >= 0 ? " old" : " in the future";
    if (!bedPollingActive()) {
      msg += " (polling paused)";
    } else if (!bedReadingFresh()) {
      msg += " (STALE)";
    }
  }

  msg += " | poll ";
  if (g_bedLastResult == 0) {
    msg += "not yet";
  } else if (g_bedLastResult == WebInfo::BED_FETCH_OK) {
    msg += "ok";
  } else {
    msg += "failed: ";
    msg += WebInfo::bedFetchErrorString(g_bedLastResult);
    msg += " (";
    msg += g_bedFailsSinceOk;
    msg += " in a row)";
  }

  msg += " | bed open ";
  if (g_bedOpenAt >= 0) {
    msg += "fired ";
    msg += WebInfo::formatLocalTime(g_bedOpenAt);
  } else if (g_autoDisabled) {
    msg += "off (automation disabled)";
  } else if (openCanceled()) {
    msg += "canceled";
  } else if (g_openedToday) {
    msg += "not needed (already opened today)";
  } else {
    msg += "waiting";
  }
  return msg;
}

void formatTimeOfDay(uint32_t timeOfDay, char* buffer) {
  const int hours{static_cast<int>(timeOfDay / 3600)};
  const int minutes{static_cast<int>((timeOfDay % 3600) / 60)};
  const int seconds{static_cast<int>(timeOfDay % 60)};

  sprintf(buffer, "%02d:%02d:%02d", hours, minutes, seconds);
}

// End of file /////////////////////////////////////////////////////////////////
