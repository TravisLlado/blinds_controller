# Blinds Controller — Design

How the firmware works, for someone who knows C++ and Arduino but hasn't
looked at this code in a while. The diagrams are [Mermaid](https://mermaid.js.org/):
GitHub renders them as-is; in VS Code install the *Markdown Preview Mermaid
Support* extension and open the Markdown preview.

Contents

1. [System overview](#1-system-overview)
2. [Builds and rooms](#2-builds-and-rooms)
3. [Source map](#3-source-map)
4. [Controller firmware](#4-controller-firmware)
5. [The scheduler](#5-the-scheduler)
6. [RS485 protocol](#6-rs485-protocol)
7. [Actuator firmware](#7-actuator-firmware)
8. [Timing and blocking](#8-timing-and-blocking)
9. [Known behaviors and gotchas](#9-known-behaviors-and-gotchas)
10. [Configuration reference](#10-configuration-reference)

---

## 1. System overview

Each room has one **controller** board and three **actuator** boards (one per
window), all ESP32-C3s. The controller decides *when* blinds move; each
actuator drives one motor and knows only "open", "close" and "am I closed".
They talk over a shared half-duplex RS485 bus. The controller also uses WiFi
for the clock, its location, the bedroom's bed sensor, and a browser console.

```mermaid
flowchart LR
  subgraph Room
    BTN["Wall button"] --> CTRL["Controller<br/>ESP32-C3<br/>controller.cpp"]
    CTRL <-->|"RS485 9600 8N1"| A1["Actuator 1<br/>window 1"]
    CTRL <-->|"RS485"| A2["Actuator 2<br/>window 2"]
    CTRL <-->|"RS485"| A3["Actuator 3<br/>window 3"]
    A1 --> M1["BLDC motor + closed limit switch"]
    A2 --> M2["BLDC motor + closed limit switch"]
    A3 --> M3["BLDC motor + closed limit switch"]
  end
  CTRL -->|"NTP: clock"| NTP["pool.ntp.org<br/>time.nist.gov"]
  CTRL -->|"HTTP, once at boot: lat/lon"| GEO["ip-api.com"]
  CTRL -->|"HTTP GET /state<br/>bedroom only"| BED["bedoccupancy.local"]
  BROWSER["Browser<br/>http://ROOMblinds.local/"] <-->|"WebConsole"| CTRL
```

Sunrise, sunset and the sun's azimuth are **calculated onboard** from the
clock and location ([Solar.cpp](../src/Solar.cpp)); no sun-times API is used.

## 2. Builds and rooms

[platformio.ini](../platformio.ini) has one environment per board. All
controllers share the same source; the room is picked at compile time with
`-DBLINDS_ROOM=...`, which selects a row of `ROOM_CONFIGS` in
[config.h](../src/config.h).

| Environment | Board | Source files |
|---|---|---|
| `bedroom_controller` (default) | controller, room `BEDROOM` | controller, button, WebInfo, Solar |
| `living_room_controller` | controller, room `LIVINGROOM` | same |
| `demo_controller` | controller, room `DEMO` | same |
| `actuator1` / `2` / `3` | actuator, `-DACTUATOR_ADDRESS=1/2/3` | actuator, button, blinds, fast_trig |

| Room | mDNS name | Morning open | Midday window-3 protection | Bed sensor |
|---|---|---|---|---|
| Bedroom | `bedroomblinds` | from bed sensor | yes | `http://bedoccupancy.local/state` |
| Living room | `livingroomblinds` | sunrise + 30 min (not before 7:00) | no | — |
| Demo | `demoblinds` | sunrise + 30 min (not before 7:00) | yes | — |

All rooms close at sunset − 30 min.

WiFi credentials and the OTA password (`OTA_PASSWORD`) come from
`credentials.h`, found through the `CREDENTIALS_INCLUDE` environment variable
(not in the repo).

### 2.1 Uploading

Controllers update over WiFi (ArduinoOTA). Each controller env has
`upload_protocol = espota` and `upload_port = <mDNS name>.local`, and
[ota_upload.py](../ota_upload.py) adds the password from `credentials.h`:

In the PlatformIO sidebar, each controller env has **Custom → Upload OTA**
and **Custom → Upload USB** (port auto-detected). The plain **Upload** task
is OTA. From the command line:

```sh
pio run -e bedroom_controller -t upload_ota                             # WiFi
pio run -e bedroom_controller -t upload_usb                             # USB, auto-detected port
pio run -e bedroom_controller -t upload --upload-port /dev/cu.usbmodem…  # USB, this port
```
Actuators have no WiFi and are still flashed over USB.

A new OTA firmware starts as "pending". `loop()` marks it good after
`OTA_CONFIRM_MS` (60 s). If it crashes or reboots before then, the
bootloader goes back to the previous firmware, so a broken upload can't take
OTA away. USB-flashed firmware isn't pending, so this doesn't apply to it.

## 3. Source map

| File | Runs on | What it does |
|---|---|---|
| [controller.cpp](../src/controller.cpp) | controller | `setup()`/`loop()`, scheduler, button and console handling, RS485 master, status output |
| [WebInfo.cpp](../src/WebInfo.cpp) / [.h](../src/WebInfo.h) | controller | Network helpers: NTP clock, IP geolocation, bed-sensor fetch, time formatting |
| [Solar.cpp](../src/Solar.cpp) / [.h](../src/Solar.h) | controller | Sun position, sunrise/sunset, azimuth-crossing times (NOAA/Meeus) |
| [actuator.cpp](../src/actuator.cpp) | actuator | `setup()`/`loop()`, RS485 slave, command execution |
| [blinds.cpp](../src/blinds.cpp) / [.h](../src/blinds.h) | actuator | `Blinds` class: open-loop sinusoidal BLDC drive with a closed-position limit switch |
| [fast_trig.h](../src/fast_trig.h) | actuator | Lookup-table sine for the motor drive |
| [button.cpp](../src/button.cpp) / [.h](../src/button.h) | both | Debounced button with short-press and long-press callbacks |
| [config.h](../src/config.h) | both | Room table, pins, protocol constants, motion and schedule tuning |
| [ota_upload.py](../ota_upload.py) | build machine | PlatformIO script: Upload OTA / Upload USB tasks, OTA password for WiFi uploads |

---

## 4. Controller firmware

### 4.1 Boot

`setup()` ([controller.cpp:409](../src/controller.cpp#L409)) runs once. Every
network step **retries forever**, so the controller doesn't reach `loop()` —
and the button doesn't work — until WiFi, NTP and the geolocation lookup have
all succeeded. OTA starts right after WiFi, and the NTP and geolocation retry
waits keep answering OTA uploads, so a controller stuck there can still be
updated.

```mermaid
flowchart TD
  S0["Serial, LED, button.begin, RS485 UART"] --> S1["queryActuatorsWithRetries<br/>3 tries, 2 s apart"]
  S1 --> S2{"WiFi connected?"}
  S2 -- no --> S2w["wait 5 s, retry"] --> S2
  S2 -- yes --> S3["mDNS: ROOMblinds.local"]
  S3 --> S3a["ArduinoOTA.begin"]
  S3a --> S4{"NTP synced?"}
  S4 -- no --> S4w["wait 5 s, retry"] --> S4
  S4 -- yes --> S5{"ip-api lat/lon?"}
  S5 -- no --> S5w["wait 5 s, retry"] --> S5
  S5 -- yes --> S6["calculateSunSchedule"]
  S6 --> S7["record today as refreshed"]
  S7 --> S8["start WebConsole + HTTP server"]
  S8 --> LOOP(["loop"])
```

### 4.2 Main loop

`loop()` ([controller.cpp:496](../src/controller.cpp#L496)) runs every
`TICK_PERIOD` (10 ms) plus however long the work in it takes. Everything —
button, console commands, scheduler, RS485 — runs on this one task, one
thing at a time.

```mermaid
flowchart TD
  LA["ArduinoOTA.handle<br/>after 60 s: mark firmware good"] --> L0
  L0["runPendingCommand<br/>console command, if any"] --> L1["button.update<br/>may call buttonAction / buttonLongPressAction"]
  L1 --> L2{"60 s since WiFi check?"}
  L2 -- yes --> L2a["reconnect if dropped"]
  L2 --> L3["read local time into g_currentTime"]
  L2a --> L3
  L3 --> L4{"past 2:00 and new day?"}
  L4 -- yes --> L4a["daily refresh:<br/>NTP sync, calculateSunSchedule,<br/>clear opened-today / bed-open / manual flags"]
  L4 --> L5["checkTimeActions<br/>the scheduler"]
  L4a --> L5
  L5 --> L6{"10 s since status?"}
  L6 -- yes --> L6a["queryActuators, print status line<br/>+ bed line on bedroom"]
  L6 --> L7{"1 s since traffic flush?"}
  L6a --> L7
  L7 -- yes --> L7a["flushRs485TrafficLog"]
  L7 --> L8["webConsole.loop, delay 10 ms"]
  L7a --> L8
```

### 4.3 Call graph

Arrows point from caller to callee. Every path that moves a blind ends in
`operateActuators()`.

```mermaid
flowchart LR
  loop --> runPendingCommand --> handleCommand
  loop --> buttonUpdate["Button::update"]
  loop --> checkTimeActions
  loop --> calculateSunSchedule
  loop --> queryActuators
  loop --> bedStatusLine
  loop --> flushRs485TrafficLog

  buttonUpdate -->|"short press"| buttonAction --> toggleBlinds
  buttonUpdate -->|"long press"| buttonLongPressAction --> toggleWindow3

  handleCommand -->|"open / close"| openBlinds
  handleCommand -->|"open / close"| closeBlinds
  handleCommand -->|"open --one etc."| operateActuators
  handleCommand -->|"half"| sendConfigRetried
  handleCommand -->|"half"| sendCommand
  handleCommand -->|"status"| printTimes

  toggleBlinds --> queryActuators
  toggleBlinds --> openBlinds
  toggleBlinds --> closeBlinds
  toggleWindow3 --> queryActuators
  toggleWindow3 --> operateActuators

  checkTimeActions --> outOfBedLongEnough --> pollBedSensor --> fetchBedState["WebInfo::fetchBedState"]
  checkTimeActions --> actionDue --> inActionWindow
  checkTimeActions --> openBlinds
  checkTimeActions --> closeBlinds
  checkTimeActions --> operateActuators

  openBlinds --> middayCloseActive
  openBlinds --> operateActuators
  closeBlinds --> operateActuators

  operateActuators --> commandActuatorReliable
  commandActuatorReliable --> sendConfigRetried --> sendConfig --> waitForResponse
  commandActuatorReliable --> sendCommandConfirmed --> sendCommand
  sendCommandConfirmed --> waitForResponse
  commandActuatorReliable -->|"RSP_COMPLETE, up to ~77 s"| waitForResponse
  queryActuators --> sendCommand
  queryActuators --> waitForResponse

  calculateSunSchedule --> sunriseSunset["Solar::sunriseSunset"]
  calculateSunSchedule --> azimuthCrossing["Solar::azimuthCrossing"]
```

### 4.4 Moving blinds: the three layers

| Layer | Function | Job |
|---|---|---|
| Intent | `openBlinds()` [L346](../src/controller.cpp#L346), `closeBlinds()` [L356](../src/controller.cpp#L356), `toggleBlinds()` [L361](../src/controller.cpp#L361), `toggleWindow3()` [L380](../src/controller.cpp#L380) | Decide which windows go which way. `openBlinds()` leaves window 3 closed during the midday window and sets "opened today". |
| Group | `operateActuators()` [L789](../src/controller.cpp#L789) | For each listed window, skip it if its last known state already matches; otherwise command it. One window at a time. |
| Single actuator | `commandActuatorReliable()` [L769](../src/controller.cpp#L769) | Send config (retried), send OPEN/CLOSE (retried until acked), then wait for "motion complete". |

The controller's idea of each window's state lives in `actuatorStates[]` and
`actuatorStateValid[]`. It's refreshed by `queryActuators()` every 10 s, before
every button action, and after every successful move.

### 4.5 Button and console

| Input | Calls |
|---|---|
| Short press (100–500 ms, fires on release) | `toggleBlinds()`: any window open → `closeBlinds()`, all closed → `openBlinds()` |
| Long press (≥ 1 s, fires while held) | `toggleWindow3()` |
| Console `open` / `close` | `openBlinds()` / `closeBlinds()` |
| Console `open --one` (etc.) | that one window, ignoring the midday rule |
| Console `half [--n]` | close window n (default 3) halfway, fire-and-forget |
| Console `status` | window states, location, today's times, schedule overrides |
| Console `cancel_next_open` / `restore_next_open` | skip scheduled opens until the next noon / undo that (see 5.4) |
| Console `disable` / `enable` | stop / resume all scheduled motion (see 5.4) |

Button presses and the console's `open`/`close`/`half` record the time in
`g_manualAt`, which stops any scheduled action that's in progress (see 5.2).

Console input arrives on the web server's task. `onConsoleLine()` only
copies it into a one-slot queue; `loop()` runs it, so RS485 is only ever
used from one task. A command typed while another is still queued is dropped.

---

## 5. The scheduler

`checkTimeActions()` ([controller.cpp:926](../src/controller.cpp#L926)) is
called every loop tick. It has no memory of what it did except the flags in
5.3; it looks at the time of day and acts only inside an action's 5-minute
window.

### 5.1 Rules

| # | When (local time of day) | Action | Rooms |
|---|---|---|---|
| 1 | once per day, 5 min starting the first time it's more than 30 min after sunrise, **and** at least 60 min after the bed's last occupancy ended, **and** nobody in bed now, **and** before the sunset close, **and** not opened yet today | `openBlinds()` | bedroom |
| 1′ | 30–35 min after sunrise (not before 7:00) | `openBlinds()` | living room, demo |
| 2 | 0–5 min after the sun reaches azimuth 150° | close window 3 | bedroom, demo |
| 3 | 0–5 min after the sun reaches azimuth 175°, **and** windows 1 & 2 open | open window 3 | bedroom, demo |
| 4 | 30–25 min before sunset | `closeBlinds()` | all |

Between 150° and 175° (`middayCloseActive()`), `openBlinds()` — from the
schedule, the button or the console — opens windows 1 & 2 only.

Rule 1 needs the bed sensor. It's polled every 10 s, but only while the
onboard checks (rule 1 not fired yet, sunrise + 30, before close, not opened
yet) pass. Up more than 30 min before sunrise, the blinds open at sunrise + 30. A failed or
stale reading (more than 30 s off our clock) means "don't open".

### 5.2 Enforcement inside a window

```mermaid
stateDiagram-v2
  [*] --> Idle
  Idle --> Enforcing: time enters the action's 5-min window
  Enforcing --> Enforcing: each tick - command windows not yet at target
  Enforcing --> Idle: 5 min elapsed
  Enforcing --> Idle: button press or console command
```

`actionDue(start)` ([controller.cpp:908](../src/controller.cpp#L908)) is true
when the time is in `[start, start + 5 min)` and there's been no manual
control since `start`. Because `operateActuators()` skips windows that are
already in place, calling it every tick is cheap once everything has
arrived, and a window that missed a command gets it again on the next tick.

A day in the bedroom:

```mermaid
gantt
  title Bedroom, example winter day (times illustrative)
  dateFormat HH:mm
  axisFormat %H:%M
  section Sun
  Sunrise              :milestone, 07:20, 0m
  Sunset               :milestone, 16:50, 0m
  section Bed
  Out of bed           :milestone, 06:55, 0m
  section Schedule
  Rule 1 open          :07:55, 5m
  Rule 2 close window 3 at 150 deg :10:40, 5m
  Midday range - open leaves 3 shut :crit, 10:40, 95m
  Rule 3 open window 3 at 175 deg  :12:15, 5m
  Rule 4 close all     :16:20, 5m
```

### 5.3 State the scheduler keeps

| Variable | Meaning | Set by | Cleared by |
|---|---|---|---|
| `g_openedToday` | blinds were opened today (by anything) | `openBlinds()` | daily refresh, reboot |
| `g_bedOpenAt` | time rule 1 fired; its window starts here | rule 1 | daily refresh, reboot |
| `g_manualAt` | time of the last button press or console command | button, console | daily refresh, reboot |
| `g_sunrise`, `g_sunset`, `g_middayClose`, `g_middayOpen` | today's times, local seconds since midnight | `calculateSunSchedule()` at boot and 2:00 daily | — |

All of these live in RAM. After a reboot they're empty. Rules 1′–4 only act
inside their fixed 5-minute windows, so a reboot doesn't move anything for them.
Rule 1 has no fixed window: a reboot later in the day, while nobody is in bed,
opens the bedroom blinds again.

### 5.4 Console overrides

| Variable | Meaning | Set by | Cleared by |
|---|---|---|---|
| `g_autoDisabled` | `checkTimeActions()` does nothing (no opens, closes, midday moves or bed polling); blinds stay where they are | `disable` | `enable` |
| `g_cancelOpenDate` | rule 1 and 1′ don't fire until noon on this local date (YYYYMMDD) | `cancel_next_open` | `restore_next_open`, or noon on that date |

`cancel_next_open` cancels scheduled opens from when it's typed until
`CANCEL_OPEN_UNTIL` (noon): typed before noon it covers this morning, typed
after noon it covers tomorrow morning (the usual case: type it the evening
before). Closes and the midday moves still run; rule 3 won't reopen window 3
because windows 1 & 2 stay closed. A bed open that would come after noon
isn't canceled.

`enable` and `restore_next_open` also set `g_manualAt`, so an action whose
window is open at that moment isn't enforced; the schedule picks up from its next action.

Both are saved in flash (NVS, `Preferences` namespace `schedule`), so they
survive a reboot or power cut. The button and the console's
`open`/`close`/`half` work regardless. The status line shows whichever
override is set.

---

## 6. RS485 protocol

Half duplex, 9600 baud, 8N1. The controller is the only master: actuators
speak only in reply. The `RS485_DE_RE` pin switches the transceiver to
transmit for the duration of each packet. Checksums are XOR of every byte
between START and the checksum.

| Packet | Bytes | Layout |
|---|---|---|
| Command (controller → actuator) | 5 | `AA` addr cmd checksum `55` |
| Config (controller → actuator) | 17 | `AA` addr `04` motion_length:f32 speed_open:f32 speed_close:f32 checksum `55` |
| Response (actuator → controller) | 6 | `AA` addr rsp data checksum `55` |

| Code | Name | Data in reply |
|---|---|---|
| `01` | `CMD_QUERY` | `RSP_STATE` (`80`): 1 open, 0 closed |
| `02` | `CMD_OPEN` | `RSP_COMMAND_ACK` (`83`), then `RSP_COMPLETE` (`81`) = 1 |
| `03` | `CMD_CLOSE` | `RSP_COMMAND_ACK`, then `RSP_COMPLETE` = 0 |
| `04` | `CMD_SET_CONFIG` | `RSP_CONFIG_ACK` (`82`) |
| `05` | `CMD_CLOSE_HALF` | `RSP_COMPLETE` only (no ack) |

One window opening, as `commandActuatorReliable()` sees it:

```mermaid
sequenceDiagram
  participant C as Controller
  participant A as Actuator n
  C->>A: SET_CONFIG (length, speeds)
  A-->>C: CONFIG_ACK
  Note over C: no ack in 200 ms? resend, up to 3 tries
  C->>A: OPEN
  A-->>C: COMMAND_ACK
  Note over C: no ack in 200 ms? resend, up to 3 tries
  Note over A: motor runs about 50 s<br/>actuator ignores the bus meanwhile
  A-->>C: COMPLETE (data 1 = open)
  Note over C: waits up to ~77 s for COMPLETE<br/>then records the window as open
```

The config is resent before every command because actuators boot with
defaults and don't store it.

---

## 7. Actuator firmware

[actuator.cpp](../src/actuator.cpp) is a small RS485 slave around one
`Blinds` object. Its loop resets a 15 s hardware watchdog, checks its own
button, and parses incoming bytes. When a full packet addressed to it
arrives with a good checksum, it acts and replies.

```mermaid
flowchart LR
  aloop["loop"] --> wdt["esp_task_wdt_reset"]
  aloop --> abtn["Button::update"] -->|"short press"| abuttonAction["buttonAction"] --> toggle["Blinds::toggle"]
  aloop -->|"packet for me, config"| handleConfigCommand
  aloop -->|"packet for me, command"| executeCommand
  handleConfigCommand --> setters["setMotionLength<br/>setMotorSpeedOpen/Close"]
  handleConfigCommand --> sendPacket
  executeCommand --> blindsAreClosed["Blinds::blindsAreClosed<br/>reads limit switch"]
  executeCommand --> sendPacket
  executeCommand --> bopen["Blinds::open"]
  executeCommand --> bclose["Blinds::close"]
  executeCommand --> bhalf["Blinds::closeHalfway"]
  toggle --> bopen
  toggle --> bclose
  bopen --> motorMove
  bclose --> motorMove
  bhalf --> motorMove
  motorMove --> motorEnable
  motorMove --> motorPosition --> fastsin["fast_sin_interp"]
  motorMove --> motorDisable
  motorMove --> wdt
```

### Motion

`Blinds::motorMove()` ([blinds.cpp:100](../src/blinds.cpp#L100)) drives the
BLDC open-loop: it steps an electrical angle at 5 kHz and writes three
sinusoidal PWM phases, ramping speed up at 600 RPM/s to the configured
maximum (450 RPM opening, 600 RPM closing) and scaling amplitude with speed.
It stops when any of these happens:

- it has turned `motion_length` turns (378 by default; half that for `closeHalfway`)
- closing, and the limit switch reads closed
- the motion timeout passes (1.1 × the time a full open should take: ~55 s)

There is **no position sensor and no "open" switch**. Opening is just
"turn 378 turns and hope". The only real feedback is the closed limit switch.

---

## 8. Timing and blocking

Nothing on either board is interrupt-driven or multitasked beyond the web
server; long operations block the loop.

| Operation | Blocks the controller loop for |
|---|---|
| One window moving | ~38 s closing, ~50 s opening; up to ~77 s if it never reports back |
| `openBlinds()` / `closeBlinds()` | the windows one after another: up to ~2.5 min |
| A window that doesn't answer | ~1–2 s per attempt (config and command retries) |
| `queryActuators()` | up to 600 ms if no one answers |
| Bed-sensor poll | up to ~1.5 s, more if `bedoccupancy.local` doesn't resolve |
| Daily NTP sync | up to 10 s |
| OTA upload | the whole upload (tens of seconds), then the controller reboots |

While the loop is blocked the button isn't read, the scheduler doesn't run,
and console commands wait in the queue.

---

## 9. Known behaviors and gotchas

- **The button is ignored while blinds are moving.** A press and release
  that both happen during a move are missed completely. A press still held
  when the move ends may register as a long press.
- **"Open" means "not on the closed limit switch".** A blind that stopped
  partway reports OPEN, so the controller won't try to open it again.
- **No internet at boot means no controller.** `setup()` retries WiFi, NTP and
  ip-api forever, and the button only works once `loop()` starts.
- **A move that runs past the actuator's timeout ends early.** The actuator
  stops at ~55 s and still reports COMPLETE, so a slow blind can end up
  partly open and be recorded as open.
- **The actuator is deaf while moving.** It doesn't read the bus during a
  move; queries for it time out and it shows as `?` in the status line.
  Packets for other actuators that pile up meanwhile are discarded.
- **Windows move one at a time,** in order 1, 2, 3. If one doesn't
  respond, the rest still get their commands.
- **All scheduler state is in RAM** (see 5.3) and resets on reboot.
- **Times are local seconds since midnight.** Nothing is scheduled near
  midnight, so day wrap-around isn't handled.
- The status line's "open" time is the sunrise + 30 (7:00 minimum) time used by
  the living room and the LED; the bedroom's real open time depends on the
  bed sensor.

## 10. Configuration reference

All in [config.h](../src/config.h).

| Constant | Value | Used for |
|---|---|---|
| `SUNRISE_ACTION_OFFSET` | 30 min | morning open: earliest bedroom open, living-room open time |
| `MIN_SUNRISE_ACTION_TIME` | 7:00 | living room/demo: never open earlier |
| `SUNSET_ACTION_OFFSET` | 30 min | evening close: sunset − 30 |
| `SCHEDULE_ACTION_WINDOW` | 5 min | length of every action window |
| `MIDDAY_CLOSE_AZIMUTH` / `MIDDAY_OPEN_AZIMUTH` | 150° / 175° | midday window-3 close / open |
| `BED_OPEN_DELAY` | 60 min | bedroom opens this long after getting up |
| `BED_POLL_INTERVAL_MS` | 10 s | bed-sensor poll rate |
| `BED_HTTP_TIMEOUT_MS` | 1.5 s | bed-sensor request timeout |
| `BED_MAX_READING_AGE` | 30 s | reject older bed readings |
| `DAILY_REFRESH_HOUR` | 2 | NTP re-sync and sun calculation |
| `TIMEZONE_POSIX` | US Pacific | local time and DST, applied onboard |
| `MOTION_LENGTH` | 378 turns | full travel |
| `MOTOR_SPEED_OPEN` / `_CLOSE` | 450 / 600 RPM | motor speeds |
| `RX_TIMEOUT` | 200 ms | wait for an ack or query reply |
| `COMMAND_RETRY_COUNT` | 3 | config/command resends |
| `BUTTON_DEBOUNCE_MS` / `SHORT_PRESS_MS` / `LONG_PRESS_MS` | 100 / 500 / 1000 ms | button timing |
| `STATUS_INTERVAL_MS` | 10 s | status line and actuator poll |
| `OTA_CONFIRM_MS` | 60 s | a new OTA firmware is marked good after running this long |
