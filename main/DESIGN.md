# ESP32-C3 pot plan watering system — Design & Notes

This document collects requirements, design decisions, implementation notes of software for the main device of ESP32-C3 pot plant watering project.

Note: Hardware specifications other than ESP32 C3 is not in the scope.

## Overview

The main device reads a non-contact capacitive tank-level sensor and collects soil readings from workers over Bluetooth. During automatic watering it starts and primes the pump before commanding worker valves. It also hosts the web UI for status and configuration.

- WiFi (WiFiProvisioner)
- mDNS
- OTA (ArduinoOTA, Async?)
- Wireless data reading and command sending (Bluetooth broadcast? No wifi channel issue, but range? packet loss?)
- HTTP server with a small web UI for worker device add/remove, settings, info, etc.
- Settings persistence across reboots
- Manual actions via the UI

## Functionalities

- Setup mDNS for easier web page access
- With WiFiProvisioner, let users connect to the on board WiFi first to select WiFi router to connect to. So that users can access web page directly through exsiting router without needing to change WiFi all the time.
- Bluetooth keeps listening the broadcast data and broadcasts commands when required. 
- ArduinoOTA for OTA. (Firmware image integrity check and rollback on fail need to be checked)
- Web page:
  - Show digital data from sensor
  - Last pump activation time
  - Set water pump activation time during the day
  - Cooldown after previous watering, no watering during this period, wait for water to go into soil
  - Manual pump activation
  - Enable/disable audo watering function based on schedule and soild moisture
  - Apply and save all inputs
  - Add worker node using Bluetooth MAC address
  - List of added worker nodes grouped by worker device, each worker shows:
    - Battery level, last sync time, and RSSI
    - Worker name input
    - For each pot on that worker: soil moisture, last watering time, threshold, watering duration, pot name, and manual watering button

### Details

- mDNS
  - Default settings
  - Domain name: plant-watering-\<WIFI_MAC_LAST_6_HEX\>.local
  - Initialize once and follow WiFi/IP events across reconnects; retry only if
    initial mDNS setup failed

- WiFiProvisioner
  - Default settings
  - On an eligible crash recovery with saved credentials, a connection timeout
    skips blocking provisioning so automation can boot offline and WiFi can
    reconnect in the background
  - All other failed startup connections retain the blocking provisioning flow

- ArduinoOTA
  - Main and worker OTA uploads and worker deployment require auto mode to be
    turned off first
  - Reject enabling auto mode while an OTA operation is active
  - Main and worker builds define a nonzero `FW_MIN_ALLOWED_VERSION` no greater
    than their own `FW_VERSION`
  - Reject packages below that role-specific minimum and reject reinstalling
    the currently running version; allow upgrades and rollbacks down to the floor

- Auto mode recovery
  - Keep the armed intent in validated RTC no-init memory, not NVS
  - Resume only after panic, interrupt-watchdog, task-watchdog, or other
    watchdog resets and only after normal startup initialization completes
  - Power-on, brownout, external, software/OTA, deep-sleep, SDIO, and unknown
    reset reasons always start in manual mode

- Web UI (Minimum style while easy to view)
  - Each input below has a tooltip explain the usage 
  - Title/header ("Plant Watering (\<name\>)", name is \<WIFI_MAC_LAST_6_HEX\> by default)
  - Name input (255 char max, empty by default. If non-empty, replace name in title)
  - Current time (hour:minute), and input to set manually
  - Tank status uses the reported voltage. The UI shows High above 2,800 mV,
    Low below 10 mV, and Not Connected from 10 through 2,800 mV.
  - Time range input of watering activation: 24-hour start and end
  - Interval of data sync input (seconds with hardcoded min/max)
  - Button to manually activate pump
  - Button to apply all changes
  - Major button to start auto watering
  - ID (12 hex digits of Bluetooth MAC address, upper or lower cases) input and add button to add worker node to list
  - Major button to apply changes to inputs
  - List of added worker nodes grouped by worker device:
    - Worker header shows MAC address, battery percentage, last sync time, and RSSI
    - Worker name input
    - Remove button removes the whole worker device from the list
    - Each pot row shows soil moisture data, persistent last automatic watering time, threshold, watering duration, watering interval, and a manual watering button
    - Pot name and worker name are stored in fixed 65-byte buffers, so the web UI clamps names to 64 UTF-8 bytes total, which is about 64 ASCII characters or about 16 4-byte emoji/CJK characters
  - Callapsed log list and system health info

- Hardware
  - Main firmware supports multiple hardware targets selected at build time
  - Main-device status LED
    - GPIO 8, active-low, onboard single-color blue LED
    - Driven by LEDC channel 0 at 5 kHz with 8-bit PWM resolution
    - The status controller updates every 20 ms in an independent low-priority
      FreeRTOS task, including while WiFi provisioning blocks the main setup
      flow
    - Display priority is logical and independent of FreeRTOS task priority:
      OTA update, low water tank, WiFi, watering, worker synchronization, then
      normal/idle
    - Main or worker OTA: 100 ms on and 100 ms off continuously (5 flashes per
      second)
    - Low tank (at or below 2800 mV): 500 ms on and 500 ms off continuously
      (1 flashes per second)
    - WiFi provisioning, initial connection, or reconnection: cosine-eased
      breathing over 2 seconds, from 10% PWM brightness at 0 ms to 70% at
      1000 ms and back to 10% at 2000 ms
    - WiFi connected: one 250 ms full-brightness confirmation flash, then off
      or the next applicable lower-priority state
    - Watering or manual pump active: three 100 ms flashes separated by 100 ms off,
      followed by 1500 ms off; repeat every 2 seconds
    - Worker synchronization: two 100 ms flashes separated by 100 ms off,
      followed by 1700 ms off; repeat every 2 seconds
    - Normal/idle: off
    - Pattern intervals are half-open and a newly selected highest-priority
      pattern restarts at its first phase
  - `HW_TARGET_V1_REV_A`
    - Pump activation pin: GPIO 1
    - Water tank level sensor reading pin: GPIO 3
  - `HW_TARGET_V2_REV_A`
    - Pump activation pin: GPIO 3
    - Water tank level sensor reading pin: GPIO 4
  - Tank-level ADC
    - The firmware reads millivolts at 11 dB attenuation. The 2,800 mV
      threshold was selected from measurements on the existing tank sensor
      and controller hardware.
    - Once initialized, the firmware treats readings at or below 2,800 mV as
      low for automatic watering. Manual pump operation requires an initialized
      reading above 2,800 mV.

- Logics
  - Time
    - 24-Hour, minute level (HH:mm)
    - Input by user via web UI
    - Local-first operation: NTP is optional and manual HH:mm input must work on a network without Internet access
    - Keep a hidden epoch day so multi-day watering intervals can be measured while only HH:mm is exposed to the user
    - Restore the later sane value from retained system time or the saved checkpoint; otherwise start at 2000-01-01 00:00 UTC as a usable default clock
    - Advance time from the 64-bit monotonic ESP timer and accept that elapsed time while fully powered off may be lost
    - Checkpoint approximate time every six hours and before an intentional main-controller OTA reboot
    - NTP synchronization is asynchronous and attempted at startup, after WiFi reconnect, after reset while connected, or by explicit user request; failure never invalidates the current clock
    - Preserve elapsed time since each pot's last automatic watering when manual or NTP correction changes the hidden epoch
    - Use this current time for watering time range when auto watering is enabled
  - Wifi
    - If WiFiProvisioner could not connect to any Wifi, setup on board Wifi, allow users connecting to ESP32 C3's AP and access HTTP server through default IP/mDNS
  - Watering
    - With major button switching between manual and auto, manual by default
    - Manual mode
      - The web handler requests a start or stop from the pump control task.
        That task owns the pump GPIO and manual deadline. The tank sampler
        requests a stop when the reading falls to or below the threshold.
      - The valve button queues a worker valve command that runs independently
        of the manual pump.
    - Auto mode
      - Disable pump activation button
      - Disable valve activation button
      - Only activate if water tank level is not low
      - Check the active time range before starting the pump and before sending each worker a watering command
      - Only activate a pot after that pot's watering interval
      - Only activate a pot if its reported soil moisture is above its threshold
      - Soil sensor ADC value increases as the soil gets drier
  - Watering interval
    - Per-pot cooldown timer that prevents that pot from automatic watering
    - Starts at the end of the last automatic cycle in which the worker confirmed watering that pot
    - Manual watering does not reset the automatic cooldown
    - Pots are evaluated only on data sync cycles, so the effective interval is also limited by the data sync interval
    - Minimum: 60 seconds
    - Maximum: 2,419,200 seconds (28 days)
    - Default: 3600 seconds (1 hour)
  - Data sync interval
    - Cooldown timer until next data change between main and worker nodes
    - In auto mode, after each sync/watering cycle main sends the next sleep delay and workers go to deep sleep for this interval
    - In manual mode, main does not send sleep commands, so paired workers stay awake waiting for commands and unpaired workers keep advertising periodically
    - Minimum: 60 seconds
    - Maximum: 2,419,200 seconds (28 days)
    - Default: 3600 seconds (1 hour)
  - Data sync
    - TLV format
    - Main to worker
      - Bluetooth MAC address of target worker
      - Duration until next data sync
    - Worker to main
      - Bluetooth MAC address of main node
      - Soil moisture
      - Battery level
  - Bluetooth
    - Broadcast with ACKs
    - Extended advertising is required
  - Workflow
    - Main node
      - Always on
      - Host HTTP server
      - Monitor water tank level sensor
      - Only accepts status updates from worker MAC addresses that have already been added in the web UI
      - Maintain time
      - In manual mode, probe configured workers about every 30 seconds and do not send sleep commands afterward
      - In auto mode, probe workers on the configured data sync interval, evaluate watering, then send sleep commands for the next cycle
    - Worker node
      - When not paired with a main node, advertise status periodically with target node Bluetooth MAC FF:FF:FF:FF:FF:FF
      - When paired and main auto mode is off, stay awake waiting for commands from main
      - When paired and main sends a sleep command, go to deep sleep until the requested timer expires, then wake and wait for the next probe
      - Monitor soil moisture sensor
    - Worker node connection procedure
      - Not exactly connection, but as long as main node is able to communicate with a configured worker, mark it as connected
      - Worker node starts broadcasting data periodically after power up
      - Main node ignores worker status messages until that worker MAC address is added to the list
      - The first accepted command teaches the worker the main node MAC address
      - If Bluetooth MAC address of worker node is added to list in main node, main node should proceed to standard device timing coordination
    - Device timing coordination procedure
      - This procedure only runs in auto mode
      - Main node calculates next data sync time
      - With calculated delay time for each worker node, all worker should wake up around similar time
      - After watering procedure done, main node should calculate new time and send to workers, then workers go to sleep
        1. Main node broadcasts sleep time to the worker one by one
        2. Worker broadcasts ACK
        3. Worker go to sleep
    - Data sync procedure
      - In auto mode, after data sync interval plus extra small delay, assuming all worker nodes wake up, for each worker in the worker list:
        1. Main node broadcasts probe to the worker
        2. Worker listens and broadcasts data
        3. Main node broadcasts ACK
      - In manual mode, main still probes configured workers periodically, but skips the later sleep-coordination step
    - Watering follows the [automatic watering sequence](#automatic-watering-sequence).
    - A missed probe leaves the worker's last reported status and check-in time
      available in the web UI.

## Automatic watering sequence

1. When an automatic sync is due, the controller waits 10 seconds for workers
   to wake, probes them, and checks the clock and daily watering window. It
   selects workers with status received during the cycle and firmware version
   6 or newer. A pot qualifies when its sensor is usable, its corrected soil
   reading exceeds its threshold, and its cooldown has elapsed.
2. With at least one qualifying pot and a safe tank reading, the pump control
   task turns the pump on. The worker scheduling task waits for the configured
   pre-run (0–30 seconds, default 1) before sending the first water command.
   The pump runs continuously as the controller switches between workers.
3. The controller checks the daily window before sending each worker its water
   command. A worker that received its command before the window closed finishes
   all selected pots. It completes its ACK advertisement, opens one valve at a
   time in pot order, then sends `TYPE_EVENT_WATER_DONE`. The controller accepts
   completion when the worker MAC, pot mask, and original request ID match.
4. The controller allows two retries with the same request ID and waits 700 ms
   for an ACK after each advertisement. Once any advertisement has started, it
   waits for completion even if the ACK is lost. The deadline is the last
   transmission start plus the sum of that worker's pot durations and five
   seconds. After a timeout the controller can move on to the next eligible worker.
5. When watering finishes, the controller stops the pump, updates cooldowns for
   confirmed pots using the end time, and sends each worker its sleep interval.
   Automatic cycles that skip watering also send sleep commands.

Switching Auto Mode off cancels the current cycle. The pump control task stops
the pump independently of Bluetooth and the web request confirms the change
after shutoff. Switching Auto back on starts a fresh cycle. The sender checks
the mode generation before starting or retrying automatic probe, water, and
sleep advertisements. A worker that already received a water command finishes
its valve timers locally. A worker that already received a sleep command wakes
on its timer. A completion received after cancellation is discarded.

A low tank reading also stops the pump independently of Bluetooth and ends
watering for that cycle. The tank sampler normally checks once per second.
With Auto Mode still enabled, the controller can send workers to sleep afterward.

## Logging

With only very limited on-board memory and storage on ESP32 C3, long-time info level logging is challenging. For now only log warning level with date, time and minimum info:

- Sensor data history
  - Find water tank level is low
  - ...
- System health log
  - Find worker node disconnected
  - ...

## Security & privacy notes

The system is designed to run within a home LAN, not exposed to internet directly, and not using private information. The level of security requirement is considered low, but following points can be considered to be implemented:

- Web UI authentication (password, use "watering" as default for now, there is no physic button to reset in case password is changed and forgotten)
- Secured OTA update (ArduinoOTA supports username and password, use "admin" and "watering" for same reason)
- Bluetooth data encryption (unlikely unless easy to do)

## Edge cases & limitations

- There is no pump health info(not connected, broken, etc.)
- Very limited on-board memory and storage

## Next improvements (suggested tasks)

TBD

## Bluetooth Protocol

The main and worker firmware must be deployed as a matched pair. The protocol requires
BLE extended advertising; there is no legacy-advertising or plaintext fallback.

### Envelope

- Company identifier: 2 bytes, `0xFFFF` for this project.
- Target MAC: 6 bytes, or `FF:FF:FF:FF:FF:FF` for an unpaired status broadcast.
- Session ID: 8-byte big-endian random value generated at every boot.
- Sequence: 4-byte big-endian counter, nonzero and unique within the boot session.
- Encrypted body: AES-GCM ciphertext followed by a 16-byte authentication tag.

The authenticated body starts with one message-type byte. Remaining values use TLV
fields encoded as `[field type:1][length:1][value:length]`; integers are big-endian.

### Messages

- `0x20 TYPE_ACK`: no TLV fields. It repeats the acknowledged session and sequence.
- `0x30 TYPE_CMD_PROBE`: no TLV fields.
- `0x31 TYPE_CMD_SLEEP`: `FIELD_SLEEP_SEC` as one `uint32`.
- `0x32 TYPE_CMD_WATER`: `FIELD_POT_MASK` plus `FIELD_DURATION_LIST`.
- `0x40 TYPE_STATUS`: battery, pot count, the ordered `uint16` soil list, and
  optional `FIELD_FW_VERSION` (`0x07`) as one `uint32`. Main treats a missing
  version from legacy workers as unknown and keeps it only in runtime memory.
- `0x41 TYPE_CONFIG`: reserved placeholder; it is not currently transmitted.
- `0x42 TYPE_EVENT_WATER_DONE` carries the completed pot mask and the water request ID.
- `0x43 TYPE_EVENT_OTA_READY` carries the OTA prepare request ID in the connectable GATT advertisement.
- `FIELD_REQUEST_ID` (`0x08`) is a 12-byte big-endian session ID and sequence. It is
  also included in status sent in response to a probe. A response retains its own packet ID.

ACK matching uses source MAC, session ID, and sequence. For an unpaired broadcast status,
the first authenticated ACK with the matching message ID completes the transaction but
does not pair the worker.

### Encryption

AES-GCM uses the target MAC, session ID, and sequence as authenticated header data.
The 12-byte IV is the first 12 bytes of:

`HMAC-SHA256(network_key, target_mac || session_id || sequence || "btiv")`

Decryption failure rejects the packet. The current compiled network key is a development
placeholder and must be provisioned securely for a production deployment.

### Runtime Flow

- One sender task owns routine advertising. The dedicated ACK queue coalesces repeated
  reports while an ACK is queued or on air. A matching reply ends the request burst early.
- Main probes configured workers once before retrying any worker that failed to report status.
  A status with the current probe ID completes the exchange. Legacy probe ACK and status
  packets are also understood during a firmware update.
- Update workers to firmware 6 or later before enabling watering from main
  firmware 7 or later. See the [automatic watering sequence](#automatic-watering-sequence)
  for command timing and completion matching.
- Sleep commands are transactional. A worker enters deep sleep only after its ACK
  advertisement has completed.

## Intentional Placeholders

- `TYPE_CONFIG`, heap monitoring, and the incomplete 16-pot hardware target remain.
- Main and worker share the packet codec, encryption, and radio transport in
  `shared/WateringBluetooth`. Each firmware owns its incoming message handling.

