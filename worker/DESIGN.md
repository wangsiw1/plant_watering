# ESP32-C3 pot plan watering system — Design & Notes

This document collects requirements, design decisions, implementation notes of software for the worker device of ESP32-C3 pot plant watering project.

Note: Hardware specifications other than ESP32 C3 is not in the scope.

## Overview

Goal: As a worker device, it will have a capacitive soil moisture sensor and a solenoid valve connected. The device will read soil sensor data and send to main device via Bluetooth broadcasting, active or deactive pump, or go to sleep following the command from main devic. 

### Details

- Hardware
  - Worker firmware supports multiple hardware targets selected at build time
  - `HW_V1_1POT_REV_A`
    - Pot count: 1
    - Valve activation pin: GPIO 1
    - Battery pin: GPIO 4
    - Soil moisture sensor reading pin: GPIO 3
  - `HW_V2_8POT_REV_A`
    - Pot count: 8
    - Multiplexed soil sensing, shift-register valve control, and separate battery enable/ADC pins
    - Soil multiplexer ADC input: GPIO5 (ADC2). Shutdown: GPIO4.
    - Requires the external 32.768 kHz RTC crystal
  - `HW_V2_8POT_REV_B`
    - Pot count: 8
    - Rev B swaps the soil multiplexer input and shutdown pins to avoid ADC2
      one-shot sampling. The multiplexer uses GPIO4 (ADC1), and shutdown uses GPIO5.
    - Requires the external 32.768 kHz RTC crystal
    - Planned valve selector for Rev B. The current firmware target uses the
      74HC595 for valve control.
      - Add a second 3.3 V 74HC4051 as a demultiplexer. Share `S0–S2` between
        both 4051s and wire each address to the same numbered sensor and valve.
        Keep `SOIL_EN` for sensor power and GPIO4 for the soil ADC input.
      - Drive the valve 4051's common terminal with active-high `VALVE_EN`.
        Tie `E` low to enable the addressed switch, and tie `VEE` to ground
        for single-supply operation. Add an external pull-down to `VALVE_EN`
        and retain a pull-down at each MOSFET driver input so disconnected
        outputs turn off. The 4051 routes the logic signal to the MOSFET
        drivers. The drivers switch the 5 V valve coils.
        [74HC4051 datasheet](https://www.ti.com/lit/ds/symlink/cd74hc4051.pdf)
      - Drive `VALVE_EN` low and allow the current driver to turn off before
        changing `S0–S2`. Settle the new address before asserting `VALVE_EN`.
        Keep valves off during soil scans, reset, and deep sleep. Verify shutoff
        on an MCU-only reset with the valve rail still powered.
      - Give the watering sequence exclusive use of the select lines. Defer new
        soil scans as soon as watering is pending, and let any in-progress scan
        finish before enabling the first valve. Keep `SOIL_EN` low and soil
        scanning paused through the entire sequence, including gaps between
        valves. Resume scanning after the last valve is off.
      - In a normal automatic cycle, the main probes before watering. The worker
        reports watering completion after the last valve, then sleeps on command.
        After waking for the next cycle, it completes a full scan before
        answering the next scheduled probe.
  - `HW_TARGET_16POT_REV_A`
    - Pot count: 16
    - Planned shared-select hardware based on the 8-pot Rev B design.
      - Use two 3.3 V CD74HC4067 16-channel multiplexers. Share four address
        lines, `S0–S3`. Address 0 selects sensor 1 and valve driver 1 on their
        respective multiplexers, through address 15 for sensor and valve 16.
        Connect the soil mux common terminal to an ADC1 input and keep `SOIL_EN`
        for sensor power. [CD74HC4067 datasheet](https://www.ti.com/lit/ds/symlink/cd74hc4067.pdf)
      - Tie `E` low on both multiplexers. Drive the valve mux common terminal
        with active-high `VALVE_EN` and add an external pull-down. Give each of
        the 16 MOSFET driver inputs its own pull-down. The valve mux routes the
        logic signal, and the valve power stage switches the coils and handles
        flyback.
      - Drive `VALVE_EN` low before changing `S0–S3`. Allow the current driver
        to turn off and the new address to settle before asserting `VALVE_EN`.
        Keep valves off during soil scans, reset, and deep sleep. Verify shutoff
        with the valve rail powered during an MCU-only reset.
      - Give watering exclusive use of the select lines. Defer new scans as
        soon as watering is pending and finish any scan in progress before
        opening the first valve. Hold `SOIL_EN` low and keep scans paused through
        the entire command, including gaps between valves. Resume scans after
        the final valve turns off. After waking for the next automatic cycle,
        complete a full scan before replying to the main controller's scheduled
        probe.

- Logics
  - Data sync interval
    - Cooldown timer until next data change between main and worker nodes
    - In auto mode, the worker enters deep sleep only after main sends a sleep command with the next delay
    - In manual mode, the worker does not sleep for this interval and instead stays awake if paired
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
      - Firmware version
  - Bluetooth
    - Broadcast with ACKs
    - Extended advertising is required
  - Workflow
    - Worker node
      - When not paired with a main node, advertise status periodically with target node Bluetooth MAC FF:FF:FF:FF:FF:FF
      - When paired and the main node is running manual mode, stay awake waiting for commands from that main node
      - When paired and the main node sends a sleep command, go to deep sleep, wake after the requested timer, and wait for the next probe
      - Monitor soil moisture sensor
    - Worker node connection procedure
      - Not exactly connection, but as long as main node is able to communicate with worker, mark it as connected
      - Worker node starts broadcasting data periodically after power up
      - Main node only proceeds after that worker MAC address is explicitly added to the configured list
      - The first accepted command teaches the worker which main-node MAC address to trust afterward
    - Device timing coordination procedure
      - This procedure only applies while the main node is in auto mode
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
      - In manual mode, the worker still responds to periodic probes from main, but does not expect a follow-up sleep command
    - The [automatic watering sequence](../main/DESIGN.md#automatic-watering-sequence)
      covers pump priming, worker valve commands, and completion reporting.
    - An awake, idle worker clears its pairing after five minutes without
      communication addressed to it and resumes unpaired status advertisements.
      This can happen while another worker is watering. The worker running a
      command keeps its pairing and restarts the five-minute timer when the
      command finishes. An idle worker
      learns the main MAC again from the next valid command addressed to it.

## Bluetooth Protocol

Main and worker firmware are a matched protocol pair. Extended advertising and AES-GCM
are mandatory; packets that cannot be authenticated are discarded.

The manufacturer-data envelope is:

- Company identifier: 2 bytes (`0xFFFF`).
- Target MAC: 6 bytes.
- Random boot session ID: 8 bytes, big-endian.
- Per-session sequence: 4 bytes, big-endian.
- AES-GCM encrypted body and 16-byte authentication tag.

The body begins with a message type followed by TLVs encoded as
`[field type][length][value]`. ACKs repeat the message ID in the envelope and are matched
with the advertiser MAC.

The IV is the first 12 bytes of:

`HMAC-SHA256(network_key, target_mac || session_id || sequence || "btiv")`

The target MAC, session ID, and sequence are also authenticated as GCM associated data.

Worker behavior:

- An unpaired status targets the broadcast MAC. Its ACK completes transmission without
  teaching the worker a main MAC.
- A valid command can establish the retained main MAC.
- The scan callback in `bluetooth_worker.cpp` hands decoded commands to
  `worker_commands.cpp`, which admits one command at a time and owns pairing,
  execution, and retry handling. A retried watering command can resend the stored
  completion mask without operating a valve again.
- `worker_reports.cpp` builds status and watering-completion replies. It caches
  the last probe snapshot by controller MAC and request ID. The status includes
  the original request ID and has its own packet ID for its ACK.
- The worker-control task finishes the water-command ACK before operating valves.
  `TYPE_EVENT_WATER_DONE` contains the completed mask and original water-command ID.
  Pairing remains active throughout valve operation and completion reporting.
- Sleep begins only after the sleep-command ACK advertisement is complete.
- With the current shift-register firmware, the periodic task attempts battery
  sampling and then scans all soil channels every five seconds while awake. The
  battery check skips sampling while a valve is active and during its recovery
  period. Soil scans can overlap watering. The task publishes readings in one
  protected snapshot, which the worker uses to answer probes.
- Status includes `FIELD_FW_VERSION` (`0x07`) as a big-endian `uint32`.

Worker OTA accepts upgrades and rollbacks at or above the build-defined
`FW_MIN_ALLOWED_VERSION`. It rejects the currently installed version and any package
below that floor before firmware image transfer begins.

`TYPE_CONFIG` remains reserved and unused. Both firmware projects compile the
packet codec, encryption, and radio transport from `shared/WateringBluetooth`.

## Hardware Build Variants

This worker firmware supports multiple hardware variants selected at compile time via a
single `HW_*` build flag. The flag determines pin mappings and the number of pots.

Examples:
- `HW_V1_1POT_REV_A` : original single-pot hardware (SOIL_PIN=3, VALVE_PIN=1)
- `HW_V2_8POT_REV_A` : 8-pot with multiplexer (3 select pins) + one shift-register chip
- `HW_V2_8POT_REV_B` : Rev B 8-pot hardware with the soil multiplexer on GPIO4
  (ADC1) and shutdown on GPIO5

The `HW_TARGET_16POT_REV_A` build flag reserves the 16-pot target. Its schematic,
GPIO assignments, and shared-select firmware implementation are pending.

## Valve reset and low-battery shutdown

- The first action in `app_main()` is to drive the valve outputs off using
  ESP-IDF GPIO calls. For shift-register boards this shifts and latches zero
  before the RTC check, NVS initialization, or Arduino startup.
- A low-battery result on a board with a shutdown output latches a shutdown
  state and keeps all valve outputs off while the sampler still owns the valve
  reservation. The reservation is released before the worker asserts the
  shutdown pin. If power remains present, the worker waits in a suspended task
  and continues to reject valve commands.
- The current shift-register PCB ties output enable low, so the previous output
  can persist from MCU reset until the application clears it. The planned
  shared-select revisions hold `VALVE_EN` low when its GPIO floats. Verify
  shutoff at the driver during an MCU-only reset with the valve rail powered.

## V2 RTC Clock Boot Gate

Both V2 8-pot workers require the external 32.768 kHz crystal as the RTC slow
clock. ESP-IDF requests that source with 3000 calibration cycles. The application
then clears the valve outputs and checks the source selected by ESP-IDF before
initializing NVS, Arduino, sensors, Bluetooth, or OTA.

- `SOC_RTC_SLOW_CLK_SRC_XTAL32K` passes the gate and normal startup continues.
- Any internal or invalid source fails the gate. GPIO8 is configured as the
  active-low onboard blue LED (low is on; high is off) and displays the RTC
  fault pattern below.
- A successful check produces no flash. The LED is explicitly turned off before
  startup continues, and `sensorBegin()` later takes ownership of GPIO8 as
  `MUX_SEL_PIN1`. No LED controller writes GPIO8 during normal operation; visible
  activity caused by multiplexer selection is incidental.

The RTC failure indication uses half-open intervals and is evaluated every 10 ms:

| Cycle interval | LED state |
|---|---|
| 0-100 ms | On |
| 100-200 ms | Off |
| 200-300 ms | On |
| 300-400 ms | Off |
| 400-500 ms | On |
| 500-2000 ms | Off |

This two-second cycle repeats 30 times, for exactly 60 seconds of fault
indication. The LED is then turned off and the worker enters timer-only deep sleep
for five seconds. Deep-sleep wake runs ESP-IDF clock initialization again, which
re-enables and calibrates the external crystal. A recovered crystal permits normal
startup; a continuing failure starts another indication and recovery cycle. The
fallback clock may make the five-second recovery interval imprecise, which is
acceptable for this retry.

Deep-sleep recovery retains the worker's `RTC_DATA_ATTR` main-device MAC and last
command ID. The XTAL32K watchdog is configured with a timeout value of 200 and
automatic backup-clock switching, so a crystal failure during deep sleep switches
RTC timing to the RC-derived backup and allows the timer wakeup to continue. No
runtime callback or fault task is installed: if the worker is awake when a failure
occurs, it may continue temporarily on the backup clock until its next deep-sleep
wake or reset.



