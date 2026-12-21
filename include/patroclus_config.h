#ifndef PATROCLUS_CONFIG_H
#define PATROCLUS_CONFIG_H
#if __has_include("secrets.h")
#include "secrets.h"
#endif

// ============================================================================
// Shared configuration.
//
// This header holds only cross-instance concerns: hardware pins, the CAN protocol,
// networking, timing, and feature toggles. Per-instance identity and the physical->
// virtual meter mapping are composed by each app (src/apps/<name>/app.cpp) through the
// Runtime API - see lib/PatroclusRuntime.
// ============================================================================

// ============================================================================
// WiFi Configuration
// Override via build flags: -DWIFI_SSID=\"...\" -DWIFI_PASS=\"...\"
// ============================================================================
#ifndef WIFI_SSID
#define WIFI_SSID "your_ssid"
#endif
#ifndef WIFI_PASS
#define WIFI_PASS "your_password"
#endif

// ============================================================================
// MQTT Configuration (Victron GX Device)
// ============================================================================
#ifndef MQTT_SERVER
#define MQTT_SERVER "cerberus.local"
#endif
#define MQTT_PORT 8883
#define MQTT_USE_TLS 1

#ifndef MQTT_USER
#define MQTT_USER "victron"
#endif
#ifndef MQTT_PASS
#define MQTT_PASS ""
#endif

// ============================================================================
// Device Identity
// ============================================================================
// The client id (MQTT client / mDNS host / OTA target / topic prefix) is set per
// instance by the app via Runtime::setIdentity(); this is only the fallback for an
// app that never calls it.
#define CLIENT_ID_DEFAULT "patroclus"
#define DEVICE_VERSION "v0.8.0"

// ============================================================================
// HTTP OTA Configuration
// ============================================================================
#define ENABLE_HTTP_OTA 1
#define HTTP_OTA_PORT 8080

// ============================================================================
// CAN / TWAI Configuration
// ============================================================================

// Pin assignments (XIAO ESP32-S3). CAN sits on D0/D1 (GPIO1/GPIO2), matching the
// single-wire tap in the README. Deliberately NOT the TX/RX header pins (GPIO43/44,
// silkscreen D6/D7): those are UART0, so the boot-ROM console + IDF error logging fight
// the CAN line and hang the TWAI driver (interrupt-WDT panic) on a busy bus.
// Overridable via -D build flags for a board wired differently.
#ifndef CAN_RX_PIN
#define CAN_RX_PIN GPIO_NUM_2    // D1 - reads the shared bus (RX, bus-direct)
#endif
#ifndef CAN_TX_PIN
#define CAN_TX_PIN GPIO_NUM_1    // D0 - drives the bus through its diode (active-mode ACK)
#endif

// CAN bus speed - VE.CAN uses 250 kbps
#define CAN_BITRATE 250000

// TWAI RX queue depth (frames). See CanMeter::begin() for why it is this deep.
// FreeRTOS priority of the CAN decode task (Arduino loop runs at 1 on core 1).
// Publish coalescing (see lib/PatroclusRuntime/src/Coalescer.h): a key goes out only on a
// change past its deadband, a valid<->null switch, or after COALESCE_REFRESH_MS unsent.
#ifndef COALESCE_REFRESH_MS
#define COALESCE_REFRESH_MS   30000   // periodic full refresh (bounds a lost QoS-0 write)
#endif
#define COALESCE_POWER_W      5.0f    // power deadband floor, W ...
#define COALESCE_POWER_REL    0.01f   // ... or 1 % of the last sent value, whichever is larger
#define COALESCE_VOLTS        0.2f
#define COALESCE_AMPS         0.05f
#define COALESCE_MAX_KEYS     24      // per meter / per target service

#ifndef CAN_TASK_PRIORITY
#define CAN_TASK_PRIORITY 5
#endif

#ifndef CAN_RX_QUEUE_LEN
#define CAN_RX_QUEUE_LEN 256
#endif

// Operating mode
// LISTEN_ONLY: Passive sniffing, no ACKs (use when GX is on bus)
// ACTIVE: Full CAN participation with ACKs (use for bench testing)
#ifndef CAN_ACTIVE_MODE
#define CAN_ACTIVE_MODE 1           // 0 = listen-only, 1 = active
#endif

// ============================================================================
// CAN Message IDs - VE.CAN Energy Meter Format
// ============================================================================
// 29-bit extended IDs, listed WITHOUT the source address (low byte). The ESP32 sits
// alone on the meter's own CAN bus, so the SA carries no information - and the meter
// re-claims it on its own (patroclus01's moved 0x40 -> 0x41, 2026-12-21, and every phase
// went stale). Frames are matched as (id & CAN_ID_SA_MASK).
#define CAN_ID_SA_MASK       0x1FFFFF00

// Per-phase voltage/frequency messages (0x19F30xxx)
// Format: [seq_lo][seq_hi][val1_lo][val1_hi][val2_b0][val2_b1][val2_b2][val2_b3]
// val1 = Voltage × 10, val2 bytes 6-7 = Frequency × 10
#define CAN_ID_L1_VOLTAGE    0x19F30300
#define CAN_ID_L2_VOLTAGE    0x19F30400
#define CAN_ID_L3_VOLTAGE    0x19F30500

// Per-phase current/power messages (0x19F30xxx)
// val1 = Current × 10, val2 = signed power in Watts
#define CAN_ID_L1_POWER      0x19F30000
#define CAN_ID_L2_POWER      0x19F30100
#define CAN_ID_L3_POWER      0x19F30200

// Register messages: Victron proprietary PGN 0xEF00, broadcast.
// Format: [mfr 0x66 0x99][register 16-bit LE][value 32-bit LE]
// Bytes 0-1 are Victron's manufacturer header (0x9966 = code 358, marine), NOT a
// sequence; the register is 16 bits. Matching on the low byte alone is what made the
// old "0x50 energy" field read L1 voltage (0x2250) - it wandered up and down by tens
// of Wh, which looked like a counter running backwards.
#define CAN_ID_REGISTER      0x1CEFFF00

// Register map, from captures 2026-11-21 (patroclus01, split-phase shore):
//   0x2191  import energy, 10 Wh/count - one count per 36.8 s at a steady 974 W
//           = 9.96 Wh; monotonic. The only energy counter seen.
//   0x2250-0x2254  L1 block: volts x100, ?, ?, ?, Hz x100
//   0x2255-0x2259  L2 block: volts x100, three ~W-scale values, Hz x100
//   0x225A-0x225E  L3 block (unconnected: ~1.5 V, zeros), Hz x100
//   0x2209, 0x2234, 0x2238 (Hz x100), 0xEDDA (always 0) - unidentified.
#define REG_ENERGY_FORWARD   0x2191
#define REG_ENERGY_SCALE_KWH 0.01f   // kWh per count

// ============================================================================
// Timing Configuration (milliseconds)
// ============================================================================
#define PUBLISH_INTERVAL_MS     500        // Publish to MQTT every 500 ms
#define HEARTBEAT_INTERVAL_MS   60000       // Keepalive every 60 seconds
#define CAN_TIMEOUT_MS          5000        // No CAN data = stale

// Connection timeouts
#define WIFI_CONNECT_TIMEOUT_MS     30000
#define MQTT_CONNECT_TIMEOUT_MS     10000
#define REGISTRATION_TIMEOUT_MS     10000

// Reconnection delays
#define WIFI_RECONNECT_DELAY_MS     5000
#define MQTT_RECONNECT_DELAY_MS     2000

// Remote CAN capture
#define CAN_CAPTURE_BUFFER_SIZE     64      // Max frames to buffer for MQTT publish
#define CAN_CAPTURE_INTERVAL_MS     100     // Publish captured frames every N ms

// Generator handoff (a transfer-switched inlet meter -> the running genset's AC paths).
// When a generator runs, the AC transfer switch feeds its output through the same inlet
// the grid meter measures, so that reading is really the generator's output. Reporting
// it on the grid meter AND a genset service double-counts it in systemcalc, so while a
// genset runs we mirror the inlet reading onto hypnos's genset AC paths and zero the
// grid meter (exactly one service reports the power). See enableGensetHandoff().
#define GENSET_RUNNING_STATUSCODE   8       // Venus genset /StatusCode 8 = Running
#define GENSET_KEEPALIVE_MS         25000   // keep the GX pushing N/ genset topics (<60s)
#define GENSET_REPUBLISH_EVERY      10      // every Nth keepalive forces a full republish

// Gate the handoff on the ACTUAL transfer, not just genset run-state. StatusCode==Running
// leads the physical transfer switch (it flops a beat later, and hypnos's AcInputSelector
// deliberately ignores run-state as the trigger for that reason). hypnos publishes the
// detected source on the vebus service as Ac/ActiveIn/ActiveInput; we follow it and only
// hand the inlet to the genset once the inverter confirms the input is the generator.
//   REQUIRE_TRANSFER 1 = gate on ActiveInput==GENSET; 0 = legacy StatusCode-only (A/B).
//   FALLBACK_MS >0 = engage anyway that long after Running if the transfer never confirms
//     (safe-hybrid); 0 = strict, never engage without confirmation (a genset that the
//     inverter can't see never takes the inlet - the mislabel-as-grid is the visible tell).
#define GENSET_HANDOFF_REQUIRE_TRANSFER 1
#define GENSET_HANDOFF_FALLBACK_MS      0
#define VEBUS_ACTIVEINPUT_GENSET        1   // hypnos active_input::AC_IN_2 (0=shore, 240=none)
#define GENSET_TRANSFER_NOTICE_MS       8000 // one-shot "running but transfer unconfirmed" log

// ============================================================================
// Hardware Configuration (XIAO ESP32-S3)
// ============================================================================
#define LED_PIN LED_BUILTIN
#define LED_ON LOW                  // Active low on XIAO
#define LED_OFF HIGH

// ============================================================================
// Feature Toggles
// ============================================================================
#define ENABLE_SERIAL_DEBUG     1
#define ENABLE_LED_STATUS       1
#define ENABLE_CAN_DUMP         1   // Enable CANDUMP serial command

#define SERIAL_BAUD 115200

// ============================================================================
// Debug Logging
// ============================================================================
#if ENABLE_SERIAL_DEBUG
    #define DEBUG_PRINT(x) Serial.print(x)
    #define DEBUG_PRINTLN(x) Serial.println(x)
    #define DEBUG_PRINTF(...) Serial.printf(__VA_ARGS__)
#else
    #define DEBUG_PRINT(x)
    #define DEBUG_PRINTLN(x)
    #define DEBUG_PRINTF(...)
#endif

#endif // PATROCLUS_CONFIG_H
