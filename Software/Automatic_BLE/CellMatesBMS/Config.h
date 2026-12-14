#pragma once
#include <stdint.h>

namespace cfg {
constexpr const char *BUILD_ID = "2026-12-03-automatic-verified-voltage";
constexpr uint8_t BQ_ADDRESS = 0x18; // BQ7692006: no CRC.
constexpr float SHUNT_OHMS = 0.001f;
// Original board convention: discharge produces negative SRP-SRN counts.
// Must be verified with a known load before unattended use.
constexpr float DISCHARGE_SIGN = -1.0f;
constexpr float CURRENT_OFFSET_COUNTS = 0.0f; // Never auto-zero a connected pack.
constexpr float CAPACITY_MAH = 3000.0f;
constexpr float UV = 2.80f, UV_RECOVER = 3.00f, SEVERE_UV = 2.00f;
constexpr float OV = 4.20f, OV_RECOVER = 4.10f;
constexpr float MAX_DISCHARGE_A = 5.5f, MAX_CHARGE_A = 1.5f;
constexpr float CHARGE_MIN_C = 0, CHARGE_MAX_C = 45;
constexpr float DISCHARGE_MIN_C = -10, DISCHARGE_MAX_C = 55;
constexpr float TEMP_HYSTERESIS_C = 3;
constexpr uint32_t RECOVERY_MS = 10000, STARTUP_MS = 5000;
constexpr uint32_t POLL_MS = 100, ANALOG_MS = 250, STALE_MS = 1200;
constexpr uint32_t CONTROL_GAP_MS = 400;
constexpr uint32_t TRIP_WINDOW_MS = 600000;
constexpr float BALANCE_MIN_V = 3.60f, BALANCE_MAX_V = 4.20f;
constexpr float BALANCE_START_V = 0.030f, BALANCE_STOP_V = 0.015f;
constexpr float BALANCE_MIN_C = 10, BALANCE_MAX_C = 40;
constexpr float REST_A = 0.10f;
// Continuous host enable, not MCU-generated PWM. BQ76920 internally schedules
// ~70% balancing duty in each 250 ms conversion cycle with ADC_EN enabled.
// Balancing path: two 100 ohm / 0.25 W input resistors per selected path, internal switch;
// see docs/BALANCING.md for calculations and remaining bench checks.
constexpr uint32_t REST_MS = 10000, BALANCE_PREPARE_MS = 5000;
// Exit only: allow two nominal BQ conversion cycles before restoring pack FETs.
// There is no periodic timeout or rest cycle during an eligible balance session.
constexpr uint32_t BALANCE_EXIT_MS = 500;
// Provisional until installed probes are identified. The schematic lists J4 with
// a Semitec probe; the pasted handoff does not confirm its installed part/beta.
constexpr float NTC_BETA[4] = {3950,3950,3950,3950};
constexpr float NTC_R25[4] = {10000,10000,10000,10000};
constexpr float NTC_PULLUP[4] = {10000,10000,10000,10000};
constexpr float NTC_OFFSET_C[4] = {0,0,0,0};
constexpr bool ENABLE_BLE = true;
// Per-cell SOC uses the 30Q voltage curve; no calibrated-current flag needed.
constexpr uint32_t WATCHDOG_MS = 4000;
// Optional startup only, with verified OFF outputs. Runtime WDT stays 4 seconds.
constexpr uint32_t STARTUP_GUARD_MS = 15000, STARTUP_KICK_US = 250000;
}
