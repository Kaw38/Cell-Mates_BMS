/* Bluetooth monitoring edition. Install ArduinoBLE by Arduino.
   Based on your uploaded 2026-10-20 bench console.
   Upload selects this bench firmware; existing protections/commands retained.
   Four Fahrenheit temperatures + session SOC. Verify thermistor beta/capacity.
   Not tested on physical hardware. */
/*
 Cell Mates 5S BENCH console -- Nano 33 BLE Rev2 / BQ7692006 / 1 milliohm.
 Serial Monitor: 115200 baud; type one key and Send (newline ignored).
 BENCH TEST FIRMWARE, not complete battery/charger management firmware.
 Uses Wire and ArduinoBLE. Bluetooth is monitoring only.
 BQ7692006: fixed 7-bit address 0x18, NO CRC. Do not change to 0x08.

 SUPPLY + -> BATT+; SUPPLY - -> BATT- (upstream of shunt).
 LOAD + -> PACK+; LOAD - -> PACK- (downstream of shunt AND FETs).
 Valid C0-C5 taps still required; resistor ladder across SAME supply is OK.
 Start 18 V / 0.2 A limit. Balancing remains OFF with resistor ladder.
 Do not parallel a separate powered simulator with the supply.
 Prevent USB/earth/load grounds from bypassing shunt/FETs.
 Never deliberately short the output; use a controlled load.

 Keys: b highest-cell 30s balance pulse/toggle OFF; B balance OFF; h help; r read; l live toggle; e both ON; x both OFF;
 d DSG ON; D DSG OFF; c CHG ON; C CHG OFF;
 f clear fault latches with both OFF (does NOT re-enable);
 z zero current with load physically disconnected (16 fresh samples);
 u undo zero; p dump registers; i reinitialize with both OFF.
 Commands are case-sensitive. With back-to-back FETs, use e for normal load
 testing: a single FET ON can conduct via the other FET's body diode.

 Features: verified writes, atomic current reads, trimmed voltage conversion,
 current freshness checks, latched software stop, NO automatic restart.
 Hardware trips: OCD ~8 A/8 ms, SCD ~22 A/70 us with 1 milliohm.
 Software stop: |I| > 5.5 A; not a fast short-circuit protection.
 Cell OV ~4.20 V, UV ~2.80 V, hardware delays 1 second each.
 Bench-only software UV confirmation: 500 ms continuously below 2.80 V,
 tracked separately for each cell. Recovery >=2.80 V resets that cell timer.
 OV >4.20 V and severe UV <2.00 V still stop on first observed sample.
 No blocking delay and no blanking interval after FET enable.
 All four temperatures in Fahrenheit; no temperature protection provided.
 BQ fault or communication error attempts both OFF. I2C failure cannot
 guarantee shutdown. Physical supply OFF is the fallback.
 Sources: TI BQ769x0 datasheet SLUSBK2I, sections 5, 8.3, 8.5.
 Not hardware-validated. Confirm shunt value and board wiring before use.
*/
#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <ArduinoBLE.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include "MeasurementMath.h"

// Monitoring only: this BLE service exposes no writable characteristics.
BLEService telemetryService("d83f0001-3b8c-4b6d-8e92-67d91a9bf001");
BLECharacteristic telemetryValue("d83f0002-3b8c-4b6d-8e92-67d91a9bf001",
                                 BLERead | BLENotify, 20, true);
BLECharacteristic extrasValue("d83f0003-3b8c-4b6d-8e92-67d91a9bf001",
                             BLERead | BLENotify, 20, true);
bool bleReady = false;
uint32_t lastBle = 0;
uint8_t bleSequence = 0;
constexpr uint8_t BQ = 0x18;
constexpr float SHUNT_OHMS = 0.001f;
constexpr float CURRENT_SIGN = 1.0f; // Raw SRP-SRN sign; verify using known load.
// BATT_MINUS -> SRP; protected side -> SRN. Preserve original display
// sign: discharge normally negative. Confirm using a known load for SOC.
float dischargeMultiplier = -1.0f;
bool polarityConfirmed=false, zeroCalibrated=false;
float capacityMah=3350.0f; // CONFIGURE actual capacity; 5S1P = one cell's mAh.
bool socKnown=false, socTracking=false;
float socPercent=NAN;
uint32_t socPreviousSample=0;
// Probe inputs: J4=TS1, J5=A0, J6=A1, J7=A2; R23-R25 pull-ups = 10k.
// Defaults match your reported 10k B3950 probes. For a Semitec 103AT-11
// (specified for J4 in schematic), change NTC_BETA[0] to 3435.
constexpr float NTC_BETA[4]={3950,3950,3950,3950};
constexpr float NTC_R25[4]={10000,10000,10000,10000};
constexpr float TEMP_OFFSET_F[4]={0,0,0,0};
constexpr float PULLUP_OHMS[4]={10000,10000,10000,10000};
constexpr float TS_BIAS_V=3.3f; // BQ internal thermistor bias, not REGOUT.
const int NTC_PINS[3]={A0,A1,A2};
float temperatureF[4]={NAN,NAN,NAN,NAN};
uint16_t adcCounts[3]={};
uint32_t lastAnalogTemp=0, lastBQSample=0;
constexpr float SW_LIMIT_A = 5.5f;
constexpr float ENABLE_MIN_V = 2.90f, ENABLE_MAX_V = 4.15f;
constexpr uint32_t STALE_MS = 1200;
constexpr uint32_t UV_CONFIRM_MS = 500; // Bench diagnosis only.
constexpr float UV_STOP_V = 2.80f, UV_IMMEDIATE_V = 2.00f, OV_STOP_V = 4.20f;
bool uvPending[5] = {};
uint32_t uvSince[5] = {};
bool initialized = false, softwareStop = true, live = true;
bool sampleValid = false, currentValid = false, zeroing = false;
float gainUV = 0, offsetMV = 0, zeroCounts = 0;
float cells[5] = {}, packV = 0, tsV = 0;
int16_t rawCurrent = 0;
uint8_t statusByte = 0, ctrlByte = 0;
uint8_t balanceMask=0;
bool balanceOffUnconfirmed=false;
uint32_t balanceStarted=0;
constexpr uint32_t BALANCE_MAX_MS=30000;
// Conservative bench pulse; real cells only, physically disconnect load/charger.
// One cell at a time: adjacent channels can never be enabled together.

uint8_t zeroN = 0;
int32_t zeroSum = 0;
uint32_t lastCurrent = 0, initTime = 0, lastPoll = 0, lastPrint = 0, zeroStart = 0;

bool balancingSafe() {
  if (!initialized || !sampleValid || !currentValid || zeroing ||
      (ctrlByte & 3) || (statusByte & 0x3F) ||
      (uint32_t)(millis()-lastBQSample)>STALE_MS ||
      (uint32_t)(millis()-lastCurrent)>STALE_MS ||
      (uint32_t)(millis()-lastAnalogTemp)>STALE_MS) return false;
  float amps=CURRENT_SIGN*(rawCurrent-zeroCounts)*8.44e-6f/SHUNT_OHMS;
  if (!isfinite(amps) || fabsf(amps)>0.10f) return false;
  for (uint8_t k=0;k<5;++k)
    if (!isfinite(cells[k]) || cells[k]<3.50f || cells[k]>4.15f) return false;
  for (uint8_t k=0;k<4;++k)
    if (!isfinite(temperatureF[k]) || temperatureF[k]<50.0f ||
        temperatureF[k]>104.0f) return false;
  return true;
}

void invalidateSOC() {
  socKnown=false; socTracking=false; socPercent=NAN;
}
void updateSOC(uint32_t now) {
  if (!socKnown) return;
  if (zeroing || !zeroCalibrated || !polarityConfirmed) { invalidateSOC(); return; }
  if (!socTracking) { socPreviousSample=now; socTracking=true; return; }
  uint32_t gap=now-socPreviousSample; socPreviousSample=now;
  // Each new CC result represents 250ms. Missing windows are not guessed.
  if (gap>450 || gap<150) { invalidateSOC(); return; }
  float dischargeA=dischargeMultiplier*CURRENT_SIGN*
                   (rawCurrent-zeroCounts)*8.44e-6f/SHUNT_OHMS;
  float next=integrateSoc(socPercent,dischargeA,capacityMah,0.25f);
  if (!isfinite(next)) { invalidateSOC(); return; }
  socPercent=fmaxf(0,fminf(100,next));
}
void updateTS1Temperature() {
  temperatureF[0]=initialized && sampleValid
    ? ntcFahrenheit(ntcResistance(tsV/TS_BIAS_V,PULLUP_OHMS[0]),
                    NTC_R25[0],NTC_BETA[0],TEMP_OFFSET_F[0]) : NAN;
}
void readArduinoTemperatures() {
  for (uint8_t channel=0;channel<3;++channel) {
    analogRead(NTC_PINS[channel]); // Discard after mux change.
    uint32_t sum=0;
    for (uint8_t n=0;n<8;++n) sum+=analogRead(NTC_PINS[channel]);
    float average=sum/8.0f;
    adcCounts[channel]=(uint16_t)lroundf(average);
    temperatureF[channel+1]=ntcFahrenheit(
      ntcResistance(average/4095.0f,PULLUP_OHMS[channel+1]),
      NTC_R25[channel+1],NTC_BETA[channel+1],TEMP_OFFSET_F[channel+1]);
  }
  lastAnalogTemp=millis();
}
bool readBytes(uint8_t reg, uint8_t *out, uint8_t n) {
  Wire.beginTransmission(BQ);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  uint8_t got = Wire.requestFrom(BQ, n);
  if (got != n) {
    while (Wire.available()) Wire.read();
    return false;
  }
  for (uint8_t k = 0; k < n; ++k) out[k] = Wire.read();
  return true;
}
bool read8(uint8_t reg, uint8_t &v) { return readBytes(reg, &v, 1); }
bool write8(uint8_t reg, uint8_t v) {
  Wire.beginTransmission(BQ); Wire.write(reg); Wire.write(v);
  return Wire.endTransmission() == 0;
}
bool verified(uint8_t reg, uint8_t v) {
  uint8_t back;
  return write8(reg, v) && read8(reg, back) && back == v;
}
bool stopBalancing() {
  bool ok=verified(0x01,0);
  balanceOffUnconfirmed=!ok;
  // Preserve expected mask on failure; never report confirmed OFF on failed I2C.
  if (ok) balanceMask=0;
  return ok;
}
bool off() {
  for (uint8_t k=0; k<5; ++k) uvPending[k]=false;
  // Write a known value; do not depend on successfully reading SYS_CTRL2 first.
  // Keep CC running, leave normal protection delays active.
  bool fetOk=verified(0x05,0x40);
  bool balOk=stopBalancing(); // Always attempt both, even after a failed write.
  bool ok=fetOk && balOk;
  if(ok) ctrlByte=0x40;
  return ok;
}
void stopTest(const char *reason) {
  softwareStop = true;
  zeroing = false;
  bool ok = off();
  Serial.print("STOP: "); Serial.println(reason);
  Serial.println(ok ? "FETs and balancing verified OFF."
                    : "OFF NOT CONFIRMED: physically isolate battery/supply; balancing may remain ON.");
}
float currentA() {
  return CURRENT_SIGN * (rawCurrent - zeroCounts) * 8.44e-6f / SHUNT_OHMS;
}
void hexByte(uint8_t b) {
  if (b < 16) Serial.print('0');
  Serial.print(b, HEX);
}
void faults(uint8_t s) {
  if (!(s & 0x3F)) { Serial.print("none"); return; }
  if (s & 0x20) Serial.print("DEVICE_XREADY ");
  if (s & 0x10) Serial.print("OVRD_ALERT ");
  if (s & 0x08) Serial.print("UV ");
  if (s & 0x04) Serial.print("OV ");
  if (s & 0x02) Serial.print("SCD ");
  if (s & 0x01) Serial.print("OCD ");
}
void checkCellLimits() {
  for (uint8_t k=0; k<5; ++k) {
    if (cells[k] > OV_STOP_V || cells[k] < UV_IMMEDIATE_V) {
      Serial.print("Cell "); Serial.print(k+1);
      Serial.print(" immediate voltage stop: "); Serial.println(cells[k],3);
      stopTest("Cell OV or severe UV."); return;
    }
    if (cells[k] < UV_STOP_V) {
      if (!uvPending[k]) {
        uvPending[k]=true; uvSince[k]=millis();
        Serial.print("WARN: Cell "); Serial.print(k+1);
        Serial.print(" low at "); Serial.print(cells[k],3);
        Serial.println(" V; starting 500 ms confirmation.");
      } else if ((uint32_t)(millis()-uvSince[k]) >= UV_CONFIRM_MS) {
        Serial.print("Cell "); Serial.print(k+1);
        Serial.print(" stayed low for "); Serial.print((uint32_t)(millis()-uvSince[k]));
        Serial.print(" ms; now "); Serial.print(cells[k],3); Serial.println(" V.");
        stopTest("Cell UV persisted for 500 ms."); return;
      }
    } else if (uvPending[k]) {
      Serial.print("RECOVER: Cell "); Serial.print(k+1);
      Serial.print(" after "); Serial.print((uint32_t)(millis()-uvSince[k]));
      Serial.println(" ms; UV timer reset.");
      uvPending[k]=false;
    }
  }
}
bool initializeBQ() {
  initialized = false; softwareStop = true;
  sampleValid = false; currentValid = false; zeroing = false;
  zeroCounts=0; zeroCalibrated=false; invalidateSOC();
  if (!off() || !verified(0x01, 0)) return false;
  uint8_t g1, g2, o;
  if (!read8(0x50, g1) || !read8(0x59, g2) || !read8(0x51, o)) return false;
  gainUV = 365 + (((g1 & 0x0C) << 1) | ((g2 & 0xE0) >> 5));
  offsetMV = (int8_t)o;
  // Back-calculate the device's coarse ADC-mapped voltage thresholds.
  uint16_t ovFull = (uint16_t)((4200.0f - offsetMV) * 1000 / gainUV);
  uint16_t uvFull = (uint16_t)((2800.0f - offsetMV) * 1000 / gainUV);
  uint8_t ov = (ovFull >> 4) & 0xFF;
  uint8_t uv = (uvFull >> 4) & 0xFF;
  if (!verified(0x06, 0x00) || !verified(0x07, 0x00) ||
      !verified(0x08, 0x00) || !verified(0x09, ov) ||
      !verified(0x0A, uv) || !verified(0x0B, 0x19) ||
      !write8(0x04, 0x18) || !off()) return false;
  uint8_t ctrl1;
  // Ignore read-only LOAD_PRESENT when verifying SYS_CTRL1.
  if (!read8(0x04, ctrl1) || (ctrl1 & 0x1F) != 0x18) return false;
  // Discard any old CC_READY. Do NOT automatically clear hardware faults.
  if (!write8(0x00, 0x80)) return false;
  initTime = millis(); initialized = true;
  Serial.println("Initialized: both OFF; ADC + current enabled; balancing OFF.");
  Serial.print("Actual programmed UV/OV (V): ");
  Serial.print(((0x1000 | ((uint16_t)uv << 4)) * gainUV / 1000 + offsetMV) / 1000, 3);
  Serial.print(" / ");
  Serial.println(((0x2008 | ((uint16_t)ov << 4)) * gainUV / 1000 + offsetMV) / 1000, 3);
  Serial.println("Wait 2 seconds. If faults are latched, remove cause then send f.");
  return true;
}
bool pollBQ() {
  uint8_t v[10], b[2], t[2], cc[2], bal;
  if (!read8(0x00, statusByte) || !read8(0x05, ctrlByte) ||
      !read8(0x01, bal) || !readBytes(0x0C, v, 10) ||
      !readBytes(0x2A, b, 2) || !readBytes(0x2C, t, 2)) return false;
  for (uint8_t k = 0; k < 5; ++k) {
    uint16_t raw = ((uint16_t)(v[2*k] & 0x3F) << 8) | v[2*k+1];
    cells[k] = (raw * gainUV / 1000 + offsetMV) / 1000;
  }
  uint16_t bat = ((uint16_t)b[0] << 8) | b[1];
  packV = (4.0f * bat * gainUV / 1000 + 5 * offsetMV) / 1000;
  tsV = ((((uint16_t)(t[0] & 0x3F) << 8) | t[1]) * 382e-6f);
  sampleValid=true; lastBQSample=millis(); updateTS1Temperature();
  if (bal != balanceMask || balanceOffUnconfirmed) {
    stopTest("Balancing readback mismatch/unconfirmed OFF."); return false;
  }
  if (statusByte & 0x3F) {
    if (balanceMask || !softwareStop || (ctrlByte & 3)) stopTest("BQ hardware fault latched.");
    zeroing = false;
  }
  if (statusByte & 0x80) {
    // Read high and low together so the signed 16-bit result is atomic.
    if (!readBytes(0x32, cc, 2) || !write8(0x00, 0x80)) return false;
    rawCurrent = (int16_t)(((uint16_t)cc[0] << 8) | cc[1]);
    lastCurrent=millis(); currentValid=true; updateSOC(lastCurrent);
    if (zeroing) {
      if ((ctrlByte & 3) || (statusByte & 0x3F)) zeroing = false;
      else {
        zeroSum += rawCurrent; ++zeroN;
        if (zeroN >= 16) {
          zeroCounts=zeroSum/16.0f; zeroing=false; zeroCalibrated=true;
          Serial.print("Zero complete; offset counts = "); Serial.println(zeroCounts, 2);
        }
      }
    }
  }
  if ((ctrlByte & 3) && !softwareStop) {
    if (!currentValid || (uint32_t)(millis() - lastCurrent) > STALE_MS)
      stopTest("Current data stale.");
    else if (fabsf(currentA()) > SW_LIMIT_A)
      stopTest("Software current limit exceeded.");
    else checkCellLimits();
  }
  if (balanceMask) {
    uint8_t selected=0;
    while (selected<4 && !(balanceMask & (1u<<selected))) ++selected;
    float lowest=cells[0];
    for (uint8_t k=1;k<5;++k) lowest=fminf(lowest,cells[k]);
    if (!balancingSafe() || (uint32_t)(millis()-balanceStarted)>=BALANCE_MAX_MS ||
        cells[selected]-lowest<=0.015f) {
      if (!stopBalancing()) { stopTest("Balance OFF failed."); return false; }
      Serial.println("Balance pulse ended; OFF verified. Send b for another pulse.");
    }
  }
  // Retry OFF if a previous stop could not be confirmed; never auto-reenable.
  if (softwareStop && (ctrlByte & 3) && !off()) return false;
  return true;
}
bool refresh() {
  if (!initialized) { Serial.println("Not initialized: wake BQ then send i."); return false; }
  if (!pollBQ()) {
    sampleValid = false; currentValid = false; initialized = false;
    temperatureF[0]=NAN; invalidateSOC();
    stopTest("I2C/readback error; send i after fixing communication.");
    return false;
  }
  return true;
}
void startBalancePulse() {
  if (balanceMask || balanceOffUnconfirmed) {
    if (!stopBalancing()) stopTest("Balance OFF failed.");
    else Serial.println("Balancing OFF verified.");
    return;
  }
  readArduinoTemperatures();
  if (!refresh()) return;
  if ((uint32_t)(millis()-initTime)<2000 || !balancingSafe()) {
    Serial.println("Balance refused: need FETs OFF, no load, fresh data, no fault, all cells 3.50-4.15 V and all probes 50-104 F.");
    return;
  }
  uint8_t highest=0; float lowest=cells[0];
  for (uint8_t k=1;k<5;++k) {
    if (cells[k]>cells[highest]) highest=k;
    lowest=fminf(lowest,cells[k]);
  }
  if (cells[highest]-lowest<0.030f) {
    Serial.println("No pulse: spread below 30 mV."); return;
  }
  invalidateSOC(); // Internal bleed current does not pass through the pack shunt.
  balanceMask=(uint8_t)(1u<<highest);
  balanceStarted=millis();
  if (!verified(0x01,balanceMask)) { stopTest("Balance ON/readback failed."); return; }
  Serial.print("Balancing cell "); Serial.print(highest+1);
  Serial.println(" for up to 30 s. b/B or x stops. REAL CELLS ONLY; no resistor ladder.");
}
void show() {
  if (!refresh()) return;
  readArduinoTemperatures();
  Serial.print("Cells(V): ");
  for (uint8_t k=0; k<5; ++k) { Serial.print(cells[k], 3); Serial.print(' '); }
  Serial.print("| Pack="); Serial.print(packV, 3);
  Serial.print(" | I(A)=");
  if (currentValid && (uint32_t)(millis()-lastCurrent) <= STALE_MS) Serial.print(currentA(), 4);
  else Serial.print("STALE/WAIT");
  Serial.print(" raw="); Serial.print(rawCurrent);
  Serial.print(" | TS1(V)="); Serial.print(tsV, 3);
  for(uint8_t k=0;k<4;++k) {
    Serial.print(" | T"); Serial.print(k+1); Serial.print("(F)=");
    bool fresh=k==0 ? (uint32_t)(millis()-lastBQSample)<=1200 :
                     (uint32_t)(millis()-lastAnalogTemp)<=1200;
    if(fresh && isfinite(temperatureF[k])) Serial.print(temperatureF[k],1);
    else Serial.print("INVALID");
  }
  Serial.print(" | SOC(%)=");
  if(socKnown) Serial.print(socPercent,1); else Serial.print("UNKNOWN");
  Serial.print(" | CHGbit="); Serial.print((ctrlByte & 1) ? "ON" : "OFF");
  Serial.print(" DSGbit="); Serial.print((ctrlByte & 2) ? "ON" : "OFF");
  Serial.print(" | SYS_STAT=0x"); hexByte(statusByte);
  Serial.print(" faults="); faults(statusByte);
  Serial.print(" | BALmask=0x"); hexByte(balanceMask);
  Serial.print(" | SWstop="); Serial.println(softwareStop ? "YES" : "no");
}
void setFets(uint8_t bits) {
  bits &= 3;
  if (!bits) {
    softwareStop = true; zeroing = false;
    if (!off()) { stopTest("OFF readback failed."); return; }
    Serial.println("Both FET command bits OFF."); return;
  }
  if (balanceMask || balanceOffUnconfirmed) { Serial.println("Stop balancing with B before enabling FETs."); return; }
  if (zeroing) { Serial.println("Zeroing in progress; wait or send x to cancel."); return; }
  if (!refresh()) return;
  if ((uint32_t)(millis()-initTime) < 2000 || !sampleValid ||
      !currentValid || (uint32_t)(millis()-lastCurrent) > STALE_MS ||
      (statusByte & 0x3F)) {
    Serial.println("ON refused: settling, stale data, or BQ fault. Send r."); return;
  }
  for (uint8_t k=0; k<5; ++k) {
    if (cells[k] < ENABLE_MIN_V || cells[k] > ENABLE_MAX_V) {
      Serial.println("ON refused: all 5 cells must be 2.90-4.15 V."); return;
    }
  }
  if (fabsf(currentA()) > SW_LIMIT_A) { stopTest("ON refused: current too high."); return; }
  if (!verified(0x05, 0x40 | bits)) { stopTest("FET write/readback failed."); return; }
  ctrlByte=0x40 | bits;
  softwareStop = false;
  Serial.println("FET command bits verified. Check actual load current/gate behavior.");
  show();
}
void clearFaults() {
  stopTest("Manual fault-clear: FETs stay OFF.");
  if (!initialized) { Serial.println("Send i first."); return; }
  if (!off() || !write8(0x00, 0x3F)) { stopTest("Fault clear failed."); return; }
  Serial.println("Clear requested once; active faults can return. No automatic restart.");
  show();
}
void dump() {
  if (!initialized) { Serial.println("Send i first."); return; }
  for (uint8_t reg=0; reg<=0x0B; ++reg) {
    uint8_t v;
    if (!read8(reg,v)) {
      initialized=false; sampleValid=false; currentValid=false;
      temperatureF[0]=NAN; invalidateSOC();
      stopTest("Register dump I2C failure."); return;
    }
    Serial.print("0x"); hexByte(reg); Serial.print(" = 0x"); hexByte(v); Serial.println();
  }
}
void help() {
  Serial.println("\nCell Mates BENCH console: 115200 baud; one key + Send.");
  Serial.println("h help | r readings | l toggle live | p registers | t temperature diagnostics");
  Serial.println("T1=J4/TS1 T2=J5/A0 T3=J6/A1 T4=J7/A2; Fahrenheit.");
  Serial.println("capacity 3350 | polarity -1 (verify load) | soc 100 (known full ONLY)");
  Serial.println("SOC needs z; unknown after reset, calibration change or sample gaps.");
  Serial.println("e BOTH ON | x BOTH OFF");
  Serial.println("d DSG ON | D DSG OFF | c CHG ON | C CHG OFF (case-sensitive)");
  Serial.println("f clear faults, BOTH remain OFF | i initialize, BOTH OFF");
  Serial.println("z zero current: disconnect load first; takes about 4 seconds | u undo zero");
  Serial.println("Use e for normal load tests; one FET ON may use the other body diode.");
  Serial.println("b highest-cell balance pulse/toggle OFF | B balance OFF | x FETs + balance OFF");
  Serial.println("Software stop 5.5 A; hardware OCD ~8 A, SCD ~22 A (1 milliohm).");
  Serial.println("Bench UV timer: 500 ms below 2.80 V per cell; recovery resets timer.");
  Serial.println("OV >4.20 V or severe UV <2.00 V stops immediately; BQ protection unchanged.");
  Serial.println("USB/ground bypasses can defeat switching/current measurement.");
  Serial.println("x is a serial command, NOT a guaranteed physical emergency stop.\n");
}
void command(char key) {
  switch (key) {
    case 't':
      readArduinoTemperatures();
      if(initialized) refresh();
      Serial.print("TS1 voltage = "); Serial.println(tsV,4);
      for(uint8_t k=0;k<4;++k) {
        Serial.print("T"); Serial.print(k+1);
        Serial.print(" F="); Serial.print(temperatureF[k],2);
        Serial.print(" beta="); Serial.print(NTC_BETA[k],0);
        if(k>0) {Serial.print(" ADC/4095=");Serial.print(adcCounts[k-1]);}
        Serial.println();
      }
      break;
    case 'h': case '?': help(); break;
    case 'r': show(); break;
    case 'l': live=!live; Serial.println(live ? "Live ON" : "Live OFF"); break;
    case 'b': startBalancePulse(); break;
    case 'B': if (!stopBalancing()) stopTest("Balance OFF failed."); else Serial.println("Balancing OFF verified."); break;
    case 'x': setFets(0); break;
    case 'e': setFets(3); break;
    case 'd': case 'D': case 'c': case 'C': {
      // OFF commands may not rely on fresh analog data; read control only.
      uint8_t old;
      if (!read8(0x05,old)) { stopTest("Cannot read FET state."); break; }
      uint8_t next=old & 3;
      if (key=='d') next |= 2;
      if (key=='D') next &= (uint8_t)~2;
      if (key=='c') next |= 1;
      if (key=='C') next &= (uint8_t)~1;
      if (key=='D' || key=='C') {
        zeroing=false;
        if (!verified(0x05,0x40 | next)) stopTest("OFF command failed.");
        else { ctrlByte=0x40 | next; if (!next) softwareStop=true; Serial.println("Requested FET command bit OFF."); }
      } else setFets(next);
      break;
    }
    case 'f': clearFaults(); break;
    case 'p': dump(); break;
    case 'i':
      if (!initializeBQ()) stopTest("Initialization failed. Check power, wake and I2C.");
      break;
    case 'z':
      if (!refresh()) break;
      if (balanceMask || balanceOffUnconfirmed || (ctrlByte & 3) || (statusByte & 0x3F)) {
        Serial.println("Zero refused: both FETs must be OFF and faults cleared."); break;
      }
      invalidateSOC(); zeroCalibrated=false;
      softwareStop=true; zeroN=0; zeroSum=0; zeroStart=millis();
      if (!write8(0x00,0x80)) { stopTest("Zero start I2C failure."); break; }
      zeroing=true;
      Serial.println("Zeroing 16 NEW samples. Load must be physically disconnected."); break;
    case 'u': invalidateSOC(); zeroCalibrated=false; zeroCounts=0; zeroing=false; Serial.println("Current zero offset reset."); break;
    case '\r': case '\n': case ' ': break;
    default: Serial.println("Unknown key. Send h.");
  }
}

// Two matched 20-byte characteristics. Extras: v2,type0x54,sequence,
// temperature-valid bits, four int16 deci-F, uint16 SOC decipercent
// (ffff unknown), calibration flags, reserved, uint16 capacity, uint16 TS1 mV.
void put16(uint8_t *p,uint16_t v) { p[0]=v&255; p[1]=v>>8; }
void publishTelemetry() {
  uint8_t packet[20]={},extra[20]={};
  packet[0]=1;
  bool valid=initialized&&sampleValid&&(uint32_t)(millis()-lastBQSample)<=1200;
  bool fresh=valid&&currentValid&&(uint32_t)(millis()-lastCurrent)<=STALE_MS;
  packet[1]=(valid?1:0)|(fresh?2:0)|((valid&&(ctrlByte&1))?4:0)|
            ((valid&&(ctrlByte&2))?8:0)|(softwareStop?16:0);
  packet[2]=statusByte; packet[3]=++bleSequence;
  if(valid) {
    for(uint8_t k=0;k<5;++k) put16(packet+4+2*k,(uint16_t)lroundf(cells[k]*1000));
    put16(packet+14,(uint16_t)lroundf(packV*1000));
    if(fresh) {
      float ma=currentA()*1000;
      if(!isfinite(ma)||ma< -32768||ma>32767) packet[1]&=~2;
      else put16(packet+16,(uint16_t)(int16_t)lroundf(ma));
    }
    put16(packet+18,(uint16_t)lroundf(tsV*1000));
  }
  extra[0]=2; extra[1]=0x54; extra[2]=bleSequence;
  for(uint8_t k=0;k<4;++k) {
    bool freshT=k==0?valid:(uint32_t)(millis()-lastAnalogTemp)<=1200;
    if(freshT&&isfinite(temperatureF[k])) {
      extra[3]|=(1<<k);
      put16(extra+4+2*k,(uint16_t)(int16_t)lroundf(temperatureF[k]*10));
    }
  }
  put16(extra+12,socKnown?(uint16_t)lroundf(socPercent*10):0xffff);
  extra[14]=(zeroCalibrated?1:0)|(polarityConfirmed?2:0);
  put16(extra+16,(uint16_t)lroundf(capacityMah));
  put16(extra+18,valid?(uint16_t)lroundf(tsV*1000):0);
  extrasValue.writeValue(extra,sizeof(extra));
  telemetryValue.writeValue(packet,sizeof(packet));
}

// Whole-line dispatch prevents mistyped words executing embedded e/c/d keys.
char commandLine[64]={}; uint8_t commandLength=0;
bool commandOverflow=false; uint32_t commandLastByte=0;
void executeLine() {
  commandLine[commandLength]=0;
  if(commandOverflow) Serial.println("Command too long; ignored.");
  else if(commandLength==1) command(commandLine[0]);
  else if(commandLength>1) {
    char name[16]={}; float value=NAN;
    const char* split=strchr(commandLine,' ');
    bool parsed=false;
    if(split && split>commandLine && split-commandLine<16) {
      memcpy(name,commandLine,split-commandLine);
      char* end=nullptr; value=strtof(split+1,&end);
      parsed=end!=split+1;
      while(*end==' '||*end==9) ++end;
      parsed=parsed&&!*end&&isfinite(value);
    }
    if(!parsed)
      Serial.println("Use one key, capacity <mAh>, polarity <-1|1>, or soc <0..100>.");
    else if(strcmp(name,"capacity")==0&&value>=100&&value<=60000) {
      capacityMah=value; invalidateSOC();
      Serial.print("Capacity mAh = "); Serial.println(capacityMah,0);
    } else if(strcmp(name,"polarity")==0&&(value==-1||value==1)) {
      dischargeMultiplier=value; polarityConfirmed=true; invalidateSOC();
      Serial.println("SOC polarity confirmed by operator; SOC reset.");
    } else if(strcmp(name,"soc")==0&&value>=0&&value<=100) {
      if(!refresh()||!currentValid||(uint32_t)(millis()-lastCurrent)>STALE_MS||
         !zeroCalibrated||!polarityConfirmed||zeroing||balanceMask||balanceOffUnconfirmed||(statusByte&0x3f))
        Serial.println("SOC refused: need fresh data, completed z, confirmed polarity and no fault.");
      else {
        socPercent=value; socKnown=true; socTracking=false;
        Serial.println("SOC anchored. Session only; reset/gaps invalidate it.");
      }
    } else Serial.println("Invalid command or argument; nothing changed.");
  }
  commandLength=0; commandOverflow=false;
}
void readCommands() {
  for(uint8_t budget=0;budget<64&&Serial.available();++budget) {
    char c=(char)Serial.read(); commandLastByte=millis();
    if(c==13||c==10) { executeLine(); continue; }
    if(commandLength<sizeof(commandLine)-1) commandLine[commandLength++]=c;
    else commandOverflow=true;
  }
  if((commandLength||commandOverflow)&&(uint32_t)(millis()-commandLastByte)>=200)
    executeLine();
}

void setup() {
  Serial.begin(115200);
  analogReadResolution(12); analogReference(AR_VDD);
  Wire.begin(); Wire.setClock(100000);
  // Initialize before waiting for the USB console. No GPIO-based FET control.
  bool ok=initializeBQ();
  // BLE is optional: failure does not prevent existing bench protection polling.
  bleReady = BLE.begin();
  if (bleReady) {
    BLE.setLocalName("CellMates-BMS");
    BLE.setDeviceName("CellMates-BMS");
    BLE.setAdvertisedService(telemetryService);
    telemetryService.addCharacteristic(telemetryValue);
    telemetryService.addCharacteristic(extrasValue);
    readArduinoTemperatures();
    BLE.addService(telemetryService);
    publishTelemetry();
    BLE.advertise();
  }
  uint32_t start=millis();
  while (!Serial && (uint32_t)(millis()-start)<2500) delay(10);
  help();
  if (!ok) stopTest("BQ not initialized. Wake it, then send i.");
  else Serial.println("Ready; FETs OFF. Send r, then f if required, then e.");
}
void loop() {
  if (bleReady) BLE.poll();
  if((uint32_t)(millis()-lastAnalogTemp)>=250) readArduinoTemperatures();
  if(socKnown&&(!currentValid||(uint32_t)(millis()-lastCurrent)>450)) invalidateSOC();
  if ((uint32_t)(millis()-lastPoll)>=100) {
    lastPoll=millis();
    if (initialized) refresh();
  }
  if (zeroing && ((uint32_t)(millis()-zeroStart)>6500 ||
      (currentValid && (uint32_t)(millis()-lastCurrent)>STALE_MS)))
    stopTest("Zero cancelled: no fresh current samples.");
  readCommands();
  // BLE updates run without a USB serial connection or a connected laptop.
  // No connection-wait loop and no FET restart on connection/disconnection.
  if (bleReady && (uint32_t)(millis()-lastBle)>=1000) {
    lastBle=millis();
    publishTelemetry();
  }
  if (live && Serial && (uint32_t)(millis()-lastPrint)>=1000) {
    lastPrint=millis();
    if (initialized) show();
  }
}
