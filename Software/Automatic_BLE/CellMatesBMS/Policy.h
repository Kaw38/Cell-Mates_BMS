#pragma once
#include "Config.h"
#include <math.h>
#include <stdint.h>

namespace bms {
inline uint32_t elapsed(uint32_t now, uint32_t then) { return now - then; }
struct Timer {
  bool active = false;
  uint32_t since = 0;
  bool held(bool condition, uint32_t now, uint32_t duration) {
    if (!condition) { active = false; return false; }
    if (!active) { active = true; since = now; }
    return elapsed(now, since) >= duration;
  }
};
enum Fault : uint32_t {
  NONE=0, UV=1u<<0, OV=1u<<1, CHARGE_TEMP=1u<<2, DISCHARGE_TEMP=1u<<3,
  OVERCURRENT=1u<<4, SHORT_CIRCUIT=1u<<5, SEVERE_UV=1u<<6,
  SENSOR=1u<<7, COMMUNICATION=1u<<8, CONFIGURATION=1u<<9,
  REPEATED_TRIPS=1u<<10, STORAGE=1u<<11, WATCHDOG=1u<<12,
  DEVICE=1u<<13, OUTPUT_MISMATCH=1u<<14, BLE_FAILURE=1u<<15
};
constexpr uint32_t RECOVERABLE = UV|OV|CHARGE_TEMP|DISCHARGE_TEMP;
enum class State : uint8_t { STARTUP, RUNNING, PROTECTED, BALANCING, SETTLING, SERVICE };
struct Sample {
  float cells[5] = {};
  float tempC[4] = {};
  float packV=0, rawAmps=0, tsV=0;
  uint16_t cellRaw[5] = {};
  int16_t rawCurrent=0;
  uint8_t status=0, ctrl=0, balance=0;
  bool valid=false, currentValid=false, analogValid=false;
  uint32_t at=0, currentAt=0, analogAt=0;
  float dischargeA() const { return cfg::DISCHARGE_SIGN * rawAmps; }
};
inline float ntcC(float ratio, unsigned channel) {
  // Reject rails and grossly implausible resistance instead of clamping.
  if (!isfinite(ratio) || ratio <= 0.005f || ratio >= 0.995f) return NAN;
  float r = cfg::NTC_PULLUP[channel]*ratio/(1-ratio);
  float kelvin = 1.0f/(1.0f/298.15f + logf(r/cfg::NTC_R25[channel])/cfg::NTC_BETA[channel]);
  float c = kelvin - 273.15f + cfg::NTC_OFFSET_C[channel];
  return isfinite(c) && c >= -40 && c <= 100 ? c : NAN;
}
inline bool plausible(const Sample &s) {
  if (!isfinite(s.packV) || !isfinite(s.rawAmps)) return false;
  float sum=0;
  for (float v : s.cells) {
    if (!isfinite(v) || v < 0 || v > 4.50f) return false;
    sum+=v;
  }
  for (float t : s.tempC) if (!isfinite(t) || t < -40 || t > 100) return false;
  return fabsf(sum-s.packV) <= 0.50f;
}
struct Policy {
  uint32_t active=0, latched=0;
  uint8_t tripCount=0;
  bool tripCountChanged=false;
  uint32_t tripTimes[3]={};
  bool windowStarted=false;
  Timer recovery[4];
  void latch(uint32_t reason) { latched |= reason; }
  void evaluate(const Sample &s, uint32_t now) {
    tripCountChanged=false;
    if (!windowStarted) {
      windowStarted=true;
      // After reset there is no trusted wall clock. Count restored trips as
      // recent for a full ten minutes, rather than letting resets erase history.
      if(tripCount>3) tripCount=3;
      for(unsigned i=0;i<tripCount;++i) tripTimes[i]=now;
    }
    while(tripCount && elapsed(now,tripTimes[0])>=cfg::TRIP_WINDOW_MS) {
      for(unsigned i=1;i<tripCount;++i) tripTimes[i-1]=tripTimes[i];
      --tripCount; tripCountChanged=true;
    }
    if (!s.valid || !s.currentValid || !s.analogValid ||
        elapsed(now,s.at)>cfg::STALE_MS || elapsed(now,s.currentAt)>cfg::STALE_MS ||
        elapsed(now,s.analogAt)>cfg::STALE_MS) { latch(SENSOR); return; }
    if (!plausible(s)) { latch(SENSOR); return; }
    float low=s.cells[0], high=s.cells[0], cold=s.tempC[0], hot=s.tempC[0];
    for (float v:s.cells) { low=fminf(low,v); high=fmaxf(high,v); }
    for (float t:s.tempC) { cold=fminf(cold,t); hot=fmaxf(hot,t); }
    if (low<cfg::SEVERE_UV) latch(SEVERE_UV);
    if ((s.status&0x01) || s.dischargeA()>cfg::MAX_DISCHARGE_A ||
        s.dischargeA() < -cfg::MAX_CHARGE_A) latch(OVERCURRENT);
    if (s.status&0x02) latch(SHORT_CIRCUIT);
    if (s.status&0x30) latch(DEVICE);
    const bool trip[4] = {low<=cfg::UV || bool(s.status&8),
      high>=cfg::OV || bool(s.status&4),
      cold<cfg::CHARGE_MIN_C || hot>cfg::CHARGE_MAX_C,
      cold<cfg::DISCHARGE_MIN_C || hot>cfg::DISCHARGE_MAX_C};
    // Hardware voltage flags stay latched until the supervisor explicitly clears
    // them. Recovery timers therefore depend on measurements, not those flags.
    const bool safe[4] = {low>=cfg::UV_RECOVER, high<=cfg::OV_RECOVER,
      cold>=cfg::CHARGE_MIN_C+cfg::TEMP_HYSTERESIS_C && hot<=cfg::CHARGE_MAX_C-cfg::TEMP_HYSTERESIS_C,
      cold>=cfg::DISCHARGE_MIN_C+cfg::TEMP_HYSTERESIS_C && hot<=cfg::DISCHARGE_MAX_C-cfg::TEMP_HYSTERESIS_C};
    uint32_t before=active;
    for (unsigned i=0;i<4;++i) {
      uint32_t bit=1u<<i;
      if (!(active&bit) && trip[i]) { active|=bit; recovery[i].active=false; }
      if (active&bit) {
        if (recovery[i].held(safe[i],now,cfg::RECOVERY_MS)) active&=~bit;
      } else recovery[i].active=false;
    }
    if (active & ~before) {
      if (tripCount<3) tripTimes[tripCount++]=now;
      tripCountChanged=true;
      if (tripCount>=3) latch(REPEATED_TRIPS);
    }
  }
  uint8_t fetBits() const {
    if (latched) return 0;
    return ((active&(OV|CHARGE_TEMP))?0:1) | ((active&(UV|DISCHARGE_TEMP))?0:2);
  }
};
inline bool balanceEligible(const Sample &s, const Policy &p) {
  if (p.active || p.latched || !s.valid || !s.currentValid || !s.analogValid ||
      (s.status&0x3f) || !plausible(s) || fabsf(s.rawAmps)>cfg::REST_A) return false;
  for (float v:s.cells) if (v<cfg::BALANCE_MIN_V || v>cfg::BALANCE_MAX_V) return false;
  for (float t:s.tempC) if (t<cfg::BALANCE_MIN_C || t>cfg::BALANCE_MAX_C) return false;
  return true;
}
inline unsigned highestCell(const Sample &s) {
  unsigned high=0;
  for (unsigned k=1;k<5;++k) if (s.cells[k]>s.cells[high]) high=k;
  return high;
}
inline float spread(const Sample &s) {
  float low=s.cells[0],high=s.cells[0];
  for(float v:s.cells) {low=fminf(low,v); high=fmaxf(high,v);}
  return high-low;
}
}
