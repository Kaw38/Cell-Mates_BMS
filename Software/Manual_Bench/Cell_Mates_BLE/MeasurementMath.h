#pragma once
#include <math.h>
#include <stdint.h>

// NTC to ground, fixed pull-up to the ADC supply. A warming NTC decreases
// resistance and voltage. Using the inverse divider equation reverses it.
inline float ntcResistance(float ratio, float pullup) {
  if (!isfinite(ratio) || ratio <= 0.001f || ratio >= 0.999f) return NAN;
  return pullup * ratio / (1.0f-ratio);
}
inline float ntcFahrenheit(float resistance, float r25, float beta, float offsetF) {
  if (!isfinite(resistance) || resistance <= 0 || r25 <= 0 || beta <= 0) return NAN;
  float inverseK = 1.0f/298.15f + logf(resistance/r25)/beta;
  if (!isfinite(inverseK) || inverseK <= 0) return NAN;
  float c = 1.0f/inverseK - 273.15f;
  if (!isfinite(c) || c < -40.0f || c > 125.0f) return NAN;
  return c*1.8f + 32.0f + offsetF;
}
inline float integrateSoc(float percent, float dischargeA, float capacityMah,
                          float intervalSeconds) {
  return percent-dischargeA*1000.0f*intervalSeconds/3600.0f/capacityMah*100.0f;
}
