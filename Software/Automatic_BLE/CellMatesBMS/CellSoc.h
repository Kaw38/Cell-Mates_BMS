#pragma once
#include <math.h>
#include <stdint.h>

// Samsung SDI, Introduction of INR18650-30Q, Aug 2014, slide 4/17.
// Coarse readings of the 0.2C DISCHARGE plot, not a measured OCV table.
// SOC was normalized to the 3.04 Ah discharge endpoint.
// Reporting only. Never use this estimate to control protection or balancing.
namespace cell_soc {
struct Point { float volts, percent; };
static constexpr Point curve[] = {
  {2.50f, 0.00000f},
  {2.90f, 1.31579f},
  {3.16f, 6.25000f},
  {3.29f, 11.18421f},
  {3.41f, 21.05263f},
  {3.50f, 30.92105f},
  {3.56f, 40.78947f},
  {3.61f, 50.65789f},
  {3.68f, 60.52632f},
  {3.77f, 70.39474f},
  {3.88f, 80.26316f},
  {4.01f, 90.13158f},
  {4.11f, 96.71053f},
  {4.20f, 100.00000f},
};
inline float fromVoltage(float v) {
  if(!isfinite(v) || v<2.0f || v>4.50f) return NAN;
  if(v<=curve[0].volts) return 0;
  constexpr unsigned count=sizeof(curve)/sizeof(curve[0]);
  for(unsigned i=1;i<count;++i) {
    if(v<=curve[i].volts) {
      const Point &a=curve[i-1], &b=curve[i];
      return a.percent+(v-a.volts)/(b.volts-a.volts)*(b.percent-a.percent);
    }
  }
  return 100;
}
struct Estimate {
  float cells[5]={NAN,NAN,NAN,NAN,NAN};
  uint8_t mask=0, quality=0;
  // quality bit0: |I|<=0.1 A; bit1: all probes 20..30 C;
  // bit2: held during balancing/settling; bit3: current reading fresh.
  void update(const float *volts,bool fresh,bool balancing,bool currentFresh,
              float amps,bool roomTemperature) {
    quality=(currentFresh?8:0) | (currentFresh&&isfinite(amps)&&fabsf(amps)<=0.10f?1:0) |
            (roomTemperature?2:0);
    if(!fresh) {mask=0;for(float &v:cells)v=NAN;return;}
    if(balancing) {quality|=4;return;} // Keep the last undisturbed voltage estimate.
    mask=0;
    for(unsigned i=0;i<5;++i) {
      cells[i]=fromVoltage(volts[i]);
      if(isfinite(cells[i])) mask|=1u<<i;
    }
  }
  float pack() const {
    if(mask!=0x1f) return NAN;
    float lowest=cells[0];
    for(float p:cells) lowest=fminf(lowest,p);
    return lowest;
  }
};
}
