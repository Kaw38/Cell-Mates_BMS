#pragma once
#include <Arduino.h>
#include <Wire.h>
#include "Policy.h"

class BQDriver {
public:
  float gainUV=0, offsetMV=0;
  uint8_t ovRegister=0, uvRegister=0;
  bool initialized=false;
  bool read(uint8_t reg, uint8_t *out, uint8_t n) {
    uint32_t start=millis();
    Wire.beginTransmission(cfg::BQ_ADDRESS); Wire.write(reg);
    if(Wire.endTransmission(false)!=0) return false;
    if(bms::elapsed(millis(),start)>50) return false;
    if(Wire.requestFrom(cfg::BQ_ADDRESS,n)!=n) {
      while(Wire.available()) Wire.read();
      return false;
    }
    for(uint8_t i=0;i<n;++i) out[i]=Wire.read();
    return bms::elapsed(millis(),start)<=50;
  }
  bool read8(uint8_t reg,uint8_t &v) {return read(reg,&v,1);}
  bool write(uint8_t reg,uint8_t value) {
    uint32_t start=millis();
    Wire.beginTransmission(cfg::BQ_ADDRESS); Wire.write(reg); Wire.write(value);
    return Wire.endTransmission()==0 && bms::elapsed(millis(),start)<=50;
  }
  bool verified(uint8_t reg,uint8_t value) {
    uint8_t back=0;
    return write(reg,value) && read8(reg,back) && back==value;
  }
  bool off() {
    bool fets=verified(0x05,0x40);
    bool balance=verified(0x01,0); // Attempt even if FET write failed.
    return fets && balance;
  }
  bool begin() {
    initialized=false;
    if(!off()) return false;
    uint8_t g1,g2,o;
    if(!read8(0x50,g1)||!read8(0x59,g2)||!read8(0x51,o)) return false;
    gainUV=365+(((g1&0x0c)<<1)|((g2&0xe0)>>5)); offsetMV=int8_t(o);
    // OV = (0x2008 | OV_TRIP<<4)*gain + offset. Round toward a
    // lower OV threshold, and toward a higher UV threshold, to avoid relaxed
    // hardware limits. TI SLUSBK2I sections 8.3.1.2 and 8.5.
    float ovCounts=(cfg::OV*1e6f-offsetMV*1000)/gainUV;
    float uvCounts=(cfg::UV*1e6f-offsetMV*1000)/gainUV;
    int ov=int(floorf((ovCounts-8200)/16));
    int uv=int(ceilf((uvCounts-4096)/16));
    if(ov<0 || ov>255 || uv<0 || uv>255) return false;
    ovRegister=ov; uvRegister=uv;
    if(!verified(0x06,0)||!verified(0x07,0)||!verified(0x08,0)||
       !verified(0x09,ovRegister)||!verified(0x0a,uvRegister)||
       !verified(0x0b,0x19)||!write(0x04,0x18)||!off()) return false;
    if(!audit()) return false;
    // Clear CC_READY only. Do not clear hardware fault history on boot.
    initialized=write(0x00,0x80);
    return initialized;
  }
  bool audit() {
    uint8_t control,config[6];
    if(!read8(0x04,control)||!read(0x06,config,6)) return false;
    return (control&0x7f)==0x18 && config[0]==0 && config[1]==0 &&
      config[2]==0 && config[3]==ovRegister && config[4]==uvRegister && config[5]==0x19;
  }
  // BQ7692006 has no I2C CRC. Confirm the voltage block before publishing it.
  // A conversion can update between transactions, so allow one additional read.
  // Never average or replace a low voltage with an earlier, higher voltage.
  bool readCells(uint8_t *out) {
    uint8_t previous[10],current[10];
    if(!read(0x0c,previous,10)) return false;
    for(unsigned attempt=0;attempt<2;++attempt) {
      if(!read(0x0c,current,10)) return false;
      bool same=true,valid=true;
      for(unsigned i=0;i<10;++i) {
        if(current[i]!=previous[i]) same=false;
        if((i%2)==0 && (current[i]&0xc0)) valid=false;
      }
      if(same && valid) {
        for(unsigned i=0;i<10;++i) out[i]=current[i];
        return true;
      }
      for(unsigned i=0;i<10;++i) previous[i]=current[i];
    }
    return false;
  }
  bool poll(bms::Sample &s, bool &newCurrent) {
    bms::Sample next=s;
    newCurrent=false;
    uint8_t v[10],b[2],t[2],cc[2];
    if(!read8(0,next.status)||!read8(5,next.ctrl)||!read8(1,next.balance)||
       !readCells(v)||!read(0x2a,b,2)||!read(0x2c,t,2)) return false;
    for(unsigned k=0;k<5;++k) {
      next.cellRaw[k]=(uint16_t(v[2*k]&0x3f)<<8)|v[2*k+1];
      next.cells[k]=(next.cellRaw[k]*gainUV+offsetMV*1000)/1e6f;
    }
    next.packV=(4.0f*((uint16_t(b[0])<<8)|b[1])*gainUV+5*offsetMV*1000)/1e6f;
    next.tsV=((uint16_t(t[0]&0x3f)<<8)|t[1])*382e-6f;
    next.tempC[0]=bms::ntcC(next.tsV/3.3f,0);
    next.at=millis(); next.valid=true;
    if(next.status&0x80) {
      if(!read(0x32,cc,2)||!write(0,0x80)) return false;
      next.rawCurrent=int16_t((uint16_t(cc[0])<<8)|cc[1]);
      next.rawAmps=(next.rawCurrent-cfg::CURRENT_OFFSET_COUNTS)*8.44e-6f/cfg::SHUNT_OHMS;
      next.currentAt=millis(); next.currentValid=true; newCurrent=true;
    }
    s=next;
    return true;
  }
};
