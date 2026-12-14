#pragma once
#include <mbed.h>
#include "JournalRecord.h"

// Dedicated last two 4 KiB sectors on the nRF52840. Never call any other
// flash filesystem/KVStore in this sketch. Runtime image-boundary check prevents
// erasing an oversized application. Uploaders may erase this area: see README.
class FaultJournal {
  mbed::FlashIAP flash;
  static constexpr uint32_t BASE=0xfe000, SECTOR=4096;
  int current=-1;
  uint32_t generation=0;
  bool usable=false;
public:
  bool loadReadOnly(uint32_t &latched, uint8_t &trips) {
    usable=false;
    // Pinned core 4.6.0 FlashIAP::read locks its mutex, then delegates to a
    // memory-mapped HAL memcpy (no NVMC/init). Recovery can restore old records
    // without repeating flash initialization. See the R2 startup notes.
    if(FLASHIAP_APP_ROM_END_ADDR>BASE) return false;
    current=-1;generation=0;
    bms::JournalRecord r[2];
    for(unsigned i=0;i<2;++i) {
      if(flash.read(&r[i],BASE+i*SECTOR,sizeof(r[i]))!=0) return false;
      if(!bms::recordValid(r[i]) && !bms::recordBlank(r[i])) return false;
      if(bms::recordValid(r[i]) && (current<0 || int32_t(r[i].generation-generation)>0)) {
        current=i; generation=r[i].generation;
      }
    }
    if(current>=0) { latched=r[current].latched; trips=r[current].trips; return true; }
    latched=0; trips=0;
    return true;
  }
  bool begin(uint32_t &latched, uint8_t &trips) {
    usable=false;
    if (FLASHIAP_APP_ROM_END_ADDR>BASE || flash.init()!=0) return false;
    if (flash.get_flash_start()!=0 || flash.get_flash_size()!=0x100000 ||
        flash.get_sector_size(BASE)!=SECTOR || flash.get_sector_size(BASE+SECTOR)!=SECTOR ||
        flash.get_page_size()==0 || sizeof(bms::JournalRecord)%flash.get_page_size()!=0) return false;
    if(!loadReadOnly(latched,trips)) return false;
    usable=true;
    // Blank storage needs no zero-fault write. First actual fault/count change
    // is the first persistence operation.
    return true;
  }
  bool save(uint32_t latched, uint8_t trips) {
    if(!usable) return false;
    unsigned next=current==0?1:0;
    bms::JournalRecord r={0x434d4253u,1,generation+1,latched,trips,{0,0},0};
    r.crc=bms::recordCrc(r);
    uint32_t address=BASE+next*SECTOR;
    // The other valid sector is retained throughout erase/program/readback.
    if(flash.erase(address,SECTOR)!=0 || flash.program(&r,address,sizeof(r))!=0) return false;
    bms::JournalRecord back;
    if(flash.read(&back,address,sizeof(back))!=0 || memcmp(&r,&back,sizeof(r))!=0) return false;
    current=next; generation=r.generation;
    return true;
  }
};
