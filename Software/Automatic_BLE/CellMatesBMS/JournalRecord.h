#pragma once
#include <stdint.h>
#include <stddef.h>

namespace bms {
struct JournalRecord {
  uint32_t magic, version, generation, latched, trips, reserved[2], crc;
};
static_assert(sizeof(JournalRecord)==32,"Journal layout changed");
inline uint32_t recordCrc(const JournalRecord &r) {
  uint32_t crc=0xffffffffu;
  const uint8_t *p=reinterpret_cast<const uint8_t *>(&r);
  for (unsigned i=0;i<offsetof(JournalRecord,crc);++i) {
    crc^=p[i];
    for(unsigned b=0;b<8;++b) crc=(crc>>1) ^ ((crc&1)?0xedb88320u:0);
  }
  return ~crc;
}
inline bool recordValid(const JournalRecord &r) {
  return r.magic==0x434d4253u && r.version==1 && r.trips<=255 && r.crc==recordCrc(r);
}
inline bool recordBlank(const JournalRecord &r) {
  const uint8_t *p=reinterpret_cast<const uint8_t *>(&r);
  for(unsigned i=0;i<sizeof(r);++i) if(p[i]!=0xff) return false;
  return true;
}
}
