/* Cell Mates automatic 5S release candidate for later, 2026-11-10 R2 startup fix.
 * Nano 33 BLE Rev2 / BQ7692006 / 1 mOhm / configured 10k B3950 probes (verify).
 * Arduino IDE: Arduino Nano 33 BLE (Arduino Mbed OS Nano Boards), ArduinoBLE.
 * Serial Monitor: 115200 baud. See the project manual for bench precautions.
 * Serial RESET SENSOR requests a guarded recovery of an isolated SENSOR latch.
 * It cannot clear other faults or directly enable outputs.
 * This firmware is not hardware-validated. BLE analog interference remains a
 * bench acceptance item; never hide it by filtering protection measurements.
 */
#include <Arduino.h>
#include <ArduinoBLE.h>
#include <mbed.h>
#include <nrf.h>
#include <USB/PluggableUSBSerial.h>
#include "Config.h"
#include "Policy.h"
#include "BQDriver.h"
#include "FaultJournal.h"
#include "CellSoc.h"

#if !defined(ARDUINO_ARDUINO_NANO33BLE)
#error Select Arduino Nano 33 BLE (Arduino Mbed OS Nano Boards).
#endif

BLEService telemetryService("d83f0001-3b8c-4b6d-8e92-67d91a9bf001");
BLECharacteristic telemetryValue("d83f0002-3b8c-4b6d-8e92-67d91a9bf001", BLERead|BLENotify,20,true);
BLECharacteristic extrasValue("d83f0003-3b8c-4b6d-8e92-67d91a9bf001", BLERead|BLENotify,20,true);
BLECharacteristic cellSocValue("d83f0005-3b8c-4b6d-8e92-67d91a9bf001", BLERead|BLENotify,20,true);
BLECharacteristic stateValue("d83f0004-3b8c-4b6d-8e92-67d91a9bf001", BLERead|BLENotify,20,true);

BQDriver bq;
FaultJournal journal;
bms::Policy policy;
bms::Sample sample;
cell_soc::Estimate cellSoc;
bms::State state=bms::State::STARTUP;
mbed::Watchdog &watchdog=mbed::Watchdog::get_instance();
mbed::Ticker startupTicker;
volatile bool startupGuardActive=false;
volatile uint32_t startupGuardAt=0;
bool startupRecovery=false;
const char *bootPhase="starting";
constexpr uint8_t BUSY_MARKER=0xb5, RECOVERY_MARKER=0xb6;
bool storageReady=false, bleReady=false, offConfirmed=false;
uint32_t savedLatches=0;
uint8_t savedTrips=0, expectedFets=0, expectedBalance=0, sequence=0;
uint32_t bootAt=0,lastPoll=0,lastAnalog=0,lastAudit=0,lastTelemetry=0,lastOffRetry=0;
uint32_t lastStep=0;
bms::Timer sensorRetryTimer;
bool manualSensorResetRequested=false;
char resetCommand[20]={};
uint8_t resetCommandLength=0;
uint16_t adcCounts[3]={};
char serialPending[768]={};
uint32_t serialLength=0, serialOffset=0;
// Numeric IDs retained for existing telemetry clients; phase 2 now means ACTIVE.
enum class BalancePhase : uint8_t { NONE, PREPARE, ACTIVE, SETTLE };
BalancePhase balancePhase=BalancePhase::NONE;
bms::Timer restTimer;
uint32_t balanceAt=0, balanceCooldownAt=0;
bool balanceCooldown=false;
unsigned balanceCell=0;
bool socKnown=false;
float socPercent=NAN;

void startupGuardKick() {
  // ISR: no I2C, flash, USB or BLE calls. Watchdog::kick is interrupt-safe.
  if(startupGuardActive && offConfirmed && !expectedFets && !expectedBalance &&
     bms::elapsed(millis(),startupGuardAt)<cfg::STARTUP_GUARD_MS) watchdog.kick();
}
void beginStartupGuard() {
  if(!offConfirmed || expectedFets || expectedBalance || startupRecovery) return;
  startupGuardAt=millis();startupGuardActive=true;
  startupTicker.attach_us(startupGuardKick,cfg::STARTUP_KICK_US);
}
void endStartupGuard() {
  startupGuardActive=false;startupTicker.detach();
}



bool turnOff() {
  offConfirmed=bq.off();
  if(offConfirmed) {
    expectedFets=0; expectedBalance=0;
    sample.ctrl=0x40; sample.balance=0;
  }
  return offConfirmed;
}

void serviceFault(uint32_t reason) {
  policy.latch(reason);
  balancePhase=BalancePhase::NONE; restTimer.active=false;
  state=bms::State::SERVICE;
  // Always attempt both paths, even when communications/storage have failed.
  if(!turnOff()) policy.latch(bms::COMMUNICATION);
}

bool persistIfChanged() {
  // Recovery restores existing records but never retries flash writes. Newly
  // observed recovery faults survive warm resets via the retained marker only.
  if(startupRecovery) return false;
  if(policy.latched==savedLatches && policy.tripCount==savedTrips) return false;
  uint32_t started=millis();
  bool balancingWasActive=balancePhase!=BalancePhase::NONE || expectedBalance;
  // Attempt verified shutdown before flash. A failed I2C path cannot establish
  // physical OFF; still preserve the service fault if storage remains available.
  if(!turnOff()) { policy.latch(bms::COMMUNICATION); state=bms::State::SERVICE; }
  balancePhase=balancingWasActive?BalancePhase::SETTLE:BalancePhase::NONE;
  restTimer.active=false;
  watchdog.kick();
  if(!storageReady || !journal.save(policy.latched,policy.tripCount)) {
    policy.latch(bms::STORAGE); state=bms::State::SERVICE; storageReady=false;
  } else {
    savedLatches=policy.latched; savedTrips=policy.tripCount;
  }
  balanceAt=millis();
  if(bms::elapsed(millis(),started)>cfg::CONTROL_GAP_MS) policy.latch(bms::SENSOR);
  state=policy.latched?bms::State::SERVICE:bms::State::SETTLING;
  watchdog.kick();
  // Never enable outputs using a sample acquired before a blocking flash write.
  // The next protection pass must acquire and evaluate a fresh snapshot first.
  return true;
}

void readAnalogTemperatures() {
  const int pins[3]={A0,A1,A2};
  for(unsigned k=0;k<3;++k) {
    analogRead(pins[k]); // Discard first sample after mux change.
    uint32_t sum=0;
    for(unsigned n=0;n<8;++n) sum+=analogRead(pins[k]);
    float counts=sum/8.0f;
    adcCounts[k]=uint16_t(lroundf(counts));
    sample.tempC[k+1]=bms::ntcC(counts/4095.0f,k+1);
  }
  sample.analogAt=millis(); sample.analogValid=true;
}

bool commandFets(uint8_t bits) {
  bits&=3;
  if(bits && startupGuardActive) {serviceFault(bms::CONFIGURATION);return false;}
  if(bits==expectedFets) return true;
  if(expectedBalance) { serviceFault(bms::CONFIGURATION); return false; }
  if(!bq.verified(5,0x40|bits)) { serviceFault(bms::OUTPUT_MISMATCH); return false; }
  expectedFets=bits; sample.ctrl=0x40|bits; offConfirmed=bits==0;
  return true;
}

bool commandBalance(uint8_t mask) {
  if(mask && startupGuardActive) {serviceFault(bms::CONFIGURATION);return false;}
  if(mask && expectedFets) { serviceFault(bms::CONFIGURATION); return false; }
  if(!bq.verified(1,mask)) { serviceFault(bms::OUTPUT_MISMATCH); return false; }
  expectedBalance=mask; sample.balance=mask;
  return true;
}

void endBalance(uint32_t now) {
  if(!commandBalance(0)) return;
  balancePhase=BalancePhase::SETTLE; balanceAt=now;
  restTimer.active=false;
}

bool loadAbsent() {
  uint8_t ctrl1;
  if(!bq.read8(4,ctrl1)) {serviceFault(bms::COMMUNICATION); return false;}
  return !(ctrl1&0x80); // Valid only with CHG_ON=0.
}

void updateBalancing(uint32_t now) {
  if(policy.active || policy.latched) {
    if(expectedBalance || balancePhase==BalancePhase::PREPARE) {
      if(!commandBalance(0)) return;
      balancePhase=BalancePhase::SETTLE; balanceAt=now;
    } else if(balancePhase==BalancePhase::SETTLE &&
              bms::elapsed(now,balanceAt)>=cfg::BALANCE_EXIT_MS) balancePhase=BalancePhase::NONE;
    restTimer.active=false;
    return;
  }
  bool eligible=bms::balanceEligible(sample,policy);
  if(balancePhase==BalancePhase::ACTIVE) {
    float low=sample.cells[0];
    for(float v:sample.cells) low=fminf(low,v);
    bool absent=loadAbsent();
    if(policy.latched) return;
    if(!eligible || !absent) {
      balanceCooldown=true; balanceCooldownAt=now;
      endBalance(now); return;
    }
    if(sample.cells[balanceCell]-low<=cfg::BALANCE_STOP_V) {
      if(bms::spread(sample)>cfg::BALANCE_START_V) {
        // Continue the session on the next high cell. Break before make; never
        // overlap channels or re-run the initial rest/preparation timers.
        unsigned next=bms::highestCell(sample);
        if(!commandBalance(0)) return;
        balanceCell=next;
        commandBalance(1u<<balanceCell);
      } else endBalance(now);
    }
    return;
  }
  if(balancePhase==BalancePhase::PREPARE) {
    if(!eligible || !loadAbsent()) {
      if(policy.latched) return;
      balanceCooldown=true; balanceCooldownAt=now;
      endBalance(now); return;
    }
    if(bms::elapsed(now,balanceAt)>=cfg::BALANCE_PREPARE_MS) {
      if(bms::spread(sample)<=cfg::BALANCE_START_V) {endBalance(now); return;}
      balanceCell=bms::highestCell(sample);
     
      if(commandBalance(1u<<balanceCell)) {
        balancePhase=BalancePhase::ACTIVE; balanceAt=now;
      }
    }
    return;
  }
  if(balancePhase==BalancePhase::SETTLE) {
    if(bms::elapsed(now,balanceAt)<cfg::BALANCE_EXIT_MS) return;
    balancePhase=BalancePhase::NONE;
  }
  if(balanceCooldown && bms::elapsed(now,balanceCooldownAt)>=60000) balanceCooldown=false;
  if(restTimer.held(!balanceCooldown && eligible && bms::spread(sample)>cfg::BALANCE_START_V,
                    now,cfg::REST_MS)) {
    if(!turnOff()) {serviceFault(bms::COMMUNICATION); return;}
    balancePhase=BalancePhase::PREPARE; balanceAt=now; restTimer.active=false;
  }
}


bool outputsMatchSnapshot() {
  uint8_t expected=expectedFets;
  if(sample.status&4) expected&=~1;
  if(sample.status&0x0b) expected&=~2;
  if(sample.status&0x30) expected=0;
  return sample.ctrl==(0x40|expected) && sample.balance==expectedBalance;
}

// An isolated, historical SENSOR latch may recover after five continuous
// seconds of fresh, plausible readings while the physical outputs remain OFF.
// Other service latches are never automatically cleared.
bool retryHistoricalSensor(uint32_t now) {
  if(!manualSensorResetRequested) return false;
  manualSensorResetRequested=false;
  if(policy.latched!=bms::SENSOR || startupRecovery || !storageReady ||
     !offConfirmed || expectedFets || expectedBalance ||
     sample.ctrl!=0x40 || sample.balance!=0 || sample.status!=0 ||
     !bq.initialized || !sample.valid || !sample.currentValid ||
     !sample.analogValid ||
     bms::elapsed(now,sample.at)>cfg::STALE_MS ||
     bms::elapsed(now,sample.currentAt)>cfg::STALE_MS ||
     bms::elapsed(now,sample.analogAt)>cfg::STALE_MS ||
     !bms::plausible(sample)) {
    sensorRetryTimer.active=false;
    return false;
  }
  // Use the full policy evaluator to reject temperature, voltage, and current
  // violations, including conditions not represented by hardware status bits.
  bms::Policy candidate=policy;
  candidate.latched=0;
  candidate.evaluate(sample,now);
  if(candidate.latched || candidate.active || candidate.tripCountChanged) {
    sensorRetryTimer.active=false;
    return false;
  }
  sensorRetryTimer.active=false;
  // Preserve the cleared state in flash before the normal supervisor can
  // consider enabling outputs. persistIfChanged() forces verified OFF and
  // invalidates this snapshot, requiring a fresh acquisition next pass.
  policy.latched=0;
  if(!persistIfChanged() || policy.latched) {
    if(!policy.latched) serviceFault(bms::STORAGE);
    return false;
  }
  bootPhase="ready";
  return true;
}

void protectionStep() {
  uint32_t start=millis();
  bool newCurrent=false;
  if(!bq.initialized) {serviceFault(bms::COMMUNICATION); return;}
  if(!bq.poll(sample,newCurrent)) {
    sample.valid=false; sample.currentValid=false;
    serviceFault(bms::COMMUNICATION); return;
  }
  if(bms::elapsed(millis(),start)>cfg::POLL_MS) {serviceFault(bms::COMMUNICATION); return;}
  uint32_t now=millis();
  // Hardware faults are allowed to clear their own FET bits; unexpected enabling,
  // CC disable, reserved bits, or unexplained disabling are service faults.
  if(!outputsMatchSnapshot()) {
    // SYS_STAT and control are separate I2C reads. A legitimate trip may arrive
    // between them. Corroborate once, keeping every fault already observed.
    uint8_t status,ctrl,bal;
    if(!bq.read8(0,status)||!bq.read8(5,ctrl)||!bq.read8(1,bal)) {
      serviceFault(bms::COMMUNICATION);return;
    }
    sample.status=(status&0xc0)|((sample.status|status)&0x3f);
    sample.ctrl=ctrl;sample.balance=bal;
    if(!outputsMatchSnapshot()) {serviceFault(bms::OUTPUT_MISMATCH);return;}
  }
  if(bms::elapsed(now,lastAudit)>=1000) {
    lastAudit=now;
    if(!bq.audit()) serviceFault(bms::CONFIGURATION);
  }
  now=millis();
  if(bms::elapsed(now,start)>cfg::CONTROL_GAP_MS) {serviceFault(bms::SENSOR);return;}
  // Latch fast hardware events even during sensor warmup.
  if(sample.status&1) serviceFault(bms::OVERCURRENT);
  if(sample.status&2) serviceFault(bms::SHORT_CIRCUIT);
  if(sample.status&0x30) serviceFault(bms::DEVICE);
  if(policy.latched) {
    retryHistoricalSensor(now);
    persistIfChanged();
    return;
  }
  sensorRetryTimer.active=false;
  if(bms::elapsed(now,bootAt)<cfg::STARTUP_MS) return;
  policy.evaluate(sample,now);
  if(policy.latched) {serviceFault(policy.latched); persistIfChanged(); return;}
  // Clear ONLY recovered OV/UV flags. Never clear current/device faults.
  uint8_t clear=0;
  if((sample.status&4) && !(policy.active&bms::OV)) clear|=4;
  if((sample.status&8) && !(policy.active&bms::UV)) clear|=8;
  if(clear) {
    uint8_t back;
    if(!bq.write(0,clear)||!bq.read8(0,back)) {serviceFault(bms::COMMUNICATION); return;}
    sample.status=back;
    // W1C readback can contain a DIFFERENT new fault (opposite voltage, SCD,
    // OCD, or device fault). Reevaluate all bits, not only the ones just cleared.
    now=millis();policy.evaluate(sample,now);
    if(policy.latched) {serviceFault(policy.latched);persistIfChanged();return;}
  }
  if(persistIfChanged()) return;
  if(policy.latched) return;
  now=millis();
  if(bms::elapsed(now,start)>cfg::CONTROL_GAP_MS) {serviceFault(bms::SENSOR);return;}
  updateBalancing(now);
  if(policy.latched) return;
  if(balancePhase==BalancePhase::NONE) commandFets(policy.fetBits());
  state=policy.latched?bms::State::SERVICE :
    balancePhase==BalancePhase::ACTIVE?bms::State::BALANCING :
    balancePhase!=BalancePhase::NONE?bms::State::SETTLING :
    policy.active?bms::State::PROTECTED:bms::State::RUNNING;
}

void put16(uint8_t *p,uint16_t v) {p[0]=v; p[1]=v>>8;}
void put32(uint8_t *p,uint32_t v) {for(unsigned i=0;i<4;++i) p[i]=v>>(8*i);}

void publishTelemetry() {
  uint32_t now=millis();
  uint8_t packet[20]={},extra[20]={},info[20]={},perCell[20]={};
  bool valid=bq.initialized && sample.valid && bms::elapsed(now,sample.at)<=cfg::STALE_MS;
  bool fresh=valid && sample.currentValid && bms::elapsed(now,sample.currentAt)<=cfg::STALE_MS;
  bool room=sample.analogValid && bms::elapsed(now,sample.analogAt)<=cfg::STALE_MS;
  for(float t:sample.tempC) room=room && isfinite(t) && t>=20 && t<=30;
  cellSoc.update(sample.cells,valid,expectedBalance || balancePhase!=BalancePhase::NONE,
                 fresh,sample.rawAmps,room);
  socPercent=cellSoc.pack();socKnown=isfinite(socPercent);
  perCell[0]=3;perCell[1]=0x53;perCell[3]=cellSoc.mask;
  for(unsigned i=0;i<5;++i)
    put16(perCell+4+2*i,(cellSoc.mask&(1u<<i))?uint16_t(lroundf(cellSoc.cells[i]*10)):0xffff);
  put16(perCell+14,socKnown?uint16_t(lroundf(socPercent*10)):0xffff);
  put16(perCell+16,uint16_t(cfg::CAPACITY_MAH));perCell[18]=cellSoc.quality;

  packet[0]=1; packet[1]=(valid?1:0)|(fresh?2:0)|((valid&&(sample.ctrl&1))?4:0)|
    ((valid&&(sample.ctrl&2))?8:0)|((state==bms::State::STARTUP||policy.active||policy.latched)?16:0);
  packet[2]=sample.status; packet[3]=++sequence;perCell[2]=sequence;
  if(valid) {
    for(unsigned k=0;k<5;++k) put16(packet+4+2*k,uint16_t(lroundf(sample.cells[k]*1000)));
    put16(packet+14,uint16_t(lroundf(sample.packV*1000)));
    float ma=sample.rawAmps*1000;
    if(fresh && isfinite(ma) && ma>=-32768 && ma<=32767) put16(packet+16,uint16_t(int16_t(lroundf(ma))));
    else packet[1]&=~2;
    put16(packet+18,uint16_t(lroundf(sample.tsV*1000)));
  }
  extra[0]=2; extra[1]=0x54; extra[2]=sequence;
  for(unsigned k=0;k<4;++k) {
    bool freshT=k==0?valid:sample.analogValid&&bms::elapsed(now,sample.analogAt)<=cfg::STALE_MS;
    if(freshT && isfinite(sample.tempC[k])) {
      extra[3]|=1u<<k;
      put16(extra+4+2*k,uint16_t(int16_t(lroundf((sample.tempC[k]*1.8f+32)*10))));
    }
  }
  put16(extra+12,socKnown?uint16_t(lroundf(socPercent*10)):0xffff);
  extra[14]=4; // Per-cell Samsung 30Q voltage curve, no current calibration required.
  put16(extra+16,uint16_t(cfg::CAPACITY_MAH));
  put16(extra+18,valid?uint16_t(lroundf(sample.tsV*1000)):0);
  info[0]=1; info[1]=sequence; info[2]=uint8_t(state);
  info[3]=(offConfirmed?1:0)|(storageReady?2:0)|(bleReady?4:0)|(startupRecovery?8:0);
  put32(info+4,policy.active); put32(info+8,policy.latched);
  info[12]=expectedBalance; info[13]=policy.tripCount;
  info[14]=expectedFets; info[15]=uint8_t(balancePhase); put32(info+16,now/1000);
  if(bleReady) {
    extrasValue.writeValue(extra,20); stateValue.writeValue(info,20);
    cellSocValue.writeValue(perCell,20);
    telemetryValue.writeValue(packet,20);
  }
  // Mbed USBSerial has no usable availableForWrite override and write() blocks.
  // Queue one line and drain with its explicit nonblocking CDC API instead.
  if(_SerialUSB.connected() && serialOffset==serialLength) {
    int n=snprintf(serialPending,sizeof(serialPending),
      "state=%u active=%08lx latch=%08lx valid=%u/%u V=%.3f,%.3f,%.3f,%.3f,%.3f Iraw=%.3f T(C)=%.1f,%.1f,%.1f,%.1f FET=%u BAL=%u OFFok=%u seq=%u Vraw=%u,%u,%u,%u,%u ADC=%u,%u,%u TS=%.4f fw=%s mode=automatic t_ms=%lu boot=%s recovery=%u Radio=%s SOC=%.1f CellSOC=%.1f,%.1f,%.1f,%.1f,%.1f SOCmode=4 SOCquality=%u capacity_mAh=%.0f\n",
      unsigned(state),static_cast<unsigned long>(policy.active),static_cast<unsigned long>(policy.latched),
      valid,fresh,
      sample.cells[0],sample.cells[1],sample.cells[2],sample.cells[3],sample.cells[4],sample.rawAmps,
      sample.tempC[0],sample.tempC[1],sample.tempC[2],sample.tempC[3],expectedFets,expectedBalance,offConfirmed,sequence,
      sample.cellRaw[0],sample.cellRaw[1],sample.cellRaw[2],sample.cellRaw[3],sample.cellRaw[4],
      adcCounts[0],adcCounts[1],adcCounts[2],sample.tsV,cfg::BUILD_ID,static_cast<unsigned long>(now),
      bootPhase,unsigned(startupRecovery),bleReady?"ON":"OFF",socPercent,cellSoc.cells[0],cellSoc.cells[1],cellSoc.cells[2],
      cellSoc.cells[3],cellSoc.cells[4],unsigned(cellSoc.quality),cfg::CAPACITY_MAH);
    if(n>0 && n<int(sizeof(serialPending))) {serialLength=n; serialOffset=0;}
  }
}

void readResetCommand() {
  // Nonblocking, bounded input; only an exact newline-terminated command works.
  for(unsigned i=0;i<32 && Serial.available();++i) {
    char c=char(Serial.read());
    if(c=='\r' || c=='\n') {
      resetCommand[resetCommandLength]='\0';
      if(strcmp(resetCommand,"RESET SENSOR")==0) {
        manualSensorResetRequested=true;
      }
      resetCommandLength=0;
    } else if(resetCommandLength<sizeof(resetCommand)-1) {
      resetCommand[resetCommandLength++]=c;
    } else resetCommandLength=0;
  }
}

void drainSerial() {
  if(!_SerialUSB.connected()) {serialLength=serialOffset=0; return;}
  if(serialOffset<serialLength) {
    uint32_t sent=0;
    _SerialUSB.send_nb(reinterpret_cast<uint8_t*>(serialPending)+serialOffset,
      serialLength-serialOffset,&sent);
    serialOffset+=sent;
  }
}

void startBle() {
  if(!cfg::ENABLE_BLE || policy.latched || startupRecovery) return;
  if(!offConfirmed) {serviceFault(bms::COMMUNICATION); return;}
  if(!startupGuardActive) {serviceFault(bms::CONFIGURATION);return;}
  if(bms::elapsed(millis(),startupGuardAt)>=cfg::STARTUP_GUARD_MS) {
    serviceFault(bms::BLE_FAILURE);return;
  }
  bootPhase="ble-init";
  bleReady=BLE.begin();
  if(!bleReady) {serviceFault(bms::BLE_FAILURE); return;}
  if(bms::elapsed(millis(),startupGuardAt)>=cfg::STARTUP_GUARD_MS) {
    bleReady=false;serviceFault(bms::BLE_FAILURE);return;
  }
  BLE.setLocalName("CellMates-BMS"); BLE.setDeviceName("CellMates-BMS");
  BLE.setAdvertisingInterval(1600); BLE.setConnectionInterval(80,160);
  BLE.setAdvertisedService(telemetryService);
  telemetryService.addCharacteristic(telemetryValue);
  telemetryService.addCharacteristic(extrasValue);
  telemetryService.addCharacteristic(stateValue);
  telemetryService.addCharacteristic(cellSocValue);
  BLE.addService(telemetryService);
  publishTelemetry(); BLE.advertise();
  if(bms::elapsed(millis(),startupGuardAt)>=cfg::STARTUP_GUARD_MS) {
    bleReady=false;serviceFault(bms::BLE_FAILURE);
  }
}

void setup() {
  // A retained recovery marker also survives warm resets that clear RESETREAS.
  bool interrupted=NRF_POWER->GPREGRET2==BUSY_MARKER || NRF_POWER->GPREGRET2==RECOVERY_MARKER;
  uint32_t resetReason=NRF_POWER->RESETREAS;
  bool watchdogReset=resetReason&(POWER_RESETREAS_DOG_Msk|POWER_RESETREAS_LOCKUP_Msk);
  startupRecovery=interrupted || watchdogReset;
  NRF_POWER->GPREGRET2=BUSY_MARKER;
  Serial.begin(115200);
  if(!watchdog.start(cfg::WATCHDOG_MS) && !watchdog.is_running()) {
    policy.latch(bms::WATCHDOG);startupRecovery=true;
  }
  analogReadResolution(12);analogReference(AR_VDD);analogAcquisitionTime(AT_40_US);
  Wire.begin();Wire.setClock(100000);
  bootPhase="bq-init";
  bool initialized=bq.begin();
  offConfirmed=initialized;
  if(!initialized) {
    serviceFault(bms::COMMUNICATION);
    // Inspecting/uploading with an absent/unpowered AFE is a startup failure,
    // not a reason to write a permanent communication latch before operation.
    startupRecovery=true;
  }
  uint32_t stored=0;uint8_t trips=0;
  bool journalRead=false;
  if(startupRecovery) {
    bootPhase="recovery";
    journalRead=journal.loadReadOnly(stored,trips);storageReady=false;
  } else {
    beginStartupGuard();bootPhase="journal-init";
    journalRead=storageReady=journal.begin(stored,trips);
  }
  policy.latched|=stored;policy.tripCount=trips;
  savedLatches=stored;savedTrips=trips;
  if(!journalRead) policy.latch(bms::STORAGE);
  if(interrupted || watchdogReset) policy.latch(bms::WATCHDOG);
  NRF_POWER->RESETREAS=resetReason;
  if(policy.latched) serviceFault(policy.latched);
  persistIfChanged();
  watchdog.kick();readAnalogTemperatures();
  startBle();
  bool startupOverBudget=startupGuardActive &&
    bms::elapsed(millis(),startupGuardAt)>=cfg::STARTUP_GUARD_MS;
  endStartupGuard(); // Must happen before normal protection can enable anything.
  if(startupOverBudget) {bleReady=false;serviceFault(bms::BLE_FAILURE);}
  persistIfChanged();
  bootPhase=startupRecovery?"recovery":policy.latched?"service":"ready";
  // TS1 updates every2s; warmup starts after all optional blocking startup work.
  bootAt=millis();lastPoll=bootAt;lastAnalog=bootAt;lastAudit=bootAt;lastStep=bootAt;
  watchdog.kick();
  NRF_POWER->GPREGRET2=startupRecovery?RECOVERY_MARKER:0;
}

void loop() {
  NRF_POWER->GPREGRET2=BUSY_MARKER;
  uint32_t now=millis();
  if(bms::elapsed(now,lastAnalog)>=cfg::ANALOG_MS) {
    lastAnalog=now; readAnalogTemperatures();
  }
  now=millis();
  if(bms::elapsed(now,lastPoll)>=cfg::POLL_MS) {
    if(state!=bms::State::STARTUP && bms::elapsed(now,lastStep)>cfg::CONTROL_GAP_MS)
      serviceFault(bms::SENSOR);
    lastPoll=now;
    protectionStep(); lastStep=millis();
    persistIfChanged();
  }
  if(policy.latched && !offConfirmed && bms::elapsed(now,lastOffRetry)>=1000) {
    lastOffRetry=now; turnOff();
  }
  // Optional transports only run with at least 20 ms before the next scheduled
  // acquisition. They cannot bypass the supervisor and do not refresh the WDT.
  if(bms::elapsed(millis(),lastPoll)<cfg::POLL_MS-20) {
    if(bleReady) BLE.poll();
    if(bms::elapsed(millis(),lastTelemetry)>=1000 &&
       bms::elapsed(millis(),lastPoll)<cfg::POLL_MS-20) {
      lastTelemetry=millis(); publishTelemetry();
    }
    readResetCommand();
    drainSerial();
  }
  if(bms::elapsed(millis(),lastStep)<=cfg::CONTROL_GAP_MS) watchdog.kick();
  NRF_POWER->GPREGRET2=startupRecovery?RECOVERY_MARKER:0;
}
