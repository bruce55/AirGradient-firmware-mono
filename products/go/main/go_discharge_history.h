#pragma once

#include "config_store.h"
#include "rtos.h"
#include <cstdint>

// Append only. The numeric codes are the on-flash schema for d1_* slots.
enum class DischargeEvent : uint8_t {
  Boot,
  Usb,
  Waiting,
  Refused,
  Started,
  Stopped,
  ClearFailed,
  Override,
  Cleared,
  Count
};
enum class DischargeReason : uint8_t {
  None,
  Reset,
  Attached,
  Detached,
  SourceUnknown,
  Delay,
  ObservationGap,
  Manual,
  Target,
  GaugeSoc,
  GaugeFlags,
  GaugeReset,
  GaugeCurrent,
  GaugeTemp,
  PackMissing,
  PackThermal,
  BatteryVoltage,
  InputVoltage,
  DieMissing,
  DieHot,
  Pmid,
  ChargerRead,
  ThermalRegulation,
  SystemRegulation,
  InputRegulation,
  SafetyTimer,
  Watchdog,
  LeaseExpired,
  Timeout,
  LeaseWrite,
  LimitOff,
  RangeChanged,
  AutoOff,
  DelayChanged,
  ManualInhibit,
  ShipMode,
  FullCharge,
  FullCancel,
  Shutdown,
  Restart,
  Ota,
  FactoryReset,
  PowerReset,
  AutoChanged,
  FullRejected,
  Count
};

struct DischargeRecord {
  static constexpr int16_t Missing = INT16_MIN;
  uint32_t seq = 0;
  uint32_t utc = 0;
  uint32_t uptime_s = 0;
  uint32_t sample_s = UINT32_MAX;
  int16_t current_ma = Missing, die_c = Missing, pack_c = Missing, gauge_c = Missing;
  int16_t battery_mv = Missing, input_mv = Missing, pmid_mv = Missing;
  int16_t reset = Missing;
  DischargeEvent event = DischargeEvent::Boot;
  DischargeReason reason = DischargeReason::None;
  int8_t usb = -1, soc = -1, target = -1;
  uint8_t origin = 0; // 0 unrelated, 1 manual, 2 automatic
  uint8_t blocked = 0, delay_h = 0;
};
static_assert(sizeof(DischargeRecord) == 40);

class GoDischargeHistory {
public:
  static constexpr size_t Capacity = 16;
  static constexpr size_t JsonSize = 128 + Capacity * 384;
  GoDischargeHistory(ConfigStore &store, int reset, bool deep_sleep);
  // Only the power service writes. Nested polls and retries defer all flash
  // work until the outermost charger operation has returned.
  struct Batch {
    GoDischargeHistory *log;
    explicit Batch(GoDischargeHistory *p) : log(p) {
      if (log)
        ++log->_depth;
    }
    ~Batch() {
      if (log && --log->_depth == 0)
        log->flush();
    }
  };
  void record(DischargeRecord r);
  bool clear();
  bool json(char *out, size_t size);
  int8_t last_usb() const { return _last_usb; }

private:
  ConfigStore &_store;
  RtosMutex _mutex;
  DischargeRecord _ring[Capacity]{};
  DischargeRecord _pending[6]{};
  size_t _depth = 0, _count = 0;
  uint32_t _latest = 0;
  int8_t _last_usb = -1;
  bool _storage_ok = true;
  void flush();
};
