#include "go_discharge_history.h"
#include "go_type_helpers.hpp"
#include <cstdio>
#include <ctime>
#include <cstring>

namespace {
constexpr const char *events[] = {"boot",    "usb",          "waiting",  "refused", "started",
                                  "stopped", "clear_failed", "override", "cleared"};
constexpr const char *reasons[] = {"none",
                                   "reset",
                                   "attached",
                                   "detached",
                                   "source_unknown",
                                   "delay",
                                   "observation_gap",
                                   "manual",
                                   "target",
                                   "gauge_soc",
                                   "gauge_flags",
                                   "gauge_reset",
                                   "gauge_current",
                                   "gauge_temp",
                                   "pack_missing",
                                   "pack_thermal",
                                   "battery_voltage",
                                   "input_voltage",
                                   "die_missing",
                                   "die_hot",
                                   "pmid",
                                   "charger_read",
                                   "thermal_regulation",
                                   "system_regulation",
                                   "input_regulation",
                                   "safety_timer",
                                   "watchdog",
                                   "lease_expired",
                                   "timeout",
                                   "lease_write",
                                   "limit_off",
                                   "range_changed",
                                   "auto_off",
                                   "delay_changed",
                                   "manual_inhibit",
                                   "ship_mode",
                                   "full_charge",
                                   "full_cancel",
                                   "shutdown",
                                   "restart",
                                   "ota",
                                   "factory_reset",
                                   "power_reset",
                                   "auto_changed",
                                   "full_rejected"};
static_assert(sizeof(events) / sizeof(*events) == static_cast<size_t>(DischargeEvent::Count));
static_assert(sizeof(reasons) / sizeof(*reasons) == static_cast<size_t>(DischargeReason::Count));
void key(char *name, size_t i) { snprintf(name, 12, "d1_%02u", static_cast<unsigned>(i)); }
bool lock(RtosMutex &m) {
#ifndef TEST_HOST
  if (!m.is_valid())
    return false;
#endif
  return m.lock();
}
} // namespace

GoDischargeHistory::GoDischargeHistory(ConfigStore &store, int reset, bool deep_sleep)
    : _store(store) {
  for (size_t i = 0; i < Capacity; ++i) {
    char name[12];
    key(name, i);
    DischargeRecord r{};
    const auto result = store.get_blob(name, &r, sizeof(r));
    if (result == ConfigStoreResult::NOT_FOUND)
      continue;
    if (result != ConfigStoreResult::OK || !r.seq || r.seq % Capacity != i ||
        r.event >= DischargeEvent::Count || r.reason >= DischargeReason::Count || r.origin > 2) {
      _storage_ok = false;
      continue;
    }
    _ring[i] = r;
    if (r.seq > _latest)
      _latest = r.seq;
  }
  // Routine deep-sleep wakes are not unexpected resets. Do not fabricate
  // an unplug, a stop, or a new attach on every measurement wake.
  if (deep_sleep) {
    if (_latest)
      _last_usb = _ring[_latest % Capacity].usb;
  } else {
    DischargeRecord boot{};
    boot.reason = DischargeReason::Reset;
    boot.reset = reset;
    record(boot);
  }
}

void GoDischargeHistory::record(DischargeRecord r) {
  if (_count == sizeof(_pending) / sizeof(*_pending))
    return;
  const auto t = time(nullptr);
  if (is_utc_time_valid(t) && t <= UINT32_MAX)
    r.utc = t;
  r.uptime_s = RTOS::get_time_ms() / 1000;
  _last_usb = r.usb;
  _pending[_count++] = r;
  if (!_depth)
    flush();
}

void GoDischargeHistory::flush() {
  for (size_t i = 0; i < _count; ++i) {
    auto &r = _pending[i];
    r.seq = _latest + 1;
    const auto slot = r.seq % Capacity;
    char name[12];
    key(name, slot);
    const bool saved = _store.set_blob(name, &r, sizeof(r)) == ConfigStoreResult::OK &&
                       _store.commit() == ConfigStoreResult::OK;
    if (!lock(_mutex))
      break;
    _storage_ok &= saved;
    _ring[slot] = r;
    _latest = r.seq;
    _mutex.unlock();
  }
  _count = 0;
}

bool GoDischargeHistory::clear() {
  bool ok = true;
  for (size_t i = 0; i < Capacity; ++i) {
    char name[12];
    key(name, i);
    ok &= _store.erase(name) != ConfigStoreResult::ERROR;
  }
  ok &= _store.commit() == ConfigStoreResult::OK;
  if (!lock(_mutex))
    return false;
  for (auto &r : _ring)
    r = {};
  _latest = 0;
  _storage_ok = ok;
  _mutex.unlock();
  return ok;
}

bool GoDischargeHistory::json(char *out, size_t size) {
  if (!out || !size || !lock(_mutex))
    return false;
  DischargeRecord snapshot[Capacity];
  memcpy(snapshot, _ring, sizeof(snapshot));
  const auto latest = _latest;
  const bool ok = _storage_ok;
  _mutex.unlock();
  size_t used = 0;
  auto append = [&](const char *fmt, auto... args) {
    const int n = snprintf(out + used, size - used, fmt, args...);
    if (n < 0 || static_cast<size_t>(n) >= size - used)
      return false;
    used += n;
    return true;
  };
  if (!append(R"({"storage_ok":%s,"events":[)", ok ? "true" : "false"))
    return false;
  bool first = true;
  for (size_t n = Capacity; n > 0; --n) {
    if (n > latest)
      continue;
    const auto seq = latest - n + 1;
    const auto &r = snapshot[seq % Capacity];
    if (r.seq != seq)
      continue;
    if (!append(
            R"(%s{"seq":%u,"event":"%s","reason":"%s","mode":%s,"uptime_s":%u,"usb":%s,"auto_blocked":%s)",
            first ? "" : ",", unsigned(r.seq), events[static_cast<unsigned>(r.event)],
            reasons[static_cast<unsigned>(r.reason)],
            r.origin == 1   ? "\"manual\""
            : r.origin == 2 ? "\"auto\""
                            : "null",
            unsigned(r.uptime_s),
            r.usb < 0 ? "null"
            : r.usb   ? "true"
                      : "false",
            r.blocked ? "true" : "false"))
      return false;
    first = false;
    auto field = [&](const char *k, int64_t v, int64_t missing = DischargeRecord::Missing) {
      return v == missing ? append(",\"%s\":null", k)
                          : append(",\"%s\":%lld", k, static_cast<long long>(v));
    };
    if (!field("utc", r.utc, 0) || !field("reset_code", r.reset) ||
        !field("sample_age_s", r.sample_s == UINT32_MAX ? -1 : r.uptime_s - int64_t(r.sample_s),
               -1) ||
        !field("target", r.target, -1) || !field("delay_h", r.delay_h, 0) ||
        !field("soc", r.soc, -1) || !field("fg_ma", r.current_ma) || !field("pack_c", r.pack_c) ||
        !field("die_c", r.die_c) || !field("gauge_c", r.gauge_c) ||
        !field("bat_mv", r.battery_mv) || !field("vbus_mv", r.input_mv) ||
        !field("pmid_mv", r.pmid_mv) || !append("}"))
      return false;
  }
  return append("]}");
}
