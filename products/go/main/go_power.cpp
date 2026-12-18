/**
 * AirGradient Go — Power Management Service implementation
 *
 * AirGradient
 * https://airgradient.com
 *
 * CC BY-SA 4.0 Attribution-ShareAlike 4.0 International License
 */

// ---------------------------------------------------------------------------
// Platform compatibility — RTC_DATA_ATTR
//
// On ESP-IDF, RTC_DATA_ATTR places a variable in RTC slow memory so it
// survives deep sleep.  In host test builds the attribute does not exist;
// define it away so the translation unit compiles as a regular static.
// ---------------------------------------------------------------------------

#if !defined(TEST_HOST) && defined(__has_include)
#if __has_include("esp_attr.h")
#include "esp_attr.h"
#endif
#endif

#ifndef RTC_DATA_ATTR
#define RTC_DATA_ATTR
#endif

// ---------------------------------------------------------------------------
// Platform compatibility — ESP-IDF sleep APIs
// ---------------------------------------------------------------------------

#ifndef TEST_HOST
#include "driver/gpio.h"
#include "driver/rtc_io.h"
#include "esp_sleep.h"
#include "esp_system.h"
#endif

#include "go_power.h"
#include "go_runtime_policy.h"

#include "go_board.h"

#include "hal/fuel_gauge_device.h"

#include <algorithm>
#include <cinttypes>
#include <cstdio>
#include <cmath>
#include <cstring>

#include "ag_log.h"
#include "airgradient_watchdog.h"
#include "common.h"
#include "rtos.h"

static constexpr const char *TAG = "PowerService";

// ---------------------------------------------------------------------------
// FG flag decode helper
// ---------------------------------------------------------------------------

/// Format active BQ27427 Flags() bits as a compact string.
/// Output: "0x01A9[FC|CHG|OCVTAKEN|DSG]" — raw hex followed by active-bit
/// names in brackets.  When no bits are active the bracket part is "[-]".
/// @param flags  Raw 16-bit Flags() register value.
/// @param buf    Destination buffer (caller-owned).
/// @param len    Size of @p buf in bytes.
/// @return       @p buf (for direct use in printf-style calls).
static char *fmt_fg_flags(uint16_t flags, char *buf, size_t len) {
  // Raw hex prefix.
  int pos = snprintf(buf, len, "0x%04X[", flags);
  if (pos < 0 || static_cast<size_t>(pos) >= len) {
    return buf;
  }

  struct BitName {
    uint16_t mask;
    const char *name;
  };
  static constexpr BitName FLAG_BITS[] = {
      {FgFlags::FC, "FC"},       {FgFlags::CHG, "CHG"},     {FgFlags::OCVTAKEN, "OCVTAKEN"},
      {FgFlags::ITPOR, "ITPOR"}, {FgFlags::CFGUP, "CFGUP"}, {FgFlags::BAT_DET, "BAT_DET"},
      {FgFlags::DSG, "DSG"},
  };

  bool first = true;
  for (const auto &b : FLAG_BITS) {
    if (flags & b.mask) {
      pos += snprintf(buf + pos, len - static_cast<size_t>(pos), "%s%s", first ? "" : "|", b.name);
      if (static_cast<size_t>(pos) >= len) {
        return buf;
      }
      first = false;
    }
  }

  if (first) {
    pos += snprintf(buf + pos, len - static_cast<size_t>(pos), "-");
  }

  snprintf(buf + pos, len - static_cast<size_t>(pos), "]");
  return buf;
}

// ---------------------------------------------------------------------------
// RTC state storage
//
// These two variables live in RTC slow memory (survives deep sleep).
// Under TEST_HOST the RTC_DATA_ATTR is defined away, making them ordinary
// file-scope statics with the same semantics for unit testing.
// ---------------------------------------------------------------------------

RTC_DATA_ATTR static RtcAppState s_rtc_state;
RTC_DATA_ATTR static bool s_rtc_state_valid = false;
RTC_DATA_ATTR static int s_latch_target = 60;
// Preserve a veto across deep sleep, never a request or a start timestamp.
RTC_DATA_ATTR static bool s_auto_blocked = false;
RTC_DATA_ATTR static bool s_charge_limit_latched = false;
RTC_DATA_ATTR static bool s_charge_limit_thermal_block = false;
RTC_DATA_ATTR static uint64_t s_charge_check_deadline_ms = 0;

// ---------------------------------------------------------------------------
// Construction
// ---------------------------------------------------------------------------

PowerService::PowerService(BmsDevice *bms, const gpio::Hal &gpio, const Config &config,
                           bool charge_enabled)
    : _bms(bms), _gpio(gpio), _config(config), _applied_charge_enabled(charge_enabled) {
  _blocked = s_auto_blocked;
}

void PowerService::set_bms(BmsDevice *bms, bool charge_enabled) {
  _bms = bms;
  _applied_charge_enabled = charge_enabled;
}

void PowerService::set_fuel_gauge(FuelGaugeDevice *fg) { _fg = fg; }

// ---------------------------------------------------------------------------
// BMS operations
// ---------------------------------------------------------------------------

namespace {
using Reason = DischargeReason;
using Entry = DischargeEvent;
Reason charger_fault(const BmsStatus &status) {
  if (status.power_source == BmsPowerSource::Unknown)
    return Reason::ChargerRead;
  if (!bms_power_source_has_external_input(status.power_source))
    return Reason::Detached;
  if (!status.is_charging_state_valid())
    return Reason::ChargerRead;
  if (status.watchdog_expired)
    return Reason::Watchdog;
  if (status.safety_timer_expired)
    return Reason::SafetyTimer;
  if (status.thermal_regulation)
    return Reason::ThermalRegulation;
  if (status.vsys_regulation)
    return Reason::SystemRegulation;
  if (status.input_voltage_regulation)
    return Reason::InputRegulation;
  return Reason::None;
}
} // namespace

void PowerService::note(Entry event, Reason reason, uint8_t origin) {
  if (!_history)
    return;
  auto record = _sample;
  record.event = event;
  record.reason = reason;
  record.origin = origin;
  record.target = _charge_limit_enabled ? _target : -1;
  record.delay_h = _auto ? _delay_ms / 3600000 : 0;
  record.blocked = _sample.usb != 0 && _blocked;
  _history->record(record);
}

void PowerService::set_charge_limit_enabled(bool enabled, int target, bool automatic, int hours) {
  const bool range_changed = _charge_limit_enabled != enabled || _target != target;
  const uint64_t delay = hours * 3600000ULL;
  automatic &= enabled;
  if (!range_changed && automatic == _auto && delay == _delay_ms)
    return;
  const Reason change = !enabled             ? Reason::LimitOff
                        : range_changed      ? Reason::RangeChanged
                        : _auto != automatic ? (automatic ? Reason::AutoChanged : Reason::AutoOff)
                                             : Reason::DelayChanged;
  _refused = false;
  _since.reset();
  _remaining_ms = _delay_ms = delay;
  _auto = automatic;
  _eligible = false;
  if (range_changed) {
    _full = false;
    _charge_limit_enabled = enabled;
    _target = target;
    _charge_limit_soc_valid = false;
    _charge_limit_latched = enabled && s_latch_target == target && s_charge_limit_latched;
    _thermal_charge_disabled |= enabled && s_charge_limit_thermal_block;
    if (!enabled) {
      s_charge_limit_latched = false;
      s_charge_limit_thermal_block = false;
    }
  }
  if (discharge_to_limit_pending())
    stop_discharge_to_limit(change);
}

void PowerService::observe_usb(BmsPowerSource source) {
  _usb = bms_power_source_has_external_input(source);
  _sample.usb = source == BmsPowerSource::Unknown ? -1 : (_usb ? 1 : 0);
  if (_history && _sample.usb != _history->last_usb()) {
    note(Entry::Usb,
         source == BmsPowerSource::Unknown ? Reason::SourceUnknown
         : _usb                            ? Reason::Attached
                                           : Reason::Detached,
         0);
  }
  if (!_usb) {
    _eligible = false;
    _since.reset();
    _remaining_ms = _delay_ms;
    if (source != BmsPowerSource::Unknown)
      _blocked = false;
    if (_full) {
      _full = false;
      reconcile_charging();
    }
    return;
  }
  if (!_auto && !_full)
    return;
  const uint64_t now = RTOS::get_time_ms();
  // A missed full poll breaks continuity. Never count sleep or stalled time.
  constexpr uint64_t MAX_GAP_MS = CHARGE_CHECK_INTERVAL_MS + 5000;
  if (!_since || now - _last_usb_ms > MAX_GAP_MS) {
    if (_since && _full) {
      _full = false;
      reconcile_charging();
    }
    _refused = false;
    if (_auto && !_blocked && !_full)
      note(Entry::Waiting, _since ? Reason::ObservationGap : Reason::Delay, 2);
    _since = now;
  }
  _last_usb_ms = now;
  const auto elapsed = now - *_since;
  _remaining_ms = elapsed >= _delay_ms ? 0 : _delay_ms - elapsed;
}

bool PowerService::set_charge_full(bool enable) {
  GoDischargeHistory::Batch batch(_history);
  if (!enable) {
    note(Entry::Override, Reason::FullCancel, 1);
    _full = false;
    reconcile_charging();
    return true;
  }
  if (!_charge_limit_enabled || !_bms)
    return false;
  _blocked = true;
  // Always clear and read back the interlock, even after an uncertain write.
  const bool pending = discharge_to_limit_pending();
  _stop_reason = Reason::FullCharge;
  _discharge_state = DischargeState::Stopping;
  if (!_bms->set_battery_discharge_lease(false)) {
    note(Entry::ClearFailed, _stop_reason, _origin);
    return false;
  }
  if (pending)
    note(_recorded_active ? Entry::Stopped : Entry::Cleared, _stop_reason, _origin);
  _recorded_active = false;
  _origin = 0;
  _discharge_state = DischargeState::Idle;
  _applied_charge_enabled = false;
  const auto s = poll_bms();
  if (!_usb || !_charge_limit_soc_valid || !s.charger_status.is_charging_state_valid() ||
      s.charger_status.watchdog_expired || s.charger_status.safety_timer_expired ||
      !s.telemetry.is_battery_temperature_valid() || _thermal_charge_disabled ||
      _manual_charge_disabled || s.ship_mode_request != ShipModeRequest::None) {
    note(Entry::Override, Reason::FullRejected, 1);
    return false;
  }
  _full = true;
  _blocked = true;
  _last_usb_ms = RTOS::get_time_ms();
  _since = _last_usb_ms;
  reconcile_charging();
  if (_applied_charge_enabled != true) {
    _full = false;
    reconcile_charging();
  }
  note(Entry::Override, _full ? Reason::FullCharge : Reason::FullRejected, 1);
  return _full;
}

bool PowerService::charge_limit_inhibits_charging() const {
  return !_full && _charge_limit_enabled && (_charge_limit_latched || !_charge_limit_soc_valid);
}

bool PowerService::charge_limit_paused() const {
  return charge_limit_inhibits_charging() && _applied_charge_enabled == false;
}

void PowerService::reconcile_charging() {
  const bool enable =
      !_manual_charge_disabled && !_thermal_charge_disabled && !charge_limit_inhibits_charging();
  if (_bms != nullptr && !discharge_to_limit_pending() && _applied_charge_enabled != enable) {
    if (_bms->set_charge_enable(enable)) {
      _applied_charge_enabled = enable;
    } else {
      _applied_charge_enabled.reset();
    }
  }
}

bool PowerService::start_discharge_to_limit() {
  if (_full || !_charge_limit_enabled || _bms == nullptr || discharge_to_limit_pending()) {
    return false;
  }
  _origin = 1;
  _discharge_state = DischargeState::Starting;
  _discharge_started_ms = RTOS::get_time_ms();
  (void)poll_bms();
  return _discharge_state == DischargeState::Active;
}

bool PowerService::stop_discharge_to_limit(Reason reason) {
  if (!discharge_to_limit_pending()) {
    return true;
  }
  const bool retry = _discharge_state == DischargeState::Stopping;
  if (!retry)
    _stop_reason = reason;
  _blocked = _usb || _blocked;
  _discharge_state = DischargeState::Stopping;
  if (_bms == nullptr || !_bms->set_battery_discharge_lease(false)) {
    if (!retry)
      note(Entry::ClearFailed, _stop_reason, _origin);
    return false;
  }
  AG_LOGI(TAG, "Battery discharge stopped");
  _discharge_state = DischargeState::Idle;
  _applied_charge_enabled = false; // The stop write also clears EN_CHG.
  reconcile_charging();
  note(_recorded_active ? Entry::Stopped : Entry::Cleared, _stop_reason, _origin);
  _recorded_active = false;
  _origin = 0;
  return true;
}

DischargeReason PowerService::discharge_condition(const PowerSnapshot &s) const {
  // Conservative operating envelope for this optional BAT-sink use.
  constexpr float MIN_BATTERY_V = 3.5f;
  constexpr float MAX_BATTERY_V = 4.25f;
  constexpr float MIN_INPUT_V = 4.5f;
  constexpr float MAX_INPUT_V = 5.5f;
  constexpr int16_t MAX_DIE_TEMPERATURE_C = 65;
  const auto &t = s.telemetry;
  const auto &b = s.charger_status;
  const auto fault = charger_fault(b);
  if (fault != Reason::None)
    return fault;
  if (!_charge_limit_enabled)
    return Reason::LimitOff;
  if (_manual_charge_disabled)
    return Reason::ManualInhibit;
  if (s.ship_mode_request != ShipModeRequest::None)
    return Reason::ShipMode;
  if (!t.is_battery_temperature_valid())
    return Reason::PackMissing;
  if (_thermal_charge_disabled)
    return Reason::PackThermal;
  if (s.battery_percent_source != BatteryPercentSource::FuelGauge)
    return Reason::GaugeSoc;
  if (s.fg_soc_percent <= _target)
    return Reason::Target;
  if (s.fg_current_ma == BmsInvalid::CURRENT_MA)
    return Reason::GaugeCurrent;
  if (!(s.fg_internal_temperature_c > BmsInvalid::FG_TEMP_C))
    return Reason::GaugeTemp;
  if (s.fg_flags & (FgFlags::ITPOR | FgFlags::CFGUP))
    return Reason::GaugeReset;
  if (!(t.battery_voltage >= MIN_BATTERY_V && t.battery_voltage <= MAX_BATTERY_V))
    return Reason::BatteryVoltage;
  if (!(t.charging_voltage >= MIN_INPUT_V && t.charging_voltage <= MAX_INPUT_V))
    return Reason::InputVoltage;
  if (t.die_temperature_c == BmsInvalid::TEMPERATURE_C)
    return Reason::DieMissing;
  if (t.die_temperature_c > MAX_DIE_TEMPERATURE_C)
    return Reason::DieHot;
  if (t.pmid_voltage_mv == BmsInvalid::VOLTAGE_MV || t.pmid_voltage_mv < PMID_HEALTHY_MIN_MV)
    return Reason::Pmid;
  return Reason::None;
}

void PowerService::update_discharge_to_limit(const PowerSnapshot &snapshot, bool fg_flags_ok) {
  if (!discharge_to_limit_pending()) {
    return;
  }
  constexpr uint64_t MAX_DISCHARGE_MS = 60ULL * 60 * 60 * 1000;
  const bool starting = _discharge_state == DischargeState::Starting;
  const auto now = RTOS::get_time_ms();
  auto reason = !fg_flags_ok ? Reason::GaugeFlags : discharge_condition(snapshot);
  if (reason == Reason::None && now - _discharge_started_ms >= MAX_DISCHARGE_MS)
    reason = Reason::Timeout;
  if (reason == Reason::None && !starting && now - _last_lease_ms >= LEASE_MS)
    reason = Reason::LeaseExpired;
  if (_discharge_state == DischargeState::Stopping || reason != Reason::None) {
    if (starting) {
      _discharge_state = DischargeState::Idle; // No sink write was attempted.
      note(Entry::Refused, reason, _origin);
      _origin = 0;
    } else {
      (void)stop_discharge_to_limit(reason);
    }
    return;
  }

  if (!_bms->set_battery_discharge_lease(true)) {
    // The write may have reached the chip even if the acknowledgement failed.
    if (starting)
      note(Entry::Refused, Reason::LeaseWrite, _origin);
    (void)stop_discharge_to_limit(Reason::LeaseWrite);
    return;
  }
  _applied_charge_enabled = false;
  _last_lease_ms = now;
  _discharge_state = DischargeState::Active;
  if (starting) {
    _recorded_active = true;
    note(Entry::Started, _origin == 1 ? Reason::Manual : Reason::Delay, _origin);
    AG_LOGI(TAG, "Battery discharge started at %u%%", snapshot.fg_soc_percent);
  }
}

PowerSnapshot PowerService::poll_bms(bool pm_invalid_hint) {
  GoDischargeHistory::Batch batch(_history);
  PowerSnapshot status{};

  bool telemetry_ok = false;
  BmsTelemetry telemetry{};
  if (_bms != nullptr && _bms->read_telemetry(telemetry)) {
    telemetry_ok = true;
    if (telemetry.is_battery_voltage_valid()) {
      status.battery_voltage = telemetry.battery_voltage;
    }
    if (telemetry.is_charging_voltage_valid()) {
      status.charging_voltage = telemetry.charging_voltage;
    }
    status.telemetry = telemetry;
  } else {
    AG_LOGW(TAG, "poll_bms: read_telemetry() failed");
  }

  // --- FG snapshot (V1 path) ---
  // Reads are independent; partial failures leave individual fields at
  // their invalid sentinels.
  bool fg_soc_ok = false;
  bool fg_flags_ok = false;
  uint8_t fg_soc = BmsInvalid::SOC_PERCENT;
  if (_fg != nullptr && _fg->ready()) {
    fg_soc_ok = _fg->read_soc_percent(fg_soc) && fg_soc <= 100;
    if (fg_soc_ok) {
      status.fg_soc_percent = fg_soc;
    }

    uint16_t fg_mv = BmsInvalid::VOLTAGE_MV;
    if (_fg->read_voltage_mv(fg_mv)) {
      status.fg_voltage_mv = fg_mv;
    }

    int16_t fg_ma = BmsInvalid::CURRENT_MA;
    if (_fg->read_average_current_ma(fg_ma)) {
      status.fg_current_ma = fg_ma;
    }

    int16_t fg_pw = BmsInvalid::POWER_MW;
    if (_fg->read_average_power_mw(fg_pw)) {
      status.fg_power_mw = fg_pw;
    }

    uint16_t fg_rem = BmsInvalid::CAPACITY_MAH;
    if (_fg->read_remaining_capacity_mah(fg_rem)) {
      status.fg_remaining_capacity_mah = fg_rem;
    }

    uint16_t fg_fcc = BmsInvalid::CAPACITY_MAH;
    if (_fg->read_full_charge_capacity_mah(fg_fcc)) {
      status.fg_full_charge_capacity_mah = fg_fcc;
    }

    float fg_tc = BmsInvalid::FG_TEMP_C;
    if (_fg->read_internal_temperature_c(fg_tc)) {
      status.fg_internal_temperature_c = fg_tc;
    }

    uint16_t fg_fl = 0;
    fg_flags_ok = _fg->read_flags(fg_fl);
    if (fg_flags_ok) {
      status.fg_flags = fg_fl;
    }
  }

  // --- SOC source preference: FG first; BQ25629 voltage estimate fallback ---
  if (fg_soc_ok) {
    status.battery_percentage = static_cast<float>(fg_soc);
    status.battery_percent_source = BatteryPercentSource::FuelGauge;
  } else {
    float pct = -1.0f;
    if (_bms != nullptr && _bms->get_battery_percentage(&pct)) {
      status.battery_percentage = pct;
      status.battery_percent_source = BatteryPercentSource::BatteryCharger;
    }
  }
  status.critical =
      (status.battery_percentage >= 0.0f && status.battery_percentage < BATTERY_CRITICAL_PERCENT);

  bool status_ok = false;
  BmsStatus bms_status{};
  if (_bms != nullptr && _bms->read_status(bms_status)) {
    status_ok = true;
    status.charging_status = bms_status.charging_state;
    status.charger_status = bms_status;
  }

  _log_poll_snapshot(status);

  // PMID boost recovery (safety net): re-kick if vpmid collapsed on battery.
  if (status_ok && telemetry_ok) {
    rekick_pmid_if_collapsed(telemetry, bms_status.power_source);
  }

  // -------------------------------------------------------------------------
  // EDV (over-discharge) trip — gated on explicit "on-battery" status
  // -------------------------------------------------------------------------
  {
    const bool on_battery = status_ok && (bms_status.power_source == BmsPowerSource::None ||
                                          bms_status.power_source == BmsPowerSource::OtgMode);

    if (on_battery && telemetry_ok && telemetry.is_battery_voltage_valid() &&
        telemetry.battery_voltage < EDV_SHIP_THRESHOLD_V) {
      ++_edv_low_count;
    } else {
      _edv_low_count = 0;
    }

    if (_edv_low_count >= EDV_SHIP_DEBOUNCE_SAMPLES) {
      AG_LOGW(TAG, "EDV trip: cell %.2fV < %.1fV for %d polls -> requesting ship mode",
              telemetry.battery_voltage, EDV_SHIP_THRESHOLD_V, _edv_low_count);
      status.ship_mode_request = ShipModeRequest::OverDischarge;
    }
  }

  // -------------------------------------------------------------------------
  // Battery temperature protection
  // -------------------------------------------------------------------------
  const bool battery_temperature_valid = telemetry_ok && telemetry.is_battery_temperature_valid();
  if (!battery_temperature_valid) {
    if (!_thermal_charge_disabled) {
      AG_LOGW(TAG, "battery temperature invalid -> disable charging");
      _thermal_charge_disabled = true;
    }
  } else {
    const int16_t batt_temp = telemetry.battery_temperature_c;
    const bool discharge_allowed =
        batt_temp >= DISCHARGE_MIN_TEMPERATURE_C && batt_temp <= DISCHARGE_MAX_TEMPERATURE_C;
    const bool charge_allowed =
        batt_temp >= CHARGE_MIN_TEMPERATURE_C && batt_temp <= CHARGE_MAX_TEMPERATURE_C;
    const bool charge_recovery_allowed = batt_temp >= CHARGE_RECOVERY_MIN_TEMPERATURE_C &&
                                         batt_temp <= CHARGE_RECOVERY_MAX_TEMPERATURE_C;

    if (!discharge_allowed) {
      AG_LOGW(TAG,
              "battery temperature %d°C outside discharge range %d-%d°C -> requesting "
              "ship mode",
              batt_temp, DISCHARGE_MIN_TEMPERATURE_C, DISCHARGE_MAX_TEMPERATURE_C);
      status.ship_mode_request = batt_temp < DISCHARGE_MIN_TEMPERATURE_C
                                     ? ShipModeRequest::UnderTemperature
                                     : ShipModeRequest::OverTemperature;
    }
    if (!charge_allowed && !_thermal_charge_disabled) {
      AG_LOGW(TAG, "battery temperature %d°C outside charge range %d-%d°C -> disable charging",
              batt_temp, CHARGE_MIN_TEMPERATURE_C, CHARGE_MAX_TEMPERATURE_C);
      _thermal_charge_disabled = true;
    } else if (charge_recovery_allowed && _thermal_charge_disabled) {
      AG_LOGI(TAG, "battery temperature recovered to %d°C", batt_temp);
      _thermal_charge_disabled = false;
    }
  }

  if (_charge_limit_enabled) {
    // A voltage-curve estimate changes under load and charging; only the
    // fuel gauge can release this inhibit. Keep the latch across bad reads.
    _charge_limit_soc_valid = fg_soc_ok;
    if (fg_soc_ok && fg_soc >= _target) {
      _charge_limit_latched = true;
    } else if (fg_soc_ok && fg_soc <= _target - CHARGE_BAND) {
      _charge_limit_latched = false;
    }
    s_latch_target = _target;
    s_charge_limit_latched = _charge_limit_latched;
    s_charge_limit_thermal_block = _thermal_charge_disabled;
  }
  if (_history) {
    const auto &t = status.telemetry;
    _sample = {};
    _sample.sample_s = RTOS::get_time_ms() / 1000;
    if (fg_soc_ok)
      _sample.soc = fg_soc;
    _sample.current_ma = status.fg_current_ma;
    _sample.die_c = t.die_temperature_c;
    _sample.pack_c = t.battery_temperature_c;
    if (status.fg_internal_temperature_c > BmsInvalid::FG_TEMP_C &&
        status.fg_internal_temperature_c < 200)
      _sample.gauge_c = std::lround(status.fg_internal_temperature_c);
    if (t.is_battery_voltage_valid() && t.battery_voltage < 32)
      _sample.battery_mv = std::lround(t.battery_voltage * 1000);
    if (t.is_charging_voltage_valid() && t.charging_voltage < 32)
      _sample.input_mv = std::lround(t.charging_voltage * 1000);
    if (t.pmid_voltage_mv <= INT16_MAX)
      _sample.pmid_mv = t.pmid_voltage_mv;
  }
  observe_usb(status.charger_status.power_source);
  if (_full &&
      (!fg_soc_ok || !telemetry_ok || !telemetry.is_battery_temperature_valid() ||
       status.charger_status.watchdog_expired || status.charger_status.safety_timer_expired ||
       !status.charger_status.is_charging_state_valid()))
    _full = false;
  const auto reason = fg_flags_ok ? discharge_condition(status) : Reason::GaugeFlags;
  _eligible = reason == Reason::None;
  if (_auto && !_blocked && !_full && !_eligible && !discharge_to_limit_pending() && _since &&
      _remaining_ms == 0 && !_refused) {
    note(Entry::Refused, reason, 2);
    _refused = true;
  }
  if (_auto && !_blocked && !_full && _eligible && !discharge_to_limit_pending() && _since &&
      _remaining_ms == 0) {
    _origin = 2;
    _blocked = true; // One attempt per connection, including a failed lease.
    _discharge_state = DischargeState::Starting;
    _discharge_started_ms = RTOS::get_time_ms();
  }
  update_discharge_to_limit(status, fg_flags_ok);
  reconcile_charging();

  return status;
}

PowerSnapshot PowerService::poll_bms_fg_learning(bool pm_invalid_hint) {
  // Normal poll first, then layer the learning-only fields on top so the extra
  // CONTROL_STATUS read stays off the normal field hot path.
  PowerSnapshot status = poll_bms(pm_invalid_hint);

  // Flags()-derived bits are free — read_flags() already ran in poll_bms().
  uint8_t lf = 0;
  if (status.fg_flags & FgFlags::FC) {
    lf |= FG_LEARN_FC;
  }
  if (status.fg_flags & FgFlags::CHG) {
    lf |= FG_LEARN_CHG;
  }
  if (status.fg_flags & FgFlags::DSG) {
    lf |= FG_LEARN_DSG;
  }
  if (status.fg_flags & FgFlags::ITPOR) {
    lf |= FG_LEARN_ITPOR;
  }
  if (status.fg_flags & FgFlags::OCVTAKEN) {
    lf |= FG_LEARN_OCV_TAKEN;
  }

  // CONTROL_STATUS (QMAX_UP / RES_UP) is the one extra read — learning only.
  if (_fg != nullptr && _fg->ready()) {
    uint16_t cs = 0;
    if (_fg->read_control_status(cs)) {
      if (cs & FgControlStatus::QMAX_UP) {
        lf |= FG_LEARN_QMAX_UP;
      }
      if (cs & FgControlStatus::RES_UP) {
        lf |= FG_LEARN_RES_UP;
      }
    }
  }
  status.fg_learning_flags = lf;

  status.external_input_present =
      bms_power_source_has_external_input(status.charger_status.power_source);
  // Derived mirror for the pure FSM: Discharge -> CycleDone trips on this.
  status.edv_cutoff_reached = (status.ship_mode_request == ShipModeRequest::OverDischarge);

  return status;
}

FgLearningVerifyReadout PowerService::read_fg_learning_verify() {
  FgLearningVerifyReadout out{};
  if (_fg == nullptr || !_fg->ready()) {
    return out;
  }

  bool ok = true;
  uint16_t flags = 0;
  ok = _fg->read_flags(flags) && ok;
  out.itpor = (flags & FgFlags::ITPOR) != 0;

  uint16_t cs = 0;
  ok = _fg->read_control_status(cs) && ok;
  out.qmax_up = (cs & FgControlStatus::QMAX_UP) != 0;

  // Qmax Cell 0 is fixed-point, not mAh: Qmax(mAh) = raw * DC / 2^14
  // (TRM 7.4.2.3.1). Scale here so the verify band check sees true mAh.
  uint16_t qmax_raw = 0;
  ok = _fg->read_qmax_cell0(qmax_raw) && ok;
  ok = _fg->read_design_capacity_mah(out.design_capacity_mah) && ok;
  out.qmax_mah =
      static_cast<uint16_t>((static_cast<uint32_t>(qmax_raw) * out.design_capacity_mah) / 16384u);
  ok = _fg->read_ra_table(out.ra, FG_RA_TABLE_SIZE) && ok;

  out.ok = ok;
  return out;
}

bool PowerService::set_charge_current_ma(uint16_t current_ma) {
  return _bms != nullptr && _bms->set_charge_current_ma(current_ma);
}

void PowerService::set_manual_charge_disabled(bool disabled) {
  _manual_charge_disabled = disabled;
  if (disabled) {
    (void)stop_discharge_to_limit(Reason::ManualInhibit);
  }
  reconcile_charging();
}

bool PowerService::set_chemistry_4v2() {
  return _fg != nullptr && _fg->ready() && _fg->select_chemistry_4v2();
}

bool PowerService::set_update_status_learning(bool enable) {
  return _fg != nullptr && _fg->ready() && _fg->set_update_status_learning(enable);
}

void PowerService::_log_poll_snapshot(const PowerSnapshot &snap) {
  AG_LOGI(TAG,
          "poll_bms: perc=%.1f%% src=%s vbat=%.1fV vbus=%.1fV critical=%d | "
          "charge=%s pwr=%s | "
          "treg=%d vsys=%d iindpm=%d vindpm=%d safety_tmr=%d wd=%d",
          snap.battery_percentage, bms_battery_percent_source_str(snap.battery_percent_source),
          snap.battery_voltage, snap.charging_voltage, snap.critical,
          bms_charging_state_str(snap.charger_status.charging_state),
          bms_power_source_str(snap.charger_status.power_source),
          snap.charger_status.thermal_regulation, snap.charger_status.vsys_regulation,
          snap.charger_status.input_current_regulation,
          snap.charger_status.input_voltage_regulation, snap.charger_status.safety_timer_expired,
          snap.charger_status.watchdog_expired);

  const auto &t = snap.telemetry;
  AG_LOGI(TAG,
          "poll_bms: ibus=%dmA ibat=%dmA vsys=%umV vpmid=%umV ts=%.1f%% "
          "tdie=%d°C bms_ntc=%d°C",
          t.input_current_ma, t.battery_current_ma, t.system_voltage_mv, t.pmid_voltage_mv,
          t.ts_percent, t.die_temperature_c, t.battery_temperature_c);

  // --- FG telemetry (V1 path) ---
  if (_fg != nullptr && _fg->ready()) {
    char flag_buf[64];
    fmt_fg_flags(snap.fg_flags, flag_buf, sizeof(flag_buf));

    AG_LOGI(TAG,
            "poll_bms: FG soc=%u%% v=%umV i=%dmA p=%dmW rem=%umAh fcc=%umAh "
            "t=%.1fC %s therm_chg_off=%d",
            snap.fg_soc_percent, snap.fg_voltage_mv, snap.fg_current_ma, snap.fg_power_mw,
            snap.fg_remaining_capacity_mah, snap.fg_full_charge_capacity_mah,
            snap.fg_internal_temperature_c, flag_buf, _thermal_charge_disabled);

    if (snap.fg_flags & FgFlags::ITPOR) {
      AG_LOGW(TAG, "poll_bms: FG ITPOR set — gauge reset detected, learned data may be lost");
    }
  }
}

bool PowerService::poll_charging_status(BmsChargingState &state) {
  if (_bms == nullptr || !_bms->get_charging_state(state)) {
    AG_LOGW(TAG, "poll_charging_status: get_charging_state() failed");
    return false;
  }
  return true;
}

bool PowerService::poll_status(BmsStatus &status) {
  GoDischargeHistory::Batch batch(_history);
  status = BmsStatus{};
  const bool ok = _bms != nullptr && _bms->read_status(status);
  observe_usb(ok ? status.power_source : BmsPowerSource::Unknown);
  if (discharge_to_limit_pending()) {
    auto reason = ok ? charger_fault(status) : Reason::ChargerRead;
    if (_discharge_state == DischargeState::Stopping)
      reason = _stop_reason;
    else if (reason == Reason::None && RTOS::get_time_ms() - _last_lease_ms >= LEASE_MS)
      reason = Reason::LeaseExpired;
    if (reason != Reason::None)
      (void)stop_discharge_to_limit(reason);
  }
  if (!ok) {
    AG_LOGW(TAG, "poll_status: read_status() failed");
  }
  return ok;
}

bool PowerService::request_system_power_reset() {
  if (!stop_discharge_to_limit(Reason::PowerReset)) {
    return false;
  }
  return _bms != nullptr && _bms->request_system_power_reset();
}

// ---------------------------------------------------------------------------
// PMID boost recovery
// ---------------------------------------------------------------------------

bool PowerService::rekick_pmid_if_collapsed(const BmsTelemetry &t, BmsPowerSource src) {
  if (_bms == nullptr) {
    return false;
  }

  const bool on_battery = (src == BmsPowerSource::None || src == BmsPowerSource::OtgMode);
  const bool pmid_valid = (t.pmid_voltage_mv != BmsInvalid::VOLTAGE_MV);
  if (!(on_battery && pmid_valid && t.pmid_voltage_mv < PMID_HEALTHY_MIN_MV)) {
    return false;
  }
  AG_LOGW(TAG, "PMID collapsed (vpmid=%u mV) -> re-kick boost", t.pmid_voltage_mv);
  _bms->set_pmid_enabled(false);
  RTOS::delay_ms(PMID_REKICK_OFF_MS);
  _bms->set_pmid_enabled(true);
  return true;
}

bool PowerService::ensure_pmid_healthy() {
  if (_bms == nullptr) {
    return false;
  }

  BmsStatus s{};
  BmsTelemetry t{};
  if (!_bms->read_status(s) || !_bms->read_telemetry(t)) {
    return false;
  }
  return rekick_pmid_if_collapsed(t, s.power_source);
}

void PowerService::recover_pm_sensor() {
  if (_config.pin_pm_power < 0 || _bms == nullptr) {
    return;
  }
  AG_LOGW(TAG, "PM sensor recovery: power-cycling via boost kill");
  set_pm_power(false);
  _bms->set_pmid_enabled(false);
  RTOS::delay_ms(PM_RECOVER_OFF_MS);
  _bms->set_pmid_enabled(true);
  RTOS::delay_ms(PM_RECOVER_SETTLE_MS);
  set_pm_power(true);
}

bool PowerService::reset_watchdog() {
  if (_bms == nullptr) {
    return false;
  }

  const bool ok = _bms->update_watchdog();
  if (!ok) {
    AG_LOGW(TAG, "reset_watchdog: update_watchdog() failed");
  }
  return ok;
}

bool PowerService::set_watchdog_timeout_ms(uint32_t timeout_ms) {
  return _bms != nullptr && _bms->set_watchdog_timeout_ms(timeout_ms);
}

void PowerService::reboot() {
  (void)stop_discharge_to_limit(Reason::Restart);
  constexpr uint32_t BUTTON_RELEASE_POLL_MS = 50;
  while (_config.pin_wake_button_power >= 0 &&
         _gpio.get_level(_config.pin_wake_button_power) == 0) {
    reset_ext_watchdog();
    RTOS::delay_ms(BUTTON_RELEASE_POLL_MS);
  }
  reset_ext_watchdog();
#ifndef TEST_HOST
  constexpr uint64_t REBOOT_DELAY_US = 1000;
  esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_ALL);
  esp_sleep_enable_timer_wakeup(REBOOT_DELAY_US);
  esp_deep_sleep_start();
#endif
}

void PowerService::shutdown() {
  (void)stop_discharge_to_limit(Reason::Shutdown);
#ifndef TEST_HOST
  AG_LOGI(TAG, "shutdown: entering BMS ship mode (QoN)");
  if (_bms == nullptr || !_bms->enter_ship_mode()) {
    AG_LOGE(TAG, "shutdown: enter_ship_mode failed — falling back to deep sleep");
  }
  // enter_ship_mode() cuts system power and should not return.
  // If it does (failed or unexpected return), fall back to deep sleep with
  // GPIO wake sources so the user can press a button to try powering on again.
  // No timer is configured — this is a shutdown, not a scheduled wake cycle.
  uint64_t wake_mask = 0;
  if (_config.pin_wake_button_power >= 0) {
    wake_mask |= 1ULL << _config.pin_wake_button_power;
  }
  if (_config.pin_wake_button_boot >= 0) {
    wake_mask |= 1ULL << _config.pin_wake_button_boot;
  }
  if (wake_mask != 0) {
    esp_sleep_enable_ext1_wakeup(wake_mask, ESP_EXT1_WAKEUP_ANY_LOW);
  }
  esp_deep_sleep_start();
#endif
}

bool PowerService::enter_light_sleep(uint32_t sleep_duration_ms, bool wake_on_button) {
  bool button_wake = false;
#ifndef TEST_HOST
  if (wake_on_button) {
    configure_wake_sources(sleep_duration_ms);
  } else {
    esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_ALL);
    esp_sleep_enable_timer_wakeup(static_cast<uint64_t>(sleep_duration_ms) * 1000ULL);
  }
  const esp_err_t err = esp_light_sleep_start();
  button_wake = err == ESP_OK && esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_EXT1;

  esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_TIMER);
  if (wake_on_button) {
    esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_EXT1);
    // EXT1 leaves wake pins in RTC mode; restore digital button reads.
    const int button_pins[] = {_config.pin_wake_button_power, _config.pin_wake_button_boot};
    for (int pin : button_pins) {
      if (pin >= 0) {
        rtc_gpio_hold_dis(static_cast<gpio_num_t>(pin));
        rtc_gpio_deinit(static_cast<gpio_num_t>(pin));
      }
    }
  }
  if (err != ESP_OK) {
    AG_LOGW(TAG, "light sleep failed (%s); delaying instead", esp_err_to_name(err));
    RTOS::delay_ms(sleep_duration_ms);
  }
#else
  RTOS::delay_ms(sleep_duration_ms);
#endif
  if (!wake_on_button) {
    return false;
  }
  const int button_pin = _config.pin_wake_button_power;
  return button_wake || (button_pin >= 0 && _gpio.get_level(button_pin) == 0);
}

// ---------------------------------------------------------------------------
// External watchdog
// ---------------------------------------------------------------------------

void PowerService::init_ext_watchdog() {
  if (_config.pin_ext_wdt < 0) {
    return;
  }
  if (!watchdog::init(_gpio, _config.pin_ext_wdt)) {
    AG_LOGE(TAG, "init_ext_watchdog: GPIO %d config failed", _config.pin_ext_wdt);
  }
}

void PowerService::reset_ext_watchdog() {
  if (_config.pin_ext_wdt < 0) {
    return;
  }
  watchdog::feed(_gpio, _config.pin_ext_wdt);
}

// ---------------------------------------------------------------------------
// RTC state persistence
// ---------------------------------------------------------------------------

void PowerService::save_state(const RtcAppState &state) {
  memcpy(&s_rtc_state, &state, sizeof(RtcAppState));
  s_rtc_state_valid = true;
}

RtcAppState PowerService::load_state() const {
  if (!s_rtc_state_valid) {
    return RtcAppState{};
  }
  RtcAppState out{};
  memcpy(&out, &s_rtc_state, sizeof(RtcAppState));
  return out;
}

// ---------------------------------------------------------------------------
// decide_sleep — pure logic (no platform dependencies)
// ---------------------------------------------------------------------------

PowerService::SleepDecision PowerService::decide_sleep(const GoSettings &settings,
                                                       LockState lock_state, TrackingState tracking,
                                                       uint32_t awake_ms,
                                                       bool wifi_fallback) const {
  // Tracking and Wi-Fi policy control sleep; gas sampling and GPS do not.
  if (_full || (_auto && _usb) || discharge_to_limit_pending() ||
      !GoRuntimePolicy{settings, tracking, wifi_fallback}.sleep_allowed()) {
    return {SleepType::None, 0};
  }

  if (lock_state == LockState::Unlocked) {
    return {SleepType::None, 0};
  }

  uint32_t interval_ms = static_cast<uint32_t>(settings.idle_interval_seconds) * 1000;

  // Subtract time already spent awake so total cycle matches the interval
  uint32_t sleep_ms = (awake_ms < interval_ms) ? (interval_ms - awake_ms) : 0;

  if (sleep_ms >= static_cast<uint32_t>(_config.deep_sleep_threshold_ms)) {
    return {SleepType::Deep, sleep_ms};
  }
  // Too little time remains: deep sleep overhead (~3–4 s reboot) exceeds the
  // sleep duration.  Stay awake and let the main loop run normally.
  return {SleepType::None, 0};
}

// ---------------------------------------------------------------------------
// PM sensor hold — pure logic (no platform dependencies)
// ---------------------------------------------------------------------------

bool PowerService::should_hold_pm_sensor(uint32_t sleep_duration_ms) const {
  return _config.pin_pm_power >= 0 && sleep_duration_ms < _config.sensor_hold_max_sleep_ms;
}

bool PowerService::should_sleep_pm_sensor(uint32_t measure_interval_ms) const {
  return _config.pin_pm_power >= 0 && measure_interval_ms >= _config.pm_sleep_threshold_ms;
}

void PowerService::set_pm_power(bool on) {
  // EN_PM isolates the SPS30 I2C bus; sensor sleep stops the fan.
  // PMID (EN_OTG) is armed once in BQ25629Bms::init() and never toggled
  // here; per-cycle boost cold-starts can trip 1S cell-protection OCP.
  if (_config.pin_pm_power < 0) {
    return;
  }
  const int level = on ? PM_POWER_ON_LEVEL : PM_POWER_OFF_LEVEL;
  bool success;
  if (_config.pm_gpio != nullptr) {
    success = _config.pm_gpio->set_level(_config.pin_pm_power, level);
  } else {
    success = _gpio.set_level(_config.pin_pm_power, level);
  }
  if (!success) {
    AG_LOGW(TAG, "set_pm_power: GPIO write failed");
    return;
  }
  AG_LOGI(TAG, "set_pm_power: %s", on ? "ON" : "OFF");
}

// ---------------------------------------------------------------------------
// Sleep entry — platform-specific, guarded by #ifndef TEST_HOST
// ---------------------------------------------------------------------------

uint64_t PowerService::charge_check_deadline_ms() { return s_charge_check_deadline_ms; }

void PowerService::clear_charge_check_deadline() { s_charge_check_deadline_ms = 0; }

void PowerService::enter_sleep(uint32_t sleep_duration_ms) {
  s_auto_blocked = _blocked;
  [[maybe_unused]] uint32_t timer_ms = sleep_duration_ms;
  if (_charge_limit_enabled && !(_charge_limit_latched && charge_limit_paused()) &&
      sleep_duration_ms > CHARGE_CHECK_INTERVAL_MS) {
    // EN_CHG persists through deep sleep and USB may be plugged in while
    // asleep. Bound the interval between charge polls separately from the
    // (potentially one-hour) sensor interval. Once capped with charging
    // disabled, the regular sensor wake is enough to check for a refill.
    timer_ms = CHARGE_CHECK_INTERVAL_MS;
    if (s_charge_check_deadline_ms == 0) {
      s_charge_check_deadline_ms = RTOS::get_retained_time_ms() + sleep_duration_ms;
    }
  } else {
    clear_charge_check_deadline();
  }
  // No more telemetry is needed until wake. Driver init / the next telemetry
  // read enables conversions again; charging and the power path stay active.
  if (_bms != nullptr && !_bms->set_adc_enabled(false)) {
    AG_LOGW(TAG, "charger ADC suspension failed");
  }
#ifndef TEST_HOST
  // Retain the PM bus-enable level during short sleeps. The caller's saved
  // SensorsWarm flag records whether PM is still measuring or already asleep.
  // Expander outputs retain their level without ESP32 GPIO holds.
  if (_config.pm_gpio == nullptr && should_hold_pm_sensor(sleep_duration_ms)) {
    auto pin = static_cast<gpio_num_t>(_config.pin_pm_power);
    gpio_hold_en(pin);
    AG_LOGI(TAG, "enter_sleep: holding PM bus GPIO %d", _config.pin_pm_power);
  }

  AG_LOGI(TAG, "enter_sleep: entering deep sleep for %" PRIu32 " ms", sleep_duration_ms);
  configure_wake_sources(timer_ms);
  esp_deep_sleep_start();
  // Does not return — CPU reboots on wake.
#endif
}

// ---------------------------------------------------------------------------
// Wake source configuration — platform-specific, guarded by #ifndef TEST_HOST
// ---------------------------------------------------------------------------

void PowerService::configure_wake_sources(uint32_t timer_ms) {
#ifndef TEST_HOST
  // Timer wake: convert milliseconds to microseconds for the ESP-IDF API.
  esp_sleep_enable_timer_wakeup(static_cast<uint64_t>(timer_ms) * 1000ULL);

  // GPIO wake: EXT1 supports both buttons in one mask for light and deep sleep.
  // The target (ESP32-C5) has no EXT0. Active-low buttons wake the CPU when
  // ANY selected GPIO is pulled low.
  uint64_t wake_mask = 0;
  if (_config.pin_wake_button_power >= 0) {
    wake_mask |= 1ULL << _config.pin_wake_button_power;
  }
  if (_config.pin_wake_button_boot >= 0) {
    wake_mask |= 1ULL << _config.pin_wake_button_boot;
  }
  if (wake_mask != 0) {
    esp_sleep_enable_ext1_wakeup(wake_mask, ESP_EXT1_WAKEUP_ANY_LOW);
  }
#endif
}

// ---------------------------------------------------------------------------
// Boot path — static helpers
// ---------------------------------------------------------------------------

// static
bool PowerService::is_power_on_reset() {
#ifndef TEST_HOST
  return esp_reset_reason() == ESP_RST_POWERON;
#else
  return false;
#endif
}

// static
WakeCause PowerService::get_wake_cause() {
#ifndef TEST_HOST
  const esp_sleep_wakeup_cause_t cause = esp_sleep_get_wakeup_cause();
  switch (cause) {
  case ESP_SLEEP_WAKEUP_TIMER:
    return WakeCause::Timer;
  case ESP_SLEEP_WAKEUP_EXT0:
  case ESP_SLEEP_WAKEUP_EXT1:
  case ESP_SLEEP_WAKEUP_GPIO:
    return WakeCause::Button;
  default:
    // ESP_SLEEP_WAKEUP_UNDEFINED = first power-on (not a wake from sleep).
    return WakeCause::PowerOn;
  }
#else
  return WakeCause::PowerOn;
#endif
}

// static
bool PowerService::is_fast_path_wake(WakeCause cause, const RtcAppState &state) {
  return cause == WakeCause::Timer && state.lock_state == LockState::Locked;
}

// static
void PowerService::release_sleep_gpio_holds(int pin_pm_power) {
#ifndef TEST_HOST
  if (pin_pm_power >= 0) {
    gpio_hold_dis(static_cast<gpio_num_t>(pin_pm_power));
  }
#else
  (void)pin_pm_power;
#endif
}

// ---------------------------------------------------------------------------
// Free function — early boot path
// ---------------------------------------------------------------------------

RtcAppState load_rtc_app_state() {
  if (!s_rtc_state_valid) {
    return RtcAppState{};
  }
  RtcAppState out{};
  memcpy(&out, &s_rtc_state, sizeof(RtcAppState));
  return out;
}

#ifdef TEST_HOST
void invalidate_rtc_app_state_for_test() {
  s_rtc_state_valid = false;
  s_latch_target = 60;
  s_auto_blocked = false;
  s_charge_limit_latched = false;
  s_charge_limit_thermal_block = false;
  s_charge_check_deadline_ms = 0;
}
#endif
