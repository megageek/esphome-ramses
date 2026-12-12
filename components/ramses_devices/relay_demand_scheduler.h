#pragma once

#include "components/ramses_esp/ramses_message.h"
#include <cstdint>
#include <optional>

namespace esphome {
namespace ramses_devices {

// Drives a BDR91-style relay by impersonating the controller/thermostat it is
// bound to, using 0008 relay demand broadcasts.
//
// The relay stays bound to its OEM controller; the gateway sends packets with
// the controller's address as source. Each demand change (and every
// keep-alive interval after that) sends a burst of `burst_count` packets,
// `burst_interval_ms` apart, so a lost packet doesn't leave the relay stale.
//
// With yield_to_controller enabled, nothing is sent while the real controller
// has been heard within `controller_timeout_ms`; the OEM controller always
// wins. When it falls silent, a burst is sent straight away.
//
// Kept free of ESPHome dependencies so the timing logic is unit-testable.
class RelayDemandScheduler {
public:
  void set_controller_address(const ramses_esp::RamsesAddress &addr) {
    this->controller_address_ = addr;
  }
  const ramses_esp::RamsesAddress &get_controller_address() const {
    return this->controller_address_;
  }
  void set_relay_index(uint8_t idx) { this->relay_index_ = idx; }
  uint8_t get_relay_index() const { return this->relay_index_; }
  void set_keep_alive_ms(uint32_t ms) { this->keep_alive_ms_ = ms; }
  uint32_t get_keep_alive_ms() const { return this->keep_alive_ms_; }
  void set_burst_count(uint8_t n) { this->burst_count_ = n == 0 ? 1 : n; }
  uint8_t get_burst_count() const { return this->burst_count_; }
  void set_burst_interval_ms(uint32_t ms) { this->burst_interval_ms_ = ms; }
  uint32_t get_burst_interval_ms() const { return this->burst_interval_ms_; }
  void set_yield_to_controller(bool y) { this->yield_to_controller_ = y; }
  bool get_yield_to_controller() const { return this->yield_to_controller_; }
  void set_controller_timeout_ms(uint32_t ms) {
    this->controller_timeout_ms_ = ms;
  }
  uint32_t get_controller_timeout_ms() const {
    return this->controller_timeout_ms_;
  }

  // Sets the demand to transmit (0-100%) and starts a burst at once.
  void set_demand(float demand_percent, uint32_t now_ms);
  std::optional<float> get_demand() const { return this->demand_; }

  // Stops transmitting altogether (the relay falls back to its controller or
  // its own failsafe).
  void clear_demand() {
    this->demand_.reset();
    this->burst_remaining_ = 0;
  }

  // Feed every received packet. Returns true if it came from the controller.
  bool observe(const ramses_esp::RamsesMessage &msg, uint32_t now_ms);

  // True while the real controller has been heard within the timeout.
  bool is_controller_active(uint32_t now_ms) const;

  // Call regularly. Returns a packet when one is due and allowed.
  std::optional<ramses_esp::RamsesMessage> tick(uint32_t now_ms);

  // Number of packets suppressed because the controller was active.
  uint32_t get_suppressed_count() const { return this->suppressed_count_; }

protected:
  void start_burst_(uint32_t now_ms);

  ramses_esp::RamsesAddress controller_address_;
  uint8_t relay_index_{0};
  // Defaults match a real DTS92-style thermostat (12:253404, RF capture):
  // 3 copies ~1 s apart, on change and every 10 min.
  uint32_t keep_alive_ms_{10 * 60 * 1000};
  uint8_t burst_count_{3};
  uint32_t burst_interval_ms_{1000};
  bool yield_to_controller_{true};
  // Two missed 10-min keep-alives plus margin.
  uint32_t controller_timeout_ms_{25 * 60 * 1000};

  std::optional<float> demand_;
  uint32_t cycle_start_ms_{0};
  uint32_t next_tx_ms_{0};
  uint8_t burst_remaining_{0};

  bool controller_seen_{false};
  uint32_t controller_last_seen_ms_{0};
  bool was_controller_active_{false};
  uint32_t suppressed_count_{0};
};

} // namespace ramses_devices
} // namespace esphome
