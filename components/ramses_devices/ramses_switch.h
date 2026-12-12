#pragma once

#include "esphome/core/defines.h"

#ifdef USE_SWITCH

#include "components/ramses_devices/ramses_entity.h"
#include "components/ramses_devices/relay_demand_scheduler.h"
#include "esphome/components/switch/switch.h"
#include "esphome/core/component.h"
#include <string>

#ifdef USE_BINARY_SENSOR
#include "esphome/components/binary_sensor/binary_sensor.h"
#endif
#ifdef USE_NUMBER
#include "esphome/components/number/number.h"
#include "esphome/core/preferences.h"
#endif

namespace esphome {
namespace ramses_devices {

class RamsesRelaySwitch;

#ifdef USE_NUMBER
// Optional percentage front-end for RamsesRelaySwitch. Both entities drive
// the same scheduler, so there is only ever one sender impersonating the
// controller.
class RamsesRelayDemandNumber : public number::Number {
public:
  void set_parent(RamsesRelaySwitch *parent) { this->parent_ = parent; }

protected:
  void control(float value) override;
  RamsesRelaySwitch *parent_{nullptr};
};
#endif

// On/off control of a BDR91-style relay (e.g. a boiler relay) by sending
// 0008 relay demand as the controller the relay is bound to. See
// RelayDemandScheduler for the transmit/keep-alive/yield behaviour.
class RamsesRelaySwitch : public switch_::Switch,
                          public Component,
                          public RamsesEntityBase {
public:
  void set_controller_address(const std::string &addr) {
    this->scheduler_.set_controller_address(
        ramses_esp::RamsesAddress::from_string(addr));
  }
  void set_relay_index(uint8_t idx) { this->scheduler_.set_relay_index(idx); }
  void set_on_demand(float percent) { this->on_demand_ = percent; }
  void set_keep_alive_interval(uint32_t ms) {
    this->scheduler_.set_keep_alive_ms(ms);
  }
  void set_burst_count(uint8_t n) { this->scheduler_.set_burst_count(n); }
  void set_burst_interval(uint32_t ms) {
    this->scheduler_.set_burst_interval_ms(ms);
  }
  void set_yield_to_controller(bool y) {
    this->scheduler_.set_yield_to_controller(y);
  }
  void set_controller_timeout(uint32_t ms) {
    this->scheduler_.set_controller_timeout_ms(ms);
  }
#ifdef USE_BINARY_SENSOR
  void set_controller_active_sensor(binary_sensor::BinarySensor *s) {
    this->controller_active_sensor_ = s;
  }
#endif
#ifdef USE_NUMBER
  void set_demand_number(RamsesRelayDemandNumber *n) { this->demand_number_ = n; }
#endif

  // Send an explicit demand (0-100 %). 0 turns the switch off; any other
  // value turns it on and becomes the level used by the next turn_on().
  void set_demand_percent(float percent);

  RelayDemandScheduler &scheduler() { return this->scheduler_; }

  void setup() override;
  void loop() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::DATA; }

protected:
  void write_state(bool state) override;

  // Every packet goes to the scheduler, which looks for the controller.
  bool matches(const ramses_esp::RamsesMessage &msg) const override {
    return true;
  }
  void handle_message(const ramses_esp::RamsesMessage &msg) override;
  void publish_controller_active_(bool active);
  void apply_demand_(float percent);


  RelayDemandScheduler scheduler_;
  float on_demand_{100.0f};
  // Level used by turn_on(): on_demand_, or the last non-zero value set via
  // the demand number (restored across reboots).
  float level_{100.0f};
  bool controller_active_published_{false};
  bool controller_active_known_{false};
#ifdef USE_BINARY_SENSOR
  binary_sensor::BinarySensor *controller_active_sensor_{nullptr};
#endif
#ifdef USE_NUMBER
  RamsesRelayDemandNumber *demand_number_{nullptr};
  ESPPreferenceObject level_pref_;
#endif
};

} // namespace ramses_devices
} // namespace esphome

#endif // USE_SWITCH
