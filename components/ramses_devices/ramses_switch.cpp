#include "ramses_switch.h"

#ifdef USE_SWITCH

#include "esphome/core/hal.h"
#include "esphome/core/log.h"

#include <algorithm>
#include <cmath>

#ifdef USE_ESP_IDF
#include "components/ramses_esp/ramses_esp.h"
#endif

namespace esphome {
namespace ramses_devices {

static const char *const TAG = "ramses_devices.switch";

void RamsesRelaySwitch::setup() {
  this->setup_base();
  this->level_ = this->on_demand_;
#ifdef USE_NUMBER
  if (this->demand_number_ != nullptr) {
    this->level_pref_ = this->demand_number_->make_entity_preference<float>();
    float saved;
    if (this->level_pref_.load(&saved) && saved > 0.0f && saved <= 100.0f)
      this->level_ = saved;
  }
#endif

  auto initial = this->get_initial_state_with_restore_mode();
  if (initial.has_value()) {
    if (*initial)
      this->turn_on();
    else
      this->turn_off();
  }
#ifdef USE_NUMBER
  // No restored state: nothing is sent until commanded, but give the number
  // a value so it doesn't show as unknown.
  if (!initial.has_value() && this->demand_number_ != nullptr)
    this->demand_number_->publish_state(0.0f);
#endif
  this->publish_controller_active_(false);
}

void RamsesRelaySwitch::write_state(bool state) {
  this->apply_demand_(state ? this->level_ : 0.0f);
}

void RamsesRelaySwitch::set_demand_percent(float percent) {
  if (std::isnan(percent))
    return;
  percent = std::max(0.0f, std::min(100.0f, percent));
  if (percent > 0.0f && percent != this->level_) {
    this->level_ = percent;
#ifdef USE_NUMBER
    if (this->demand_number_ != nullptr)
      this->level_pref_.save(&this->level_);
#endif
  }
  this->apply_demand_(percent);
}

void RamsesRelaySwitch::apply_demand_(float percent) {
  ESP_LOGD(TAG, "'%s': relay demand -> %.1f%%",
           LOG_STR_ARG(this->get_log_name()), percent);
  this->scheduler_.set_demand(percent, millis());
  this->publish_state(percent > 0.0f);
#ifdef USE_NUMBER
  if (this->demand_number_ != nullptr)
    this->demand_number_->publish_state(percent);
#endif
}

#ifdef USE_NUMBER
void RamsesRelayDemandNumber::control(float value) {
  if (this->parent_ != nullptr)
    this->parent_->set_demand_percent(value);
}
#endif

void RamsesRelaySwitch::handle_message(const ramses_esp::RamsesMessage &msg) {
  if (this->scheduler_.observe(msg, millis()))
    this->publish_controller_active_(true);
}

void RamsesRelaySwitch::loop() {
  uint32_t now = millis();
  uint32_t suppressed_before = this->scheduler_.get_suppressed_count();
  auto msg = this->scheduler_.tick(now);
  this->publish_controller_active_(this->scheduler_.is_controller_active(now));

  if (this->scheduler_.get_suppressed_count() != suppressed_before) {
    ESP_LOGV(TAG, "'%s': controller active, transmit suppressed",
             LOG_STR_ARG(this->get_log_name()));
  }
  if (!msg.has_value())
    return;

#ifdef USE_ESP_IDF
  if (this->parent_ != nullptr) {
    if (!this->parent_->send_message(*msg)) {
      ESP_LOGW(TAG, "'%s': TX queue full, relay demand dropped",
               LOG_STR_ARG(this->get_log_name()));
    }
  }
#endif
}

void RamsesRelaySwitch::publish_controller_active_(bool active) {
  if (this->controller_active_known_ &&
      this->controller_active_published_ == active)
    return;
  if (this->controller_active_known_) {
    ESP_LOGI(TAG, "'%s': controller %s", LOG_STR_ARG(this->get_log_name()),
             active ? "active - yielding" : "silent - gateway in control");
  }
  this->controller_active_known_ = true;
  this->controller_active_published_ = active;
#ifdef USE_BINARY_SENSOR
  if (this->controller_active_sensor_ != nullptr)
    this->controller_active_sensor_->publish_state(active);
#endif
}

void RamsesRelaySwitch::dump_config() {
  LOG_SWITCH("", "RAMSES Relay Switch", this);
  const auto &ctl = this->scheduler_.get_controller_address();
  ESP_LOGCONFIG(TAG, "  Controller (sent as): %s",
                ctl.is_valid ? ctl.to_string().c_str() : "INVALID");
  if (this->device_address_.is_valid)
    ESP_LOGCONFIG(TAG, "  Relay: %s",
                  this->device_address_.to_string().c_str());
  ESP_LOGCONFIG(TAG, "  Relay index: %u", this->scheduler_.get_relay_index());
  ESP_LOGCONFIG(TAG, "  On demand: %.1f%% (current level %.1f%%)",
                this->on_demand_, this->level_);
#ifdef USE_NUMBER
  if (this->demand_number_ != nullptr)
    LOG_NUMBER("  ", "Demand", this->demand_number_);
#endif
  ESP_LOGCONFIG(TAG, "  Keep-alive: %ums, burst %u x %ums",
                (unsigned)this->scheduler_.get_keep_alive_ms(),
                this->scheduler_.get_burst_count(),
                (unsigned)this->scheduler_.get_burst_interval_ms());
  ESP_LOGCONFIG(TAG, "  Yield to controller: %s (timeout %ums)",
                YESNO(this->scheduler_.get_yield_to_controller()),
                (unsigned)this->scheduler_.get_controller_timeout_ms());
}

} // namespace ramses_devices
} // namespace esphome

#endif // USE_SWITCH
