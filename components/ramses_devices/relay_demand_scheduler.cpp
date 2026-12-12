#include "relay_demand_scheduler.h"
#include "components/ramses_esp/ramses_decoder.h"

namespace esphome {
namespace ramses_devices {

// Wrap-safe "has `deadline` been reached" for millis()-style counters.
static inline bool time_reached(uint32_t now_ms, uint32_t deadline_ms) {
  return static_cast<int32_t>(now_ms - deadline_ms) >= 0;
}

void RelayDemandScheduler::start_burst_(uint32_t now_ms) {
  this->cycle_start_ms_ = now_ms;
  this->next_tx_ms_ = now_ms;
  this->burst_remaining_ = this->burst_count_;
}

void RelayDemandScheduler::set_demand(float demand_percent, uint32_t now_ms) {
  if (demand_percent < 0.0f)
    demand_percent = 0.0f;
  if (demand_percent > 100.0f)
    demand_percent = 100.0f;
  this->demand_ = demand_percent;
  this->start_burst_(now_ms);
}

bool RelayDemandScheduler::observe(const ramses_esp::RamsesMessage &msg,
                                   uint32_t now_ms) {
  if (!this->controller_address_.is_valid)
    return false;

  bool from_controller = false;
  if (msg.fields & RAMSES_F_ADDR0) {
    from_controller =
        ramses_esp::RamsesAddress::from_bytes(msg.addr[0]) ==
        this->controller_address_;
  }
  // Thermostats such as the DTS92 broadcast as "--:------ --:------ <src>",
  // i.e. with only addr2 populated.
  if (!from_controller && (msg.fields & RAMSES_F_ADDR2) &&
      !(msg.fields & RAMSES_F_ADDR1)) {
    from_controller =
        ramses_esp::RamsesAddress::from_bytes(msg.addr[2]) ==
        this->controller_address_;
  }

  if (from_controller) {
    this->controller_seen_ = true;
    this->controller_last_seen_ms_ = now_ms;
  }
  return from_controller;
}

bool RelayDemandScheduler::is_controller_active(uint32_t now_ms) const {
  if (!this->controller_seen_)
    return false;
  return !time_reached(now_ms, this->controller_last_seen_ms_ +
                                   this->controller_timeout_ms_);
}

std::optional<ramses_esp::RamsesMessage>
RelayDemandScheduler::tick(uint32_t now_ms) {
  bool active = this->is_controller_active(now_ms);
  bool controller_went_quiet = this->was_controller_active_ && !active;
  this->was_controller_active_ = active;

  if (!this->demand_.has_value())
    return std::nullopt;

  if (controller_went_quiet && this->yield_to_controller_) {
    // Take over straight away rather than waiting for the next keep-alive.
    this->start_burst_(now_ms);
  } else if (this->burst_remaining_ == 0 &&
             time_reached(now_ms,
                          this->cycle_start_ms_ + this->keep_alive_ms_)) {
    this->start_burst_(now_ms);
  }

  if (this->burst_remaining_ == 0 || !time_reached(now_ms, this->next_tx_ms_))
    return std::nullopt;

  this->burst_remaining_--;
  this->next_tx_ms_ = now_ms + this->burst_interval_ms_;

  if (this->yield_to_controller_ && active) {
    this->suppressed_count_++;
    return std::nullopt;
  }

  return ramses_esp::RelayDemandPayload::encode_info(
      this->controller_address_, this->relay_index_, *this->demand_);
}

} // namespace ramses_devices
} // namespace esphome
