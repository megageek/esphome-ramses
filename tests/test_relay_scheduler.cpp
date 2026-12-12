#include "components/ramses_devices/relay_demand_scheduler.h"
#include "components/ramses_esp/ramses_decoder.h"
#include <cassert>
#include <iostream>
#include <string>
#include <vector>

using namespace esphome::ramses_esp;
using namespace esphome::ramses_devices;

static int tests_run = 0;
static int tests_passed = 0;

#define TEST_ASSERT(cond, msg)                                                 \
  do {                                                                         \
    tests_run++;                                                               \
    if (cond) {                                                                \
      tests_passed++;                                                          \
      std::cout << "  [PASS] " << msg << "\n";                                 \
    } else {                                                                   \
      std::cerr << "  [FAIL] " << msg << " (Line " << __LINE__ << ")\n";       \
      assert(false);                                                           \
    }                                                                          \
  } while (0)

static const uint32_t SEC = 1000;
static const uint32_t MIN = 60 * SEC;

static RamsesMessage parse(const std::string &line) {
  RamsesMessage msg;
  msg.from_hgi80(line);
  return msg;
}

static RelayDemandScheduler make_scheduler() {
  RelayDemandScheduler s;
  s.set_controller_address(RamsesAddress::from_string("12:253404"));
  s.set_relay_index(0);
  s.set_keep_alive_ms(5 * MIN);
  s.set_burst_count(5);
  s.set_burst_interval_ms(5 * SEC);
  s.set_yield_to_controller(true);
  s.set_controller_timeout_ms(20 * MIN);
  return s;
}

// Runs the scheduler in 100ms steps over [from, to) and returns the times at
// which packets were emitted along with their HGI80 lines.
struct Emitted {
  uint32_t t;
  std::string line;
};
static std::vector<Emitted> run(RelayDemandScheduler &s, uint32_t from,
                                uint32_t to) {
  std::vector<Emitted> out;
  for (uint32_t t = from; t < to; t += 100) {
    auto m = s.tick(t);
    if (m.has_value())
      out.push_back({t, m->to_hgi80()});
  }
  return out;
}

void test_idle_until_commanded() {
  std::cout << "\n--- Scheduler: silent until a demand is set ---\n";
  auto s = make_scheduler();
  auto out = run(s, 0, 10 * MIN);
  TEST_ASSERT(out.empty(), "no packets without a demand");
}

void test_burst_and_keep_alive() {
  std::cout << "\n--- Scheduler: burst then keep-alive ---\n";
  auto s = make_scheduler();
  s.set_demand(100.0f, 1000);
  auto out = run(s, 1000, 1000 + 11 * MIN);

  // Bursts at 0, 5, 10 min (relative), 5 packets each.
  TEST_ASSERT(out.size() == 15, "three bursts of five in 11 minutes");
  TEST_ASSERT(out[0].t == 1000, "first packet sent immediately");
  TEST_ASSERT(out[1].t == 6000 && out[4].t == 21000,
              "burst packets 5s apart");
  TEST_ASSERT(out[5].t == 1000 + 5 * MIN, "keep-alive burst after 5 min");
  TEST_ASSERT(out[0].line ==
                  "---  I --- 12:253404 --:------ 12:253404 0008 002 00C8",
              "packet impersonates the thermostat with 100% demand");
}

void test_demand_change_restarts_burst() {
  std::cout << "\n--- Scheduler: demand change restarts burst ---\n";
  auto s = make_scheduler();
  s.set_demand(100.0f, 0);
  run(s, 0, 2 * MIN);
  s.set_demand(0.0f, 2 * MIN);
  auto out = run(s, 2 * MIN, 2 * MIN + 30 * SEC);
  TEST_ASSERT(out.size() == 5, "full burst after a change");
  TEST_ASSERT(out[0].t == 2 * MIN, "off sent immediately");
  TEST_ASSERT(out[0].line ==
                  "---  I --- 12:253404 --:------ 12:253404 0008 002 0000",
              "off encodes 0000");
}

void test_yields_to_controller() {
  std::cout << "\n--- Scheduler: yields while thermostat is active ---\n";
  auto s = make_scheduler();

  // The real DTS92 broadcasts with only addr2 populated.
  TEST_ASSERT(s.observe(parse("095  I --- --:------ --:------ 12:253404 0008 "
                              "002 0064"),
                        0),
              "addr2-only thermostat broadcast is recognised");
  TEST_ASSERT(s.is_controller_active(0), "controller active after packet");

  s.set_demand(100.0f, 1000);
  auto out = run(s, 1000, 19 * MIN);
  TEST_ASSERT(out.empty(), "nothing sent while thermostat heard < 20 min");
  TEST_ASSERT(s.get_suppressed_count() > 0, "suppressed packets counted");

  // Thermostat falls silent at t=0; timeout at 20 min -> immediate burst.
  out = run(s, 19 * MIN, 21 * MIN);
  TEST_ASSERT(!s.is_controller_active(20 * MIN), "controller times out");
  TEST_ASSERT(!out.empty() && out[0].t == 20 * MIN,
              "gateway takes over the moment the thermostat times out");
  TEST_ASSERT(out.size() == 5, "full takeover burst");
}

void test_controller_returning_suppresses() {
  std::cout << "\n--- Scheduler: thermostat returning mid-burst ---\n";
  auto s = make_scheduler();
  s.set_demand(100.0f, 0);
  auto out = run(s, 0, 7 * SEC); // two packets sent (t=0, t=5s)
  TEST_ASSERT(out.size() == 2, "two packets before thermostat returns");
  s.observe(parse("090  I --- --:------ --:------ 12:253404 2309 003 0107D0"),
            7 * SEC);
  out = run(s, 7 * SEC, 15 * MIN);
  TEST_ASSERT(out.empty(), "rest of burst and keep-alives suppressed");
}

void test_override_mode() {
  std::cout << "\n--- Scheduler: yield disabled always sends ---\n";
  auto s = make_scheduler();
  s.set_yield_to_controller(false);
  s.observe(parse("095  I --- --:------ --:------ 12:253404 0008 002 0064"),
            0);
  s.set_demand(100.0f, 0);
  auto out = run(s, 0, 30 * SEC);
  TEST_ASSERT(out.size() == 5, "sends despite active thermostat");
}

void test_unrelated_traffic_ignored() {
  std::cout << "\n--- Scheduler: other devices don't count ---\n";
  auto s = make_scheduler();
  TEST_ASSERT(!s.observe(parse("100  I --- 13:193551 --:------ 13:193551 3EF0 "
                               "003 0000FF"),
                         0),
              "BDR91 status is not the controller");
  TEST_ASSERT(!s.observe(parse("076 RQ --- 31:169072 13:014895 --:------ 3EF1 "
                               "001 00"),
                         0),
              "neighbouring system ignored");
  TEST_ASSERT(!s.observe(parse("076 RQ --- 18:000730 12:253404 --:------ 1F09 "
                               "001 00"),
                         0),
              "packet addressed TO the controller does not count");
  TEST_ASSERT(s.observe(parse("045  I --- 12:253404 --:------ 12:253404 1060 "
                              "003 00FF01"),
                        0),
              "addr0 = controller counts");
}

void test_clear_demand_and_wrap() {
  std::cout << "\n--- Scheduler: clear demand and millis() wrap ---\n";
  auto s = make_scheduler();
  s.set_demand(100.0f, 0);
  s.clear_demand();
  TEST_ASSERT(run(s, 0, 10 * MIN).empty(), "cleared demand sends nothing");

  auto w = make_scheduler();
  uint32_t near_wrap = 0xFFFFFFFFu - 2 * SEC;
  w.set_demand(100.0f, near_wrap);
  int sent = 0;
  for (uint32_t i = 0; i < 300; i++) { // 30 s across the wrap
    if (w.tick(near_wrap + i * 100).has_value())
      sent++;
  }
  TEST_ASSERT(sent == 5, "burst completes across millis() wrap");
}

void test_defaults_match_thermostat() {
  std::cout << "\n--- Scheduler: defaults match the real thermostat ---\n";
  RelayDemandScheduler s;
  s.set_controller_address(RamsesAddress::from_string("12:253404"));
  s.set_demand(100.0f, 0);
  auto out = run(s, 0, 21 * MIN);
  TEST_ASSERT(out.size() == 9, "three bursts of three in 21 minutes");
  TEST_ASSERT(out[1].t == 1 * SEC && out[2].t == 2 * SEC,
              "default burst copies 1s apart");
  TEST_ASSERT(out[3].t == 10 * MIN, "default keep-alive is 10 min");
  TEST_ASSERT(s.get_controller_timeout_ms() == 25 * MIN,
              "default controller timeout is 25 min");
}

int main() {
  std::cout << "========================================\n";
  std::cout << "Running Relay Demand Scheduler Tests\n";
  std::cout << "========================================\n";

  test_idle_until_commanded();
  test_burst_and_keep_alive();
  test_demand_change_restarts_burst();
  test_yields_to_controller();
  test_controller_returning_suppresses();
  test_override_mode();
  test_unrelated_traffic_ignored();
  test_clear_demand_and_wrap();
  test_defaults_match_thermostat();

  std::cout << "\n========================================\n";
  std::cout << "Results: " << tests_passed << "/" << tests_run
            << " tests passed.\n";
  std::cout << "========================================\n";
  return (tests_passed == tests_run) ? 0 : 1;
}
