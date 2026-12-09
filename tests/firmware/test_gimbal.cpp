#include "gimbal.h"
#include "bench_protocol.h"
#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>

using car::Gimbal;
const car::AxisConfig pan = {-30, 60, 1100, 1500, 2300, 100, 100};
const car::AxisConfig tilt = {-20, 40, 2100, 1500, 900, 50, 200};
bool near(double a, double b) { return std::abs(a - b) < 1e-7; }

void atomic_validation() {
  Gimbal g(pan, tilt, 0);
  assert(g.target(10, 10, 0));
  for (double bad : {41.0, std::numeric_limits<double>::infinity(),
                     std::numeric_limits<double>::quiet_NaN()}) {
    assert(!g.target(-10, bad, 20));
    assert(g.pan().target_deg == 10 && g.tilt().target_deg == 10);
  }
  assert(!g.target(-31, 0, 20));
  assert(g.pan().target_deg == 10);
}

void ramp_and_replacement() {
  Gimbal g(pan, tilt, 0);
  assert(g.target(10, 10, 0));
  assert(!g.tick(19));
  assert(g.tick(20));
  assert(near(g.pan().commanded_deg, 2));
  assert(near(g.tilt().commanded_deg, 1));
  assert(g.target(-1, 2, 20));
  assert(g.tick(40));
  assert(near(g.pan().commanded_deg, 0));
  assert(near(g.tilt().commanded_deg, 2));
  assert(g.tick(60));
  assert(near(g.pan().commanded_deg, -1));  // no overshoot
  assert(!g.panSettled(159) && g.panSettled(160));
  assert(!g.tiltSettled(239) && g.tiltSettled(240));
  assert(g.target(-1, 2, 300));             // duplicate must not reset settling
  assert(g.panSettled(300) && g.tiltSettled(300));
}

void pulse_mapping() {
  Gimbal g(pan, tilt, 0);
  assert(g.panPulse() == 1500 && g.tiltPulse() == 1500);
  assert(g.target(-30, 40, 0));
  for (uint32_t now = 20; now <= 800; now += 20) g.tick(now);
  assert(near(g.panPulse(), 1100) && near(g.tiltPulse(), 900));
  assert(g.target(60, -20, 800));
  for (uint32_t now = 820; now <= 2000; now += 20) g.tick(now);
  assert(near(g.panPulse(), 2300) && near(g.tiltPulse(), 2100));
}

void clock_gaps_and_wrap() {
  Gimbal g(pan, tilt, 0xfffffff0U);
  assert(g.target(30, 20, 0xfffffff0U));
  assert(g.tick(4));                       // 20 ms across millis() wrap
  assert(near(g.pan().commanded_deg, 2));
  assert(g.tick(100004));                  // stalled task never catches up in one jump
  assert(near(g.pan().commanded_deg, 4));
  Gimbal h(pan, tilt, 0xfffffff0U);
  assert(!h.panSettled(40));
  assert(h.panSettled(84));                // settling also handles wrap
}

void invalid_configuration() {
  for (int field = 0; field < 7; ++field) {
    auto bad = pan;
    switch (field) {
      case 0: bad.min_deg = 0; break;
      case 1: bad.max_deg = -1; break;
      case 2: bad.min_us = 499; break;
      case 3: bad.center_us = bad.min_us; break;
      case 4: bad.max_us = std::numeric_limits<double>::quiet_NaN(); break;
      case 5: bad.speed_deg_s = 0; break;
      case 6: bad.settle_ms = 0x80000000U; break;
    }
    Gimbal g(bad, tilt, 0);
    assert(!g.valid() && !g.target(0, 0, 0) && !g.tick(20));
    assert(!g.panSettled(10000) && g.panPulse() == 0 && g.tiltPulse() == 0);
  }
}

void command_validation() {
  using car::CommandKind;
  assert(car::parseCommand(" status \t").kind == CommandKind::status);
  assert(car::parseCommand("center").kind == CommandKind::center);
  const auto cmd = car::parseCommand("gimbal -2.5\t3e0");
  assert(cmd.kind == CommandKind::gimbal && cmd.pan == -2.5 && cmd.tilt == 3);
  for (auto line : {"", "status extra", "gimbal", "gimbal 1", "gimbal 1 2 extra",
                    "gimbal 1,2", "gimbal1 2", "gimbal 1-2", "gimbal nan 0",
                    "gimbal 0 inf", "gimbal 1e999 0", "gimbal 0 1e-999"}) {
    assert(car::parseCommand(line).kind == CommandKind::invalid);
  }
  car::LineReader reader;
  for (int i = 0; i < 120; ++i) assert(reader.feed('x') == car::LineReader::Event::none);
  for (char c : {'c', 'e', 'n', 't', 'e', 'r'}) reader.feed(c);
  assert(reader.feed('\n') == car::LineReader::Event::rejected);
  for (char c : {'c', 'e', 'n', 't', 'e', 'r'}) reader.feed(c);
  assert(reader.feed('\r') == car::LineReader::Event::ready);
  assert(car::parseCommand(reader.line()).kind == CommandKind::center);
  assert(reader.feed('\n') == car::LineReader::Event::none);
  reader.feed('c'); reader.feed('\0'); reader.feed('a');
  assert(reader.feed('\n') == car::LineReader::Event::rejected);
}

int main() {
  atomic_validation();
  ramp_and_replacement();
  pulse_mapping();
  clock_gaps_and_wrap();
  invalid_configuration();
  command_validation();
  std::cout << "6 gimbal test groups passed\n";
}
