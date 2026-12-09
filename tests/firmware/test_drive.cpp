#include "drive.h"
#include "control_protocol.h"
#include "link_policy.h"
#include <cassert>
#include <cmath>
#include <cstring>
#include <iostream>
#include <limits>
using car::Drive;
using car::DriveResult;
const car::DriveConfig config = {0.5, 10, false, true};
bool near(double a, double b) { return std::abs(a - b) < 1e-8; }
void mixing_and_limit() {
  for (int linear = -10; linear <= 10; ++linear) for (int turn = -10; turn <= 10; ++turn) {
    Drive d(config, 0);
    assert(d.arm(1, 1, 0) == DriveResult::ok);
    assert(d.command(1, 1, 1, linear / 10.0, turn / 10.0, 0) == DriveResult::ok);
    for (uint32_t t = 10; t <= 100; t += 10) d.tick(t);
    assert(std::abs(d.left()) <= 0.5 && std::abs(d.right()) <= 0.5);
    const double l = (linear - turn) / 10.0, r = (linear + turn) / 10.0;
    const double scale = std::max(1.0, std::max(std::abs(l), std::abs(r)));
    assert(near(d.left(), l / scale * 0.5));
    assert(near(d.right(), r / scale * 0.5));
    assert(near(d.rightPhysical(), -d.right()));
  }
}
void deadlines_and_invalid_renewals() {
  Drive d(config, 0);
  assert(!d.armed());
  assert(d.command(1, 1, 1, 1, 0, 0) == DriveResult::wrong_session);
  assert(d.arm(1, 1, 0) == DriveResult::ok);
  assert(d.arm(2, 1, 1) == DriveResult::already_armed);
  assert(d.command(1, 1, 1, 1, 0, 0) == DriveResult::ok);
  assert(d.command(2, 1, 2, 1, 0, 290) == DriveResult::wrong_session);
  assert(d.command(1, 0, 2, 1, 0, 290) == DriveResult::wrong_source);
  assert(d.command(1, 1, 1, 1, 0, 290) == DriveResult::bad_sequence);
  assert(d.command(1, 1, 2, 2, 0, 290) == DriveResult::invalid);
  assert(d.command(1, 1, 2, std::numeric_limits<double>::quiet_NaN(), 0, 290) == DriveResult::invalid);
  d.tick(299); assert(d.armed());
  // A delayed packet at the exact deadline must NOT resurrect the session.
  assert(d.command(1, 1, 2, 1, 0, 300) == DriveResult::expired);
  assert(!d.armed() && d.left() == 0 && d.right() == 0 && !std::strcmp(d.stopReason(), "timeout"));
  assert(d.command(1, 1, 3, 1, 0, 301) == DriveResult::wrong_session);
  assert(d.arm(2, 1, 302) == DriveResult::ok);
  assert(d.left() == 0 && d.right() == 0);
  assert(d.command(2, 1, 1, 1, 0, 601) == DriveResult::ok);
  assert(!d.expire(900) && d.expire(901));
}
void stop_reversal_and_stall() {
  Drive d(config, 0);
  d.arm(1, 1, 0); d.command(1, 1, 1, 1, 0, 0);
  for (uint32_t t = 10; t <= 50; t += 10) d.tick(t);
  assert(near(d.left(), 0.5));
  d.command(1, 1, 2, -1, 0, 50);
  bool passed_zero = false, reversed = false;
  for (uint32_t t = 60; t <= 140; t += 10) {
    d.tick(t);
    if (d.left() == 0) passed_zero = true;
    if (d.left() < 0) { assert(passed_zero); reversed = true; break; }
  }
  assert(reversed);
  d.stop(); assert(!d.armed() && d.left() == 0 && d.rightTarget() == 0);
  d.stop(); d.tick(150); assert(d.left() == 0);
  assert(d.arm(1, 1, 150) == DriveResult::disabled);  // No reuse of previous token.
  assert(d.arm(2, 1, 150) == DriveResult::ok);
  d.command(2, 1, 1, 1, 0, 150); d.tick(350);
  assert(near(d.left(), 0.1));  // No catch-up jump after task stall.
  d.tick(450); assert(!d.armed() && d.left() == 0);
}
void wrap_and_config() {
  Drive d(config, 0xfffffff0U);
  d.arm(1, 0, 0xfffffff0U);
  d.command(1, 0, UINT32_MAX, 1, 0, 0xfffffff0U);
  assert(d.command(1, 0, 0, 1, 0, 0xfffffff1U) == DriveResult::bad_sequence);
  d.tick(4); assert(d.left() > 0 && d.armed());
  d.tick(284); assert(!d.armed());
  for (auto bad : {car::DriveConfig{0.51, 1, false, false}, car::DriveConfig{0, 1, false, false},
                   car::DriveConfig{0.5, 0, false, false}, car::DriveConfig{0.5, 11, false, false}}) {
    Drive broken(bad, 0); assert(!broken.valid() && broken.arm(1, 0, 0) == DriveResult::disabled);
  }
}
void wire_protocol() {
  assert(car::crc32("123456789", 9) == 0xcbf43926U);
  char frame[256];
  assert(car::encodeFrame(frame, sizeof(frame), 123, "drive 0000000000000001 42 -1 0.5"));
  frame[std::strlen(frame) - 1] = '\0';
  uint32_t id = 0; const char *payload = nullptr;
  assert(car::decodeFrame(frame, id, payload) && id == 123);
  const auto command = car::parseCommand(payload);
  assert(command.kind == car::CommandKind::drive && command.session == 1 && command.sequence == 42);
  assert(command.linear == -1 && command.turn == 0.5);
  assert(car::encodeFrame(frame, sizeof(frame), 123, "stop"));
  frame[std::strlen(frame) - 1] = '\0'; frame[12] = 'x';
  assert(!car::decodeFrame(frame, id, payload));
  assert(!car::encodeFrame(frame, 12, 1, "status"));
  for (const char *bad : {"drive 1 1 0 0", "drive 0000000000000001 -1 0 0",
                          "drive 0000000000000001 4294967296 0 0", "drive 0000000000000001 1 0 nan",
                          "drive 0000000000000001 1 1-1", "arm extra", "stop extra"})
    assert(car::parseCommand(bad).kind == car::CommandKind::invalid);
}
void link_failover() {
  assert(car::parseCommand("heartbeat").kind == car::CommandKind::heartbeat);
  assert(car::parseCommand("heartbeat 1").kind == car::CommandKind::invalid);
  using Transition = car::LinkPolicy::Transition;
  car::LinkPolicy link(0xfffffff0U);
  assert(link.tick(983, false) == Transition::none);
  assert(link.tick(984, true) == Transition::start_reserve);
  assert(link.reserve());
  link.heartbeat(1000);
  assert(link.tick(1599, false) == Transition::none);
  link.heartbeat(1600);
  assert(link.tick(1600, true) == Transition::none);
  assert(link.tick(1600, false) == Transition::use_primary);
  assert(!link.reserve());
  assert(link.tick(2600, false) == Transition::start_reserve);
  link.heartbeat(2700);
  link.heartbeat(3800);
  assert(link.tick(3800, false) == Transition::none);
}
int main() {
  mixing_and_limit(); deadlines_and_invalid_renewals(); stop_reversal_and_stall(); wrap_and_config(); wire_protocol();
  link_failover();
  std::cout << "6 drive/protocol test groups passed\n";
}
