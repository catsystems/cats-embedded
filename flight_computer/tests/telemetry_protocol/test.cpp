// Copyright (C) 2026 Control and Telemetry Systems GmbH
// SPDX-License-Identifier: GPL-3.0-or-later
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <initializer_list>

#include "tasks/telemetry_protocol.hpp"
#include "util/crc.hpp"
#include "util/telemetry_reg.hpp"

namespace {
using namespace task::telemetry_protocol;

bool feed(Parser& parser, const Frame& frame, uint32_t ms, bool bad_crc = false) {
  uint8_t raw[18]{frame.op, frame.length};
  assert(frame.length <= sizeof(frame.data));
  std::memcpy(raw + 2, frame.data, frame.length);
  for (unsigned i = 0; i < 2U + frame.length; ++i) {
    assert(!parser.Push(raw[i], ms));
  }
  return parser.Push(crc8(raw, frame.length + 2) ^ bad_crc, ms + 1);
}

void test_frames() {
  Parser parser;
  for (uint8_t length = 0; length <= 16; ++length) {
    const auto check = [&](uint8_t op, bool valid) {
      Frame frame{op, length, {}};
      std::memset(frame.data, 'v', length);
      assert(!feed(parser, frame, 0, true));
      assert(feed(parser, frame, 2) == valid);
      if (valid) {
        const auto& parsed = parser.Message();
        assert(parsed.op == op && parsed.length == length);
        assert(std::memcmp(parsed.data, frame.data, length) == 0);
      }
    };
    check(CMD_RX, length == 15 || length == 16);
    check(CMD_INFO, length == 3);
    check(CMD_GNSS_LOC, length == 12);
    check(CMD_GNSS_INFO, length == 1);
    check(CMD_GNSS_TIME, length == 3);
    check(CMD_TEMP_INFO, length == 4);
    check(CMD_VERSION_INFO, length > 0);
  }
  assert(!feed(parser, {CMD_VERSION_INFO, 1, {' '}}, 6));
  assert(!feed(parser, {CMD_VERSION_INFO, 2, {'a', 0}}, 8));
  assert(!feed(parser, {CMD_VERSION_INFO, 2, {'a', 127}}, 10));

  // Never splice messages across a transport gap or a long delay between bytes.
  const Frame sat{CMD_GNSS_INFO, 1, {7}};
  for (bool gap : {false, true}) {
    assert(!parser.Push(CMD_RX, 20));
    assert(!parser.Push(16, 20));
    if (gap) {
      parser.Reset();
    }
    assert(feed(parser, sat, gap ? 21 : 50));
    assert(parser.Message().op == CMD_GNSS_INFO);
  }
  assert(!parser.Push(CMD_RX, 52));
  assert(!parser.Push(17, 52));
  assert(feed(parser, sat, 53));
  assert(!parser.Push(0xff, 54));
  assert(feed(parser, sat, 55));
}

Frame location(float lat, float lon) {
  Frame frame{CMD_GNSS_LOC, 12, {}};
  std::memcpy(frame.data, &lat, 4);
  std::memcpy(frame.data + 4, &lon, 4);
  return frame;
}

void test_gnss() {
  GnssState gnss;
  const Frame sats{CMD_GNSS_INFO, 1, {12}};
  const Frame utc{CMD_GNSS_TIME, 3, {10, 35, 18}};
  assert(!gnss.Update(sats, 50));
  assert(gnss.Position(50).lat == 0.F);
  assert(gnss.Update(location(47.3F, 8.5F), 100));
  assert(!gnss.Update(sats, 200));
  assert(!gnss.Update(utc, 500));
  for (const auto& bad : {location(91, 1), location(1, -181), location(0, 0), location(NAN, 8), location(1, INFINITY),
                          Frame{CMD_GNSS_LOC, 8, {}}, Frame{CMD_GNSS_INFO, 2, {}}, Frame{CMD_GNSS_TIME, 2, {}},
                          Frame{CMD_GNSS_TIME, 3, {60, 0, 0}}, Frame{CMD_GNSS_TIME, 3, {0, 60, 0}},
                          Frame{CMD_GNSS_TIME, 3, {0, 0, 24}}}) {
    assert(!gnss.Update(bad, 600));
  }
  auto pos = gnss.Position(2099);
  assert(pos.lat == 47.3F && pos.lon == 8.5F && pos.sats == 12);
  assert(gnss.Position(2100).lat == 0.F);
  assert(gnss.Time(2499).hour == 18 && gnss.Time(2499).min == 35 && gnss.Time(2499).sec == 10);
  assert(gnss.Time(2500).hour == 0);
  gnss.Expire(2500);
  assert(gnss.Position(100).lat == 0.F && gnss.Time(500).hour == 0);

  // Valid single-zero coordinates and unsigned wraparound. Satellite count only arrives on change.
  assert(gnss.Update(location(0, 180), UINT32_MAX - 100));
  assert(gnss.Update(location(-90, 0), UINT32_MAX - 50));
  assert(!gnss.Update(utc, UINT32_MAX - 50));
  pos = gnss.Position(50);
  assert(pos.sats == 12 && pos.lat == -90.F && pos.lon == 0.F);
  assert(gnss.Time(50).sec == 10);
  assert(!gnss.Update(sats, 1940));
  assert(gnss.Position(1949).lat == 0.F && gnss.Time(1949).sec == 0);
}

void test_session() {
  constexpr uint32_t code = 123456U;
  constexpr uint8_t last_event = 8;
  for (uint8_t length : {15, 16}) {
    Frame neutral{CMD_RX, length, {0x72}};
    std::memcpy(neutral.data + 1, &code, sizeof(code));
    neutral.data[6] = 1;
    neutral.data[15] = 0xfe;  // Not part of the command.
    Frame action = neutral;
    action.data[5] = last_event;
    TestSession off(false, code);
    assert(off.Receive(neutral, 0, 5, last_event) == Decision::kIgnore && !off.Armed());
    TestSession live(true, code);
    assert(live.Receive(action, 0, 5, last_event) == Decision::kIgnore && !live.Armed());
    for (unsigned i : {0, 1}) {
      Frame bad = neutral;
      ++bad.data[i];
      assert(live.Receive(bad, 0, 5, last_event) == Decision::kIgnore && !live.Armed());
    }
    Frame short_command = neutral;
    short_command.length = 7;
    assert(live.Receive(short_command, 0, 5, last_event) == Decision::kIgnore && !live.Armed());
    assert(live.Receive(neutral, 100, 350, last_event) == Decision::kArm && live.Armed());
    assert(live.Receive(action, 400, 405, last_event) == Decision::kEvent);
    assert(live.Receive(action, 1500, 1500, last_event) == Decision::kIgnore);
    assert(!live.Expire(2399));
    assert(live.Expire(2400) && !live.Armed());
    assert(live.Receive(action, 2401, 2401, last_event) == Decision::kIgnore);
    assert(live.Receive(neutral, 2402, 2653, last_event) == Decision::kDisarm && !live.Armed());
    for (auto bad : {0, 2, 255}) {
      Frame disarm = neutral;
      disarm.data[6] = bad;
      assert(live.Receive(neutral, 3000, 3000, last_event) == Decision::kArm);
      assert(live.Receive(disarm, 3050, 3050, last_event) == Decision::kDisarm && !live.Armed());
      assert(live.Receive(action, 3100, 3100, last_event) == Decision::kIgnore);
    }
    assert(live.Receive(neutral, 3200, 3200, last_event) == Decision::kArm);
    assert(live.Receive(action, 5200, 5200, last_event) == Decision::kDisarm);
    assert(live.Receive(neutral, 5500, 5550, last_event) == Decision::kArm);
    assert(live.Receive(action, 5600, 5851, last_event) == Decision::kDisarm);
    assert(live.Receive(neutral, UINT32_MAX - 10, 10, last_event) == Decision::kArm);
    assert(live.Receive(action, 20, 25, last_event) == Decision::kEvent);
    assert(live.Receive(neutral, 30, 35, last_event) == Decision::kArm);
    assert(live.Receive(action, 40, 45, last_event) == Decision::kEvent);
    live.Reset();
    assert(!live.Armed() && live.Receive(action, 50, 55, last_event) == Decision::kIgnore);
    assert(live.Receive(neutral, 60, 65, last_event) == Decision::kArm);
    action.data[5] = last_event + 1;
    assert(live.Receive(action, 70, 75, last_event) == Decision::kDisarm && !live.Armed());
  }
}
}  // namespace

int main() {
  test_frames();
  test_gnss();
  test_session();
  std::puts("Telemetry protocol regression tests passed.");
}
