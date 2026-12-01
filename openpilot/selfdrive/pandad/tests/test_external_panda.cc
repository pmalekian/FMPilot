// FM Pilot: tests for the external (USB) panda worker of the dual-intercept angle harness, on a fake panda.
#include <atomic>
#include <chrono>
#include <cstdlib>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

#include "common/tests/native_test.h"
#include "openpilot/cereal/messaging/messaging.h"
#include "selfdrive/pandad/external_panda.h"

using SafetyModel = cereal::CarParams::SafetyModel;
using PandaType = cereal::PandaState::PandaType;

// what the fake panda has been told and what it has to hand out, shared with the test
struct FakeState {
  std::mutex m;
  std::atomic<bool> connected{true};
  PandaType hw_type = PandaType::RED_PANDA;
  uint16_t safety_mode = (uint16_t)SafetyModel::SILENT;
  uint16_t safety_param = 0;
  uint16_t alternative_experience = 0;
  bool power_save = true;
  bool ignition = false;
  int type_read_failures = 0;  // the next hw type reads that fail
  int heartbeats = 0;
  int writes = 0;  // every control write
  int fd_auto_set = 0;
  std::vector<uint16_t> safety_history;
  std::vector<uint8_t> rx_bytes;  // what the next bulk read returns
  std::vector<uint8_t> tx_bytes;  // everything bulk-written
};

class FakeHandle : public PandaCommsHandle {
public:
  explicit FakeHandle(std::shared_ptr<FakeState> st) : st(st) { hw_serial = "fake"; }
  bool connected() override { return st->connected; }

  int control_write(uint8_t request, uint16_t param1, uint16_t param2, unsigned int) override {
    std::lock_guard lk(st->m);
    st->writes++;
    if (request == 0xdc) { st->safety_mode = param1; st->safety_param = param2; st->safety_history.push_back(param1); }
    if (request == 0xdf) st->alternative_experience = param1;
    if (request == 0xe7) st->power_save = param1;
    if (request == 0xf3) st->heartbeats++;
    if (request == 0xe8) st->fd_auto_set++;
    return 0;
  }

  int control_read(uint8_t request, uint16_t, uint16_t, unsigned char *data, uint16_t length, unsigned int) override {
    std::lock_guard lk(st->m);
    if (request == 0xc1) {
      if (st->type_read_failures > 0) { st->type_read_failures--; return -1; }
      data[0] = (uint8_t)st->hw_type;
      return 1;
    }
    if (request == 0xd2) {
      health_t h{};
      h.safety_mode_pkt = st->safety_mode;
      h.safety_param_pkt = st->safety_param;
      h.alternative_experience_pkt = st->alternative_experience;
      h.flags_pkt = (st->power_save ? HEALTH_FLAG_POWER_SAVE_ENABLED : 0U) |
                    (st->ignition ? (HEALTH_FLAG_IGNITION_LINE | HEALTH_FLAG_IGNITION_CAN) : 0U);
      memcpy(data, &h, std::min<size_t>(length, sizeof(h)));
      return sizeof(h);
    }
    if (request == 0xc2) {
      can_health_t c{};
      memcpy(data, &c, std::min<size_t>(length, sizeof(c)));
      return sizeof(c);
    }
    if (request == 0xd3 || request == 0xd4) {  // firmware signature halves: one no build here matches
      memset(data, 0xab, length);
      return length;
    }
    return 0;  // debug log: nothing
  }

  int bulk_write(unsigned char, unsigned char *data, int length, unsigned int) override {
    std::lock_guard lk(st->m);
    st->tx_bytes.insert(st->tx_bytes.end(), data, data + length);
    return length;
  }

  int bulk_read(unsigned char, unsigned char *data, int length, unsigned int) override {
    std::lock_guard lk(st->m);
    int n = std::min<int>(length, st->rx_bytes.size());
    memcpy(data, st->rx_bytes.data(), n);
    st->rx_bytes.erase(st->rx_bytes.begin(), st->rx_bytes.begin() + n);
    return n;
  }

private:
  std::shared_ptr<FakeState> st;
};

// packs and unpacks the panda wire format with local bus numbers
struct Packer : public Panda {
  Packer() : Panda(0U) {}
  std::vector<uint8_t> pack(const capnp::List<cereal::CanData>::Reader &frames) {
    std::vector<uint8_t> out;
    pack_can_buffer(frames, [&](uint8_t *chunk, size_t size) { out.insert(out.end(), chunk, chunk + size); });
    return out;
  }
  std::vector<can_frame> unpack(std::vector<uint8_t> bytes) {
    std::vector<can_frame> frames;
    uint32_t size = bytes.size();
    unpack_can_buffer(bytes.data(), size, frames);
    return frames;
  }
};

template <typename F>
bool wait_for(F pred, int timeout_ms = 3000) {
  auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
  while (std::chrono::steady_clock::now() < deadline) {
    if (pred()) return true;
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  return pred();
}

struct Rig {
  std::shared_ptr<FakeState> st = std::make_shared<FakeState>();
  std::atomic<bool> listed{true};
  std::atomic<int> connects{0};
  std::unique_ptr<ExternalPanda> ext;

  explicit Rig(std::set<std::string> known = {}) {
    ext = std::make_unique<ExternalPanda>(std::set<std::string>{"ignored"}, known,
      [this]() { return listed ? std::vector<std::string>{"ignored", "red"} : std::vector<std::string>{}; },
      [this](const std::string &serial) {
        CHECK(serial == "red");  // the ignored serial is never opened
        connects++;
        st->connected = true;
        return new Panda(std::make_unique<FakeHandle>(st), ExternalPanda::BUS_OFFSET);
      });
    ext->start();
  }
  uint16_t mode() { std::lock_guard lk(st->m); return st->safety_mode; }
};

void test_connects_listen_only() {
  Rig rig;
  CHECK(wait_for([&] { return rig.ext->alive(); }));
  CHECK(wait_for([&] { return rig.ext->latest_state().has_value(); }));
  CHECK(rig.mode() == (uint16_t)SafetyModel::SILENT);
  CHECK(rig.st->fd_auto_set == PANDA_CAN_CNT);
  CHECK(rig.ext->latest_state()->hw_type == PandaType::RED_PANDA);

  // onroad with ignition but no second safety config: stays listen-only, relay off
  rig.ext->set_inputs(true, true, true, true);
  int hb = rig.st->heartbeats;
  CHECK(wait_for([&] { return rig.st->heartbeats >= hb + 3; }));
  CHECK(rig.mode() == (uint16_t)SafetyModel::SILENT);
  CHECK(!rig.st->power_save);
  for (auto m : rig.st->safety_history) CHECK(m == (uint16_t)SafetyModel::SILENT);

  // its own ignition flags never reach pandaStates: ignition is the internal panda's
  {
    std::lock_guard lk(rig.st->m);
    rig.st->ignition = true;
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  auto state = rig.ext->latest_state();
  CHECK(state.has_value());
  CHECK((state->health.flags_pkt & (HEALTH_FLAG_IGNITION_LINE | HEALTH_FLAG_IGNITION_CAN)) == 0U);

  // the main loop goes quiet: the heartbeat stops, so the panda can time out
  std::this_thread::sleep_for(std::chrono::milliseconds(600));
  hb = rig.st->heartbeats;
  std::this_thread::sleep_for(std::chrono::milliseconds(400));
  CHECK(rig.st->heartbeats == hb);
  rig.ext->set_inputs(true, true, true, true);
  CHECK(wait_for([&] { return rig.st->heartbeats > hb; }));
}

void test_can_routing() {
  Rig rig;
  CHECK(wait_for([&] { return rig.ext->alive(); }));

  // received on local buses 0-2, reported on global 4-6
  {
    MessageBuilder msg;
    auto frames = msg.initEvent().initSendcan(3);
    uint8_t dat[8] = {0, 1, 2, 3, 4, 5, 6, 7};
    for (int i = 0; i < 3; i++) {
      frames[i].setAddress(0x110 + i);
      frames[i].setSrc(i);
      frames[i].setDat(kj::ArrayPtr(dat, 8));
    }
    Packer p;
    auto bytes = p.pack(frames.asReader());
    std::lock_guard lk(rig.st->m);
    rig.st->rx_bytes = bytes;
  }
  std::vector<can_frame> got;
  CHECK(wait_for([&] { rig.ext->drain_can(got); return got.size() >= 3; }));
  CHECK(got.size() == 3);
  for (int i = 0; i < 3; i++) {
    CHECK(got[i].src == 4 + i);
    CHECK(got[i].address == 0x110 + i);
  }

  // sent: only buses 4-6 go to this panda, as local 0-2, promptly
  {
    MessageBuilder msg;
    auto frames = msg.initEvent().initSendcan(4);
    uint8_t dat[8] = {9, 9, 9, 9, 9, 9, 9, 9};
    const int buses[] = {0, 2, 4, 6};
    for (int i = 0; i < 4; i++) {
      frames[i].setAddress(0x200 + buses[i]);
      frames[i].setSrc(buses[i]);
      frames[i].setDat(kj::ArrayPtr(dat, 8));
    }
    rig.ext->send(frames.asReader());
  }
  CHECK(wait_for([&] { std::lock_guard lk(rig.st->m); return !rig.st->tx_bytes.empty(); }, 50));
  std::vector<uint8_t> tx;
  {
    std::lock_guard lk(rig.st->m);
    tx = rig.st->tx_bytes;
  }
  Packer p;
  auto sent = p.unpack(tx);
  CHECK(sent.size() == 2);
  CHECK(sent[0].src == 0 && sent[0].address == 0x204);
  CHECK(sent[1].src == 2 && sent[1].address == 0x206);
}

void test_second_safety_config() {
  Rig rig;
  CHECK(wait_for([&] { return rig.ext->alive(); }));

  // a second safety config is only applied onroad with ignition, once per onroad session
  rig.ext->set_safety(ExternalPandaSafety{SafetyModel::RIVIAN, 2, 5, 0});
  rig.ext->set_inputs(false, false, false, false);
  int hb = rig.st->heartbeats;
  CHECK(wait_for([&] { return rig.st->heartbeats >= hb + 3; }));
  CHECK(rig.mode() == (uint16_t)SafetyModel::SILENT);

  rig.ext->set_inputs(false, false, true, true);
  CHECK(wait_for([&] { return rig.mode() == (uint16_t)SafetyModel::RIVIAN; }));
  CHECK(rig.st->safety_param == 2);
  CHECK(rig.st->alternative_experience == 5);

  // ignition off closes the relay
  rig.ext->set_inputs(false, false, false, false);
  CHECK(wait_for([&] { return rig.mode() == (uint16_t)SafetyModel::SILENT; }));
  CHECK(wait_for([&] { std::lock_guard lk(rig.st->m); return rig.st->power_save; }));
}

void test_disconnect_and_reconnect() {
  Rig rig;
  CHECK(wait_for([&] { return rig.ext->alive(); }));
  rig.listed = false;
  rig.st->connected = false;
  CHECK(wait_for([&] { return !rig.ext->alive(); }));
  CHECK(!rig.ext->latest_state().has_value());

  // sending to a missing panda is a no-op
  MessageBuilder msg;
  auto frames = msg.initEvent().initSendcan(1);
  frames[0].setSrc(4);
  rig.ext->send(frames.asReader());

  rig.listed = true;
  CHECK(wait_for([&] { return rig.ext->alive(); }));
  CHECK(rig.connects == 2);
}

void test_not_a_red_panda() {
  auto st = std::make_shared<FakeState>();
  st->hw_type = PandaType::BLACK_PANDA;
  std::atomic<int> connects{0};
  ExternalPanda ext({}, {}, [] { return std::vector<std::string>{"x"}; },
                    [&](const std::string &) { connects++; return new Panda(std::make_unique<FakeHandle>(st), ExternalPanda::BUS_OFFSET); });
  ext.start();
  std::this_thread::sleep_for(std::chrono::milliseconds(2500));
  CHECK(!ext.alive());
  CHECK(connects == 1);  // checked once, then left alone
  CHECK(st->safety_history.empty());
  CHECK(st->writes == 0);  // not even the comms reset: it may be a longitudinal kit's bridge with its own firmware
}

void test_failed_read_is_retried() {
  Rig rig;
  {
    std::lock_guard lk(rig.st->m);
    rig.st->type_read_failures = 1;  // the first connect can't read the type
  }
  CHECK(wait_for([&] { return rig.ext->alive(); }, 4000));
  CHECK(rig.connects == 2);
}

void test_outdated_firmware() {
  // no firmware file next to the test: every panda reads as out of date
  unsetenv("BOARDD_SKIP_FW_CHECK");
  {
    Rig rig;
    CHECK(wait_for([&] { return rig.ext->needs_flash(); }));
    CHECK(!rig.ext->alive());
  }
  {
    Rig rig({"red"});  // pandad.py already tried: don't ask again
    std::this_thread::sleep_for(std::chrono::milliseconds(1500));
    CHECK(!rig.ext->needs_flash());
    CHECK(!rig.ext->alive());
  }
  setenv("BOARDD_SKIP_FW_CHECK", "1", 1);
}

void test_all() {
  setenv("BOARDD_SKIP_FW_CHECK", "1", 1);
  test_connects_listen_only();
  test_can_routing();
  test_second_safety_config();
  test_disconnect_and_reconnect();
  test_not_a_red_panda();
  test_failed_read_is_retried();
  test_outdated_firmware();
}

int main() {
  return run_native_test(test_all);
}
