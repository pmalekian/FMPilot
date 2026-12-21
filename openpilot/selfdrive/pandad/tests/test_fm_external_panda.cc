// FM Pilot: an external red panda next to a comma 3X/4's internal panda (the Rivian dual-intercept harness's) follows
// the internal panda's ignition, and pandad.py's PANDAD_IGNORE_SERIALS list. Compiles the actual publisher, replacing
// only PubMaster::send.
#include "selfdrive/pandad/pandad.cc"
#include "common/tests/native_test.h"

namespace {
kj::Array<capnp::word> last_message;
}

int wrapped_send(PubMaster *, const char *, MessageBuilder &) asm("__wrap__ZN9PubMaster4sendEPKcR14MessageBuilder");
int wrapped_send(PubMaster *, const char *name, MessageBuilder &message) {
  CHECK(std::string(name) == "pandaStates");
  last_message = capnp::messageToFlatArray(message);
  return 0;
}

class StateHandle : public PandaCommsHandle {
public:
  health_t health{};
  explicit StateHandle(uint8_t flags) {
    health.flags_pkt = flags;
    health.safety_mode_pkt = (uint8_t)cereal::CarParams::SafetyModel::NO_OUTPUT;
  }
  int control_write(uint8_t request, uint16_t p1, uint16_t, unsigned int) override {
    if (request == 0xdc) health.safety_mode_pkt = p1;
    return 0;
  }
  int control_read(uint8_t request, uint16_t, uint16_t, unsigned char *data, uint16_t length, unsigned int) override {
    if (request == 0xd2 && length == sizeof(health)) { std::memcpy(data, &health, length); return length; }
    if (request == 0xc2 && length == sizeof(can_health_t)) { std::memset(data, 0, length); return length; }
    return -1;
  }
  int bulk_write(unsigned char, unsigned char *, int, unsigned int) override { return 0; }
  int bulk_read(unsigned char, unsigned char *, int, unsigned int) override { return 0; }
  void cleanup() override {}
};
class StatePanda : public Panda {
public:
  StatePanda(uint8_t flags, cereal::PandaState::PandaType type, uint32_t offset)
    : Panda(std::make_unique<StateHandle>(flags), type, offset) {}
};

struct Result {
  bool ignition;
  std::vector<std::pair<bool, bool>> reported;  // per panda: ignitionLine, ignitionCan
};

Result run(cereal::PandaState::PandaType internal_type, uint8_t internal_flags,
           cereal::PandaState::PandaType external_type, uint8_t external_flags) {
  StatePanda internal(internal_flags, internal_type, 0), external(external_flags, external_type, PANDA_BUS_OFFSET);
  std::vector<Panda *> pandas{&internal, &external};
  PubMaster pm({});
  auto ignition = send_panda_states(&pm, pandas, true, false);
  CHECK(ignition.has_value());
  capnp::FlatArrayMessageReader reader(last_message.asPtr());
  Result result{*ignition, {}};
  for (auto ps : reader.getRoot<cereal::Event>().getPandaStates()) {
    result.reported.emplace_back(ps.getIgnitionLine(), ps.getIgnitionCan());
  }
  CHECK(result.reported.size() == 2);
  return result;
}

void test_external_red_panda_ignition() {
  using Type = cereal::PandaState::PandaType;
  constexpr uint8_t BOTH = HEALTH_FLAG_IGNITION_LINE | HEALTH_FLAG_IGNITION_CAN;
  for (auto internal : {Type::CUATRO, Type::TRES}) {
    for (auto red : {Type::RED_PANDA, Type::RED_PANDA_V2}) {
      // the red panda's unwired ignition pin (or anything it sees on its network) doesn't start the car
      auto r = run(internal, 0, red, BOTH);
      CHECK(!r.ignition && !r.reported[1].first && !r.reported[1].second);
      // the internal panda's ignition still counts, and is reported unchanged
      r = run(internal, HEALTH_FLAG_IGNITION_LINE, red, 0);
      CHECK(r.ignition && r.reported[0].first);
      r = run(internal, HEALTH_FLAG_IGNITION_CAN, red, BOTH);
      CHECK(r.ignition && r.reported[0].second && !r.reported[1].first && !r.reported[1].second);
    }
  }
  // StarPilot's comma 3 + red panda topology is unchanged: the DOS's ignition line is dropped, the red panda's counts
  auto r = run(Type::DOS, HEALTH_FLAG_IGNITION_LINE, Type::RED_PANDA, HEALTH_FLAG_IGNITION_LINE);
  CHECK(r.ignition && !r.reported[0].first && r.reported[1].first);
}

void test_ignore_serials_from_env() {
  setenv("FM_TEST_SERIALS", "aaa,,bbb,", 1);
  CHECK((serials_from_env("FM_TEST_SERIALS") == std::vector<std::string>{"aaa", "bbb"}));
  setenv("FM_TEST_SERIALS", "", 1);
  CHECK(serials_from_env("FM_TEST_SERIALS").empty());
  unsetenv("FM_TEST_SERIALS");
  CHECK(serials_from_env("FM_TEST_SERIALS").empty());
}

int main() {
  return run_native_test([] {
    test_external_red_panda_ignition();
    test_ignore_serials_from_env();
  });
}
