#pragma once

// FM Pilot: the second panda of the dual-intercept angle harness (an external red panda on USB).
//
// openpilot dropped multi-panda support in Feb 2026 (#37217). The angle harness needs a second
// panda: the EPAS wants the angle command on the front-object bus as well as on the primary bus,
// and the internal panda has no channels left for it. The external panda owns buses 4-6
// (its local 0-2 plus PANDA_BUS_OFFSET).
//
// Unlike openpilot's old multi-panda pandad, everything that touches the external panda runs on
// its own thread. The internal panda keeps exactly its single-panda code path and timing: a slow,
// flaky or unplugged USB link can only affect the external panda, never the internal one, and
// never makes pandad restart while driving.
//
// Lifecycle: the thread looks for a red panda on USB about once a second, connects to it when one
// shows up (USB can take up to a minute after boot), runs it until it disappears, then looks again.
// A red panda whose firmware is out of date is left alone and reported through needs_flash(), so
// pandad can exit while the truck is off and let pandad.py flash it.

#include <array>
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <map>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include "selfdrive/pandad/panda.h"

struct ExternalPandaState {
  cereal::PandaState::PandaType hw_type;
  health_t health;
  std::array<can_health_t, PANDA_CAN_CNT> can_health;
  uint64_t mono_time;  // nanos_since_boot() when read
};

struct ExternalPandaSafety {
  cereal::CarParams::SafetyModel safety_model;
  uint16_t safety_param;
  uint16_t alternative_experience;
  uint16_t safety_param_sp;
};

class ExternalPanda {
public:
  // serials never to touch (comma-separated PANDAD_IGNORE_SERIALS, set by pandad.py), e.g. a black panda bridge
  // known: serials pandad.py already tried to flash; an outdated one of those doesn't ask for another try
  ExternalPanda(std::set<std::string> ignored_serials, std::set<std::string> known_serials = {});

  // for unit tests: how USB pandas are listed and opened
  using Lister = std::function<std::vector<std::string>()>;
  using Connector = std::function<Panda *(const std::string &serial)>;
  ExternalPanda(std::set<std::string> ignored_serials, std::set<std::string> known_serials, Lister lister, Connector connector);
  ~ExternalPanda();

  void start();
  void stop();

  bool alive() const { return alive_; }
  bool needs_flash() const { return needs_flash_; }

  // inputs from the main loop, 10 Hz
  void set_inputs(bool engaged, bool engaged_mads, bool ignition, bool is_onroad);
  // the safety config this panda should run while onroad; nullopt keeps it in SILENT (relay off, listen only: it
  // doesn't even acknowledge frames, so a bit rate that doesn't match the bus can't disturb it)
  void set_safety(std::optional<ExternalPandaSafety> safety);

  // moves the frames received since the last call into out
  void drain_can(std::vector<can_frame> &out);
  // queues the frames addressed to this panda's buses and wakes the thread to send them right away
  void send(const capnp::List<cereal::CanData>::Reader &frames);
  // the latest health, if read within the last 500 ms
  std::optional<ExternalPandaState> latest_state();

  static constexpr uint32_t BUS_OFFSET = PANDA_BUS_OFFSET;
  static constexpr size_t MAX_QUEUED_FRAMES = 20000;
  static constexpr cereal::CarParams::SafetyModel LISTEN_MODE = cereal::CarParams::SafetyModel::SILENT;

private:
  void thread_main();
  Panda *try_connect();
  void run(Panda *panda);
  void update_state(Panda *panda);

  const std::set<std::string> ignored_serials_;
  const std::set<std::string> known_serials_;
  const Lister lister_;
  const Connector connector_;
  std::set<std::string> skipped_serials_;  // not a red panda, or failed to connect: don't retry every second

  std::thread thread_;
  std::atomic<bool> exit_{false};
  std::atomic<bool> alive_{false};
  std::atomic<bool> needs_flash_{false};

  std::mutex mutex_;
  std::condition_variable cv_;
  std::vector<can_frame> rx_;
  std::vector<can_frame> tx_;
  std::optional<ExternalPandaState> state_;
  std::optional<ExternalPandaSafety> safety_;
  bool engaged_ = false;
  bool engaged_mads_ = false;
  bool ignition_ = false;
  bool is_onroad_ = false;
  uint64_t inputs_mono_time_ = 0;  // when the main loop last called set_inputs()

  // frames of up to 8 bytes received per (bus, address) as CAN FD / classic since the last summary: on the CAN FD
  // front-object network an 8-byte frame can be either, and a copy must match the format the EPAS expects
  std::map<std::pair<long, long>, std::pair<uint32_t, uint32_t>> formats_;
  uint64_t formats_mono_time_ = 0;

  // the thread's own view, set once per onroad session like PandaSafety does for the internal panda
  bool safety_configured_ = false;
};
