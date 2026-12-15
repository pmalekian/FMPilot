#include "selfdrive/pandad/external_panda.h"

#include <chrono>
#include <cstdlib>
#include <exception>
#include <sstream>
#include <utility>

#include "openpilot/cereal/messaging/messaging.h"
#include "common/swaglog.h"
#include "common/timing.h"
#include "common/util.h"

namespace {

constexpr auto TICK = std::chrono::milliseconds(10);          // CAN receive, 100 Hz like the internal panda
constexpr int STATE_EVERY_TICKS = 10;                          // health, safety, heartbeat: 10 Hz
constexpr auto SCAN_INTERVAL = std::chrono::milliseconds(1000);
constexpr uint64_t STATE_MAX_AGE_NS = 500ULL * 1000 * 1000;
constexpr uint64_t INPUTS_MAX_AGE_NS = 500ULL * 1000 * 1000;      // main loop quiet this long: stop the heartbeat
constexpr uint64_t FORMATS_LOG_INTERVAL_NS = 60ULL * 1000 * 1000 * 1000;

}  // namespace

ExternalPanda::ExternalPanda(std::set<std::string> ignored_serials, std::set<std::string> known_serials)
    : ExternalPanda(std::move(ignored_serials), std::move(known_serials), Panda::usb_list,
                    [](const std::string &serial) { return new Panda(serial, BUS_OFFSET, true); }) {}

ExternalPanda::ExternalPanda(std::set<std::string> ignored_serials, std::set<std::string> known_serials, Lister lister, Connector connector)
    : ignored_serials_(std::move(ignored_serials)), known_serials_(std::move(known_serials)),
      lister_(std::move(lister)), connector_(std::move(connector)) {}

ExternalPanda::~ExternalPanda() {
  stop();
}

void ExternalPanda::start() {
  if (!thread_.joinable()) {
    thread_ = std::thread(&ExternalPanda::thread_main, this);
  }
}

void ExternalPanda::stop() {
  exit_ = true;
  cv_.notify_all();
  if (thread_.joinable()) {
    thread_.join();
  }
}

void ExternalPanda::set_inputs(bool engaged, bool engaged_mads, bool ignition, bool is_onroad) {
  std::lock_guard lk(mutex_);
  engaged_ = engaged;
  engaged_mads_ = engaged_mads;
  ignition_ = ignition;
  is_onroad_ = is_onroad;
  inputs_mono_time_ = nanos_since_boot();
}

void ExternalPanda::set_safety(std::optional<ExternalPandaSafety> safety) {
  std::lock_guard lk(mutex_);
  safety_ = safety;
}

void ExternalPanda::drain_can(std::vector<can_frame> &out) {
  std::lock_guard lk(mutex_);
  if (rx_.empty()) return;
  out.insert(out.end(), std::make_move_iterator(rx_.begin()), std::make_move_iterator(rx_.end()));
  rx_.clear();
}

void ExternalPanda::send(const capnp::List<cereal::CanData>::Reader &frames) {
  bool queued = false;
  {
    std::lock_guard lk(mutex_);
    // under the lock: the thread clears the queue under it when the panda goes away, so nothing is left for the next one
    if (!alive_) return;
    for (const auto &f : frames) {
      const uint32_t bus = f.getSrc();
      if (bus < BUS_OFFSET || bus >= BUS_OFFSET + PANDA_BUS_OFFSET) continue;
      if (tx_.size() >= MAX_QUEUED_FRAMES) {
        LOGE_100("external panda: transmit queue full, dropping frames");
        break;
      }
      const auto dat = f.getDat();
      tx_.push_back({(long)f.getAddress(), std::string((const char *)dat.begin(), dat.size()), (long)bus});
      queued = true;
    }
  }
  if (queued) cv_.notify_all();
}

std::optional<ExternalPandaState> ExternalPanda::latest_state() {
  std::lock_guard lk(mutex_);
  if (state_ && (nanos_since_boot() - state_->mono_time) < STATE_MAX_AGE_NS) {
    return state_;
  }
  return std::nullopt;
}

void ExternalPanda::thread_main() {
  util::set_thread_name("pandad_external");

  while (!exit_) {
    Panda *panda = try_connect();
    if (panda != nullptr) {
      alive_ = true;
      run(panda);
      LOGW("external panda %s: %s", panda->hw_serial().c_str(), panda->connected() ? "stopped" : "disconnected");
      delete panda;

      std::lock_guard lk(mutex_);
      alive_ = false;
      rx_.clear();
      tx_.clear();
      state_.reset();
      safety_configured_ = false;
      continue;
    }

    std::unique_lock lk(mutex_);
    cv_.wait_for(lk, SCAN_INTERVAL, [&] { return exit_.load(); });
  }
}

Panda *ExternalPanda::try_connect() {
  for (const auto &serial : lister_()) {
    if (ignored_serials_.count(serial) || skipped_serials_.count(serial)) continue;

    Panda *panda = nullptr;
    try {
      panda = connector_(serial);
    } catch (std::exception &e) {
      LOGE_100("external panda %s: failed to connect: %s", serial.c_str(), e.what());
      continue;  // may still be coming up, try again on the next scan
    }

    // a failed read is not an answer: try again on the next scan rather than give up on the panda for the drive
    if (panda->hw_type == cereal::PandaState::PandaType::UNKNOWN) {
      LOGE_100("external panda %s: couldn't read its type, trying again", serial.c_str());
      delete panda;
      continue;
    }
    if (panda->hw_type != cereal::PandaState::PandaType::RED_PANDA) {
      LOGW("external panda %s: not a red panda (hw_type %d), leaving it alone", serial.c_str(), (int)panda->hw_type);
      skipped_serials_.insert(serial);
      delete panda;
      continue;
    }

    if (!getenv("BOARDD_SKIP_FW_CHECK") && !panda->get_firmware_version()) {
      LOGE_100("external panda %s: couldn't read its firmware version, trying again", serial.c_str());
      delete panda;
      continue;
    }
    if (!getenv("BOARDD_SKIP_FW_CHECK") && !panda->up_to_date()) {
      if (known_serials_.count(serial)) {
        LOGE("external panda %s: firmware out of date and pandad.py couldn't flash it, continuing without it", serial.c_str());
      } else {
        LOGE("external panda %s: firmware out of date, pandad.py flashes it once the truck is off", serial.c_str());
        needs_flash_ = true;
      }
      skipped_serials_.insert(serial);
      delete panda;
      continue;
    }

    if (getenv("BOARDD_LOOPBACK")) {
      panda->set_loopback(true);
    }
    for (int i = 0; i < PANDA_CAN_CNT; i++) {
      panda->set_can_fd_auto(i, true);
    }
    panda->set_safety_model(LISTEN_MODE);

    LOGW("external panda %s: connected, buses %u-%u", serial.c_str(), BUS_OFFSET, BUS_OFFSET + PANDA_CAN_CNT - 1);
    return panda;
  }
  return nullptr;
}

void ExternalPanda::run(Panda *panda) {
  auto next_tick = std::chrono::steady_clock::now();
  int tick = 0;
  std::vector<can_frame> rx;
  std::vector<can_frame> tx;

  while (!exit_ && panda->connected()) {
    {
      std::unique_lock lk(mutex_);
      cv_.wait_until(lk, next_tick, [&] { return exit_.load() || !tx_.empty(); });
      tx.swap(tx_);
    }

    // send right away: a frame meant to match one on the internal panda should not wait for the next tick
    if (!tx.empty()) {
      MessageBuilder msg;
      auto out = msg.initEvent().initSendcan(tx.size());
      for (size_t i = 0; i < tx.size(); ++i) {
        out[i].setAddress(tx[i].address);
        out[i].setSrc(tx[i].src);
        out[i].setDat(kj::arrayPtr((const uint8_t *)tx[i].dat.data(), tx[i].dat.size()));
      }
      panda->can_send(out.asReader());
      tx.clear();
    }

    const auto now = std::chrono::steady_clock::now();
    if (now < next_tick) continue;
    next_tick += TICK;
    if (next_tick < now) next_tick = now + TICK;  // after a stall, don't try to catch up

    rx.clear();
    panda->can_receive(rx);
    for (const auto &f : rx) {
      if (f.dat.size() <= 8 && f.src < 64) {
        auto &n = formats_[{f.src, f.address}];
        (f.fd ? n.first : n.second)++;
      }
    }
    if (!rx.empty()) {
      std::lock_guard lk(mutex_);
      if (rx_.size() + rx.size() > MAX_QUEUED_FRAMES) {
        LOGE_100("external panda: receive queue full (main loop not draining), dropping %zu frames", rx_.size());
        rx_.clear();
      }
      rx_.insert(rx_.end(), std::make_move_iterator(rx.begin()), std::make_move_iterator(rx.end()));
    }

    if (++tick % STATE_EVERY_TICKS == 0) {
      update_state(panda);
    }

    // which frames of up to 8 bytes come as CAN FD and which as classic, once a minute (tools/fm/harness.py reads it)
    const uint64_t now_ns = nanos_since_boot();
    if (formats_mono_time_ == 0) {
      formats_mono_time_ = now_ns;
    } else if (now_ns - formats_mono_time_ > FORMATS_LOG_INTERVAL_NS && !formats_.empty()) {
      std::ostringstream ss;
      ss << "external panda frame formats (bus:address:fd:classic):";
      for (const auto &[key, n] : formats_) {
        ss << " " << key.first << ":" << std::hex << key.second << std::dec << ":" << n.first << ":" << n.second;
      }
      LOGW("%s", ss.str().c_str());
      formats_.clear();
      formats_mono_time_ = now_ns;
    }
  }

  // like the internal panda: close the relay on exit unless engaged (pandad exiting engaged is handled by the heartbeat)
  bool engaged;
  {
    std::lock_guard lk(mutex_);
    engaged = engaged_ || engaged_mads_;
  }
  if (panda->connected() && !engaged) {
    panda->set_safety_model(LISTEN_MODE);
  }
}

void ExternalPanda::update_state(Panda *panda) {
  auto health_opt = panda->get_state();
  if (!health_opt) return;
  const health_t health = *health_opt;

  std::array<can_health_t, PANDA_CAN_CNT> can_health{};
  for (uint32_t i = 0; i < PANDA_CAN_CNT; i++) {
    auto can_health_opt = panda->get_can_state(i);
    if (!can_health_opt) return;
    can_health[i] = *can_health_opt;
  }

  bool engaged, engaged_mads, ignition, is_onroad;
  uint64_t inputs_mono_time;
  std::optional<ExternalPandaSafety> safety;
  {
    std::lock_guard lk(mutex_);
    engaged = engaged_;
    engaged_mads = engaged_mads_;
    ignition = ignition_;
    is_onroad = is_onroad_;
    inputs_mono_time = inputs_mono_time_;
    safety = safety_;
  }

  // same rules as the internal panda in send_panda_states() and PandaSafety, driven by the internal panda's ignition.
  // Listening is SILENT here, not NO_OUTPUT: this panda is never the only other node on its buses.
  const bool power_save_desired = !ignition;
  if (((health.flags_pkt & HEALTH_FLAG_POWER_SAVE_ENABLED) != 0U) != power_save_desired) {
    panda->set_power_saving(power_save_desired);
  }

  // a car safety config is set once per onroad session, as PandaSafety does for the internal panda
  if (!is_onroad) {
    safety_configured_ = false;
  }
  const bool should_close_relay = !ignition || !is_onroad;
  if (should_close_relay) {
    if (health.safety_mode_pkt != (uint8_t)LISTEN_MODE) {
      panda->set_safety_model(LISTEN_MODE);
    }
  } else if (!safety_configured_ && safety) {
    LOGW("external panda: setting safety model: %d, param: %d, alternative experience: %d, param_sp: %d",
         (int)safety->safety_model, safety->safety_param, safety->alternative_experience, safety->safety_param_sp);
    panda->set_alternative_experience(safety->alternative_experience, safety->safety_param_sp);
    panda->set_safety_model(safety->safety_model, safety->safety_param);
    safety_configured_ = true;
  }

  // the heartbeat stands for the main loop: if it has gone quiet, let this panda time out like the internal one would
  if (nanos_since_boot() - inputs_mono_time < INPUTS_MAX_AGE_NS) {
    panda->send_heartbeat(engaged, engaged_mads);
  }

  // ignition comes from the internal panda only: box #2's ignition pin isn't wired and could read anything
  health_t reported = health;
  reported.flags_pkt &= ~(HEALTH_FLAG_IGNITION_LINE | HEALTH_FLAG_IGNITION_CAN);

  std::lock_guard lk(mutex_);
  state_ = ExternalPandaState{panda->hw_type, reported, can_health, nanos_since_boot()};
}
