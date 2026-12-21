#include "dongle.hpp"
#include "common/i18n.hpp"
#include "common/radio_image.hpp"

#include <cmath>

#include <hidapi/hidapi.h>
#include <nlohmann/json.hpp>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstring>

#include "common/dongle_bank.hpp"
#include "common/nordic_dfu.hpp"
#include "device_config.hpp"
#include "doorman_dongle.hpp"

namespace openhouse::dongle {
namespace {
static_assert(lh::usb::kDoormanInterfaces == kInterfaces);
// Commands (doorman/dongle-fw/src/dongle.h, link.c)
constexpr uint8_t kInfo = 0x01, kBootloader = 0x10, kReset = 0x12, kClearCrash = 0x14, kLink = 0x20, kDown = 0x21,
                  kScan = 0x22, kStats = 0x23, kPair = 0x24, kSlotsCmd = 0x25, kForget = 0x26, kChannels = 0x27,
                  kCodec = 0x28, kLive = 0x29, kIdent = 0x2A, kTiming = 0x2D, kHopTuning = 0x30, kSetName = 0x34,
                  kGetName = 0x35, kListEntry = 0x46, kForgetEntry = 0x48, kNameEntry = 0x49, kHome = 0x36, kRepeaters = 0x3C, kSatStatus = 0x3D, kRelayStats = 0x3E, kRole = 0x3F;
constexpr size_t kNameMax = 59;  // what the dongle keeps (link.c DML_NAME_MAX): 43 from 0x003B (its pairing list)
size_t NameMax(int firmware) { return firmware >= 0x003B ? 43 : kNameMax; }
constexpr uint8_t kCompat = 0x4E;   // compatibility mode, USB fail-safe (fw 0x005A+)
constexpr uint8_t kKeep = 0xFF;   // 0x2D, 0x3F: read, change nothing
/* A 0x22 scan request is dropped occasionally, with no reply at all: retry each half
   of a sweep, with a gap so the retry does not land in the same busy radio cycle. */
constexpr int kScanAttempts = 3;
constexpr double kScanRetryGap = 0.12;

hid_device* H(void* p) { return static_cast<hid_device*>(p); }
uint32_t Rd32(const uint8_t* p) { uint32_t v; std::memcpy(&v, p, 4); return v; }

std::string Hex(const uint8_t* p, int n) {
  static const char* d = "0123456789abcdef";
  std::string s;
  for (int i = n - 1; i >= 0; --i) { s += d[p[i] >> 4]; s += d[p[i] & 15]; }   // as the dongle prints it
  return s;
}

void Push(std::deque<float>& h, float v) {
  h.push_back(v);
  while (h.size() > size_t(kHistory)) h.pop_front();
}

// A model name for the UI, from the device's config.
std::string ModelName(const nlohmann::json& j) {
  const std::string model = j.value("model_number", std::string());
  if (!model.empty()) return model;
  const std::string render = j.value("render_model", std::string());
  if (render.find("tracker_vive_1_0") != std::string::npos) return "Vive Tracker 1.0";
  if (render.find("tracker") != std::string::npos) return "Tracker";
  const std::string cls = j.value("device_class", std::string());
  return cls.empty() ? "Lighthouse device" : cls;
}
}  // namespace

double Now() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }

// ---------------------------------------------------------------------------------------------
Dongle::Dongle(std::array<std::string, kInterfaces> paths, std::string serial)
    : paths_(std::move(paths)), serial_(std::move(serial)) {
  state_.serial = serial_;
  state_.path = paths_[0];
  packSeq_.fill(-1);
  thread_ = std::thread([this] { Run(); });
}

Dongle::Dongle(DongleState fake) : serial_(fake.serial), state_(std::move(fake)) { fake_ = true; }

Dongle::~Dongle() {
  stop_ = true;
  if (thread_.joinable()) thread_.join();
}

DongleState Dongle::Snapshot() const {
  std::lock_guard lock(mutex_);
  return state_;
}

void Dongle::Queue(std::function<void()> action) {
  std::lock_guard lock(mutex_);
  actions_.push_back(std::move(action));
}

void Dongle::SetHub(const std::string& hub, int port) {
  std::lock_guard lock(mutex_);
  state_.hub = hub;
  state_.hubPort = port;
}

void Dongle::SetNickname(int slot, const std::string& name) {
  std::lock_guard lock(mutex_);
  if (slot >= 0 && slot < kSlots) state_.slots[slot].nickname = name;
}

void Dongle::SetName(int slot, std::string name, Done done) {
  // Cut to what the dongle keeps, on a character boundary (UTF-8).
  int fw;
  { std::lock_guard lock(mutex_); fw = state_.firmware; }
  if (name.size() > NameMax(fw)) {
    size_t n = NameMax(fw);
    while (n > 0 && (uint8_t(name[n]) & 0xC0) == 0x80) --n;
    name.resize(n);
  }
  Queue([=, this] {
    uint8_t a[2 + kNameMax] = {uint8_t(slot), uint8_t(name.size())};
    std::memcpy(a + 2, name.data(), name.size());
    Reply r;
    const bool ok = Command(kSetName, a, 2 + name.size(), &r) && r.status == 0;
    if (ok) { std::lock_guard lock(mutex_); state_.slots[slot].nickname = name; }
    if (done) done(ok, ok ? TR("Name saved on the dongle") : TR("the dongle didn't take the name"));
  });
}

void Dongle::SetKnown(const std::string& pairId, const Identity& id) {
  std::lock_guard lock(mutex_);
  for (auto& [k, v] : known_)
    if (k == pairId) { v = id; return; }
  known_.emplace_back(pairId, id);
}

bool Dongle::OpenControl() {
  if (paths_[0].empty()) return false;
  devs_[0] = hid_open_path(paths_[0].c_str());
  if (!devs_[0]) return false;
  hid_set_nonblocking(H(devs_[0]), 1);
  dev0_ = devs_[0];
  return true;
}

void Dongle::OpenNextStream() {
  while (nextStreamToOpen_ < kInterfaces && paths_[size_t(nextStreamToOpen_)].empty()) ++nextStreamToOpen_;
  if (nextStreamToOpen_ >= kInterfaces || stop_) return;
  const int i = nextStreamToOpen_++;
  devs_[i] = hid_open_path(paths_[size_t(i)].c_str());
  if (devs_[i]) hid_set_nonblocking(H(devs_[i]), 1);
}

void Dongle::Close() {
  for (auto& d : devs_) { if (d) hid_close(H(d)); d = nullptr; }
  dev0_ = nullptr;
}

// One command and its reply; stream reports read meanwhile are handled as they come.
bool Dongle::Command(uint8_t cmd, const uint8_t* args, size_t n, Reply* reply, int timeoutMs) {
  if (!dev0_) return false;
  seq_ = uint8_t(0x80 | (seq_ + 1));   // 128..255: the driver uses 1..127 (it sees our replies too)
  const uint8_t seq = seq_;
  uint8_t out[65] = {0, cmd, seq};
  std::memcpy(out + 3, args, std::min<size_t>(n, 62));
  if (hid_write(H(dev0_), out, sizeof out) < 0) { alive_ = false; return false; }
  const double until = Now() + timeoutMs / 1000.0;
  uint8_t r[64];
  while (Now() < until && !stop_) {
    const int got = hid_read_timeout(H(dev0_), r, sizeof r, 5);
    if (got < 0) { alive_ = false; return false; }
    for (int i = 1; i < kInterfaces; ++i)
      if (devs_[i]) for (int k = 0; k < 16; ++k) {
        uint8_t q[64];
        const int m = hid_read(H(devs_[i]), q, sizeof q);
        if (m <= 0) break;
        OnReport(q, m);
      }
    if (got == 0) continue;
    if (got == sizeof(r) && r[0] == cmd && r[1] == seq) {
      if (reply) { reply->status = r[2]; std::memcpy(reply->data.data(), r + 3, 61); }
      return r[2] == 0;
    }
    OnReport(r, got);
  }
  return false;
}

void Dongle::ReadPending(int timeoutMs) {
  uint8_t r[64];
  for (int pass = 0; pass < 200; ++pass) {
    bool any = false;
    for (void* d : devs_) {
      if (!d) continue;
      const int n = pass == 0 && d == dev0_ ? hid_read_timeout(H(d), r, sizeof r, timeoutMs) : hid_read(H(d), r, sizeof r);
      if (n < 0) { alive_ = false; return; }
      if (n > 0) { OnReport(r, n); any = true; }
    }
    if (!any) return;
  }
}

void Dongle::OnReport(const uint8_t* r, int n) {
  if (n >= 5 && r[0] == 0x82 && r[1] < kSlots) {
    // Packed (cmd 0x37, which the driver and tools turn on for the whole dongle): [len][frame] items back to
    // back across reports. A seq gap loses what was being put together; reading starts again at an item.
    const int slot = r[1], len = std::min<int>(r[2], n - 5), seq = r[3], first = r[4];
    auto& buf = frag_[slot];
    int from = 0;
    if (packSeq_[slot] != seq) {
      buf.clear();
      if (first == 0xFF || first > len) { packSeq_[slot] = -1; return; }
      from = first;
    }
    packSeq_[slot] = (seq + 1) & 0xFF;
    buf.insert(buf.end(), r + 5 + from, r + 5 + len);
    size_t i = 0;
    while (i < buf.size() && i + 1 + buf[i] <= buf.size()) {
      if (!buf[i]) { buf.clear(); packSeq_[slot] = -1; return; }
      OnFrame(slot, buf.data() + i + 1, buf[i]);
      i += 1 + buf[i];
    }
    buf.erase(buf.begin(), buf.begin() + long(i));
    return;
  }
  if (n < 3 || (r[0] != 0x80 && r[0] != 0x81) || r[1] >= kSlots) return;
  const int slot = r[1], len = std::min<int>(r[2], n - 3);
  const uint8_t* body = r + 3;
  auto& frag = frag_[slot];
  if (r[0] == 0x81) {
    frag.insert(frag.end(), body, body + len);
    if (!frag.empty() && frag.size() >= size_t(frag[0]) + 1) {
      if (frag[0]) OnFrame(slot, frag.data() + 1, frag[0]);
      frag.clear();
    }
    return;
  }
  frag.clear();
  for (int i = 0; i < len && i + 1 + body[i] <= len; i += 1 + body[i])
    if (body[i]) OnFrame(slot, body + i + 1, body[i]);
}

void Dongle::OnFrame(int slot, const uint8_t* f, int n) {
  auto& c = counters_[slot];
  switch (f[0]) {
    case 'p': c.imu++; break;
    case 'q': case 's': c.light++; break;
    case 'Q': case 'n': case 'V': c.input++; break;
    case 'P':
      if (slot == waitSlot_ && !waitDone_) { waitReply_.assign(f + 1, f + n); waitDone_ = true; }
      break;
    case 0xF0: {   // the radio's own updater
      if (n < 3) break;
      const std::vector<uint8_t> fr(f, f + n);
      if (f[1] == 'X' && n >= 6) {
        std::lock_guard lock(mutex_);
        state_.slots[slot].radio = Rd32(f + 2);
      }
      if (slot == airSlot_ && !airDone_ && char(f[1]) == airSub_ && (!airWant_ || airWant_(fr))) { airReply_ = fr; airDone_ = true; }
      break;
    }
    default: break;
  }
}

// A feature report read through the radio: [P][id] down, the device answers [P][data].
bool Dongle::FeatureRead(int slot, uint8_t* data, size_t size) {
  const uint8_t args[4] = {uint8_t(slot), 2, 'P', data[0]};
  waitSlot_ = slot;
  waitDone_ = false;
  if (!Command(kDown, args, sizeof args, nullptr)) { waitSlot_ = -1; return false; }
  const double until = Now() + 0.5;
  while (!waitDone_ && Now() < until && alive_ && !stop_) ReadPending(5);
  waitSlot_ = -1;
  if (!waitDone_) return false;
  const size_t n = std::min(size - 1, waitReply_.size());
  std::memcpy(data + 1, waitReply_.data(), n);
  return true;
}

void Dongle::Ident(int slot) {
  // our firmware: its 'H' identity, kept by the dongle
  Reply r;
  const uint8_t a = uint8_t(slot);
  if (Command(kIdent, &a, 1, &r) && r.data[0] == 'H' && r.data[1] == 1) {
    char serial[16];
    std::snprintf(serial, sizeof serial, "LHR-%08X", unsigned(Rd32(r.data.data() + 2)));
    std::lock_guard lock(mutex_);
    auto& s = state_.slots[slot];
    if (s.id.serial != serial) { s.id.serial = serial; s.id.source = "firmware"; }
  }
}

void Dongle::Poll(double now) {
  Reply r;
  if (now >= nextLive_) {
    nextLive_ = now + 0.25;
    for (int first = 0; first < kSlots; first += 6) {   // 6 slots per reply
      const uint8_t arg = uint8_t(first);
      if (!Command(kLive, &arg, 1, &r)) continue;
      std::lock_guard lock(mutex_);
      for (int i = first; i < kSlots && i < first + 6; ++i) {
        const uint8_t* e = r.data.data() + (i - first) * 10;
        auto& s = state_.slots[i];
        s.used = e[0] & 1;
        const bool wasActive = s.active;
        // An unpaired slot: nothing there. Firmware before 0x005C kept it active with its old device's key.
        s.active = s.used && (e[0] & 2) != 0;
        s.key = s.used ? (e[0] >> 2) & 7 : 0;
        // Turned on again: it's asked who it is again. Its tries may have run out while it was on before
        // (the driver running, a weak link), and the slot stayed unnamed until the dongle was replugged.
        if (s.active && !wasActive && s.id.serial.empty()) { identTried_[i] = 0; configTried_[i] = 0; configNext_[i] = 0; }
        if (!s.active) { s.radio = 0; radioTries_[size_t(i)] = 0; }   // asked again when it's back
        s.rssiMin = -int(e[4]);  // min/max are magnitudes: the strongest is the smallest
        s.rssiMax = -int(e[3]);
        // Signal strength differs by several dB from channel to channel (the link hops every
        // cycle), so a single reading jumps around: show an average over all channels instead.
        // The dongle's min/max cover every poll since the last read (all channels), the device's
        // value is one reading (from the previous poll).
        if (!s.active) {
          s.rssiDongle = s.rssiDevice = 0;
          rssiAvgD_[i] = rssiAvgT_[i] = 0;
        } else {
          const double d = e[3] && e[4] ? (double(e[3]) + double(e[4])) / 2 : double(e[1]);
          rssiAvgD_[i] = rssiAvgD_[i] ? rssiAvgD_[i] * 0.7 + d * 0.3 : d;
          rssiAvgT_[i] = rssiAvgT_[i] ? rssiAvgT_[i] * 0.8 + double(e[2]) * 0.2 : double(e[2]);
          s.rssiDongle = -int(std::lround(rssiAvgD_[i]));
          s.rssiDevice = -int(std::lround(rssiAvgT_[i]));
        }
        s.msSinceResponse = Rd32(e + 6);
        state_.currentChannel = e[5];
      }
    }
  }
  PollPairedList(now);
  if (now >= nextSlow_) {
    nextSlow_ = now + 1.0;
    {
      const uint8_t keep = 0xFF;   // read only: leaves the adaptive timing as it is
      if (Command(kTiming, &keep, 1, &r) && r.data.size() >= 42) TakeTiming(r.data.data(), now);
    }
    if (Command(kInfo, nullptr, 0, &r) && std::memcmp(r.data.data(), "OHDG", 4) == 0) {
      const uint8_t* d = r.data.data();
      std::lock_guard lock(mutex_);
      state_.firmware = d[4] | d[5] << 8;
      state_.ReadBoardInfo(r.data);
      state_.slotCount = d[60] >= 1 && d[60] <= kSlots ? d[60] : 8;
      state_.watchdog = d[7];
      state_.resetReason = Rd32(d + 12);
      state_.uptimeMs = Rd32(d + 16);
      // Uptime went back: it restarted under our handle (a reset normally re-enumerates it, and the
      // manager makes a new Dongle): its timing mode is back to the default, so restore the pinned one.
      if (lastUptime_ > 2000 && state_.uptimeMs < lastUptime_ - 2000) {   // no u32 wrap near 49 days
        applyPending_ = true;
        applyTries_ = 0;
        nextTiming_ = 0;
        rep_.have = false;   // its counters restarted too
        state_.haveTiming = false;
        probed_ = false;
        antProbe_ = -1;   // its antenna counters restarted too
        antMisses_ = 0;
        for (auto& c : antCounters_) c.have = false;
      }
      lastUptime_ = state_.uptimeMs;
      state_.crashCount = Rd32(d + 28);
      state_.crashType = Rd32(d + 32);
      state_.crashPc = Rd32(d + 36);
    }
    if (state_.firmware >= 0x005A) {
      const uint8_t keep = kKeep;
      if (Command(kCompat, &keep, 1, &r)) {
        std::lock_guard lock(mutex_);
        state_.compat = r.data[0] != 0;
        state_.usbMode = r.data[1];
        state_.slotsLive = r.data[2];
        state_.failsafeWhy = r.data[3];
      }
    }
    for (int first = 0; first < kSlots; first += 6) {   // 6 slots per reply
      const uint8_t arg = uint8_t(first);
      if (!Command(kSlotsCmd, &arg, 1, &r)) continue;
      std::lock_guard lock(mutex_);
      for (int i = first; i < kSlots && i < first + 6; ++i) {
        auto& s = state_.slots[i];
        const uint8_t* e = r.data.data() + (i - first) * 10;
        const std::string id = e[0] ? Hex(e + 2, 8) : std::string();
        if (id != s.pairId) { s.pairId = id; s.id = {}; s.nickname.clear(); s.nameRead = false; identTried_[i] = 0; configTried_[i] = 0; configNext_[i] = 0; }
        if (!id.empty() && s.id.serial.empty())
          for (const auto& [k, v] : known_)
            if (k == id) s.id = v;
      }
      const uint8_t p = r.data[60];
      state_.pairing = p & 1;
      state_.pairTarget = state_.pairing && (p >> 1) ? (p >> 1) - 1 : -1;
      if (!state_.pairing) state_.pairUntil = 0;
    }
    int fwNow = 0;
    { std::lock_guard lock(mutex_); fwNow = state_.firmware; }
    // In step with other dongles (0x0035+): [mode 0 alone / 1 leading / 2 following][rank] .. [20] dongles heard.
    // Only a receiver's radios ask (their page shows it).
    bool receiverRadio = false;
    { std::lock_guard lock(mutex_); receiverRadio = state_.ReceiverRadio(); }
    if (receiverRadio && fwNow >= 0x0035) {
      const uint8_t read = 0;
      if (Command(0x44, &read, 1, &r) && r.data.size() >= 21) {
        std::lock_guard lock(mutex_);
        state_.syncMode = r.data[0];
        state_.syncRank = r.data[1];
        state_.syncPeers = r.data[20];
      }
    }
    if (fwNow >= 0x002C && Command(0x38, nullptr, 0, &r)) {   // the radios it remembers: [n][u32 per slot]
      std::lock_guard lock(mutex_);
      for (int k = 0; k < std::min<int>(r.data[0], kSlots) && 1 + 4 * k + 4 <= 61; ++k) state_.slots[size_t(k)].storedRadio = Rd32(r.data.data() + 1 + 4 * k);
    }
    for (int i = 0; i < kSlots; ++i) {   // each device's radio version, once it's on (answered in OnFrame)
      bool ask = false;
      {
        std::lock_guard lock(mutex_);
        ask = state_.slots[size_t(i)].active && !state_.slots[size_t(i)].radio;
      }
      if (!ask || radioTries_[size_t(i)] >= 5 || now - radioAskT_[size_t(i)] < 3) continue;
      radioAskT_[size_t(i)] = now;
      ++radioTries_[size_t(i)];
      const uint8_t args[4] = {uint8_t(i), 2, 0xF0, 'X'};
      Command(kDown, args, sizeof args, nullptr);
    }
    if (fwNow >= 0x002F) {
      const uint8_t rd[2] = {0, 0};
      if (Command(kHome, rd, 2, &r) && r.status == 0) {
        std::lock_guard lock(mutex_);
        state_.homeMask = uint16_t(r.data[0] | r.data[1] << 8);
        state_.haveHome = true;
      }
    }
    if (Command(kChannels, nullptr, 0, &r)) {
      std::lock_guard lock(mutex_);
      state_.channelMask = uint16_t(r.data[0] | r.data[1] << 8);
      for (int k = 0; k < kHops; ++k) { state_.hopChannel[k] = r.data[2 + k]; state_.hopLoss[k] = r.data[18 + k]; }
      state_.joinsHeard = Rd32(r.data.data() + 34);
      state_.netBase = Rd32(r.data.data() + 38);
      const uint16_t homeNow = state_.haveHome ? state_.homeMask : 0xFFFFu;
      int autoDropNow = 0;
      for (int k = 0; k < kHops; ++k)
        if (((homeNow >> k) & 1) && !((state_.channelMask >> k) & 1)) ++autoDropNow;
      state_.hopAutoDropNow = autoDropNow;
      bool anyActive = false;
      for (const auto& s : state_.slots) anyActive |= s.active;
      if (anyActive) {
        chHistory_.push_back({state_.channelMask, state_.hopLoss});
        while (chHistory_.size() > 60) chHistory_.pop_front();
        state_.hopLossSamples = int(chHistory_.size());
        for (int k = 0; k < kHops; ++k) {
          uint32_t sum = 0;
          uint16_t cnt = 0;
          uint8_t peak = 0;
          for (const auto& sample : chHistory_) {
            if (!((sample.mask >> k) & 1)) continue;
            sum += sample.loss[size_t(k)];
            if (sample.loss[size_t(k)] > peak) peak = sample.loss[size_t(k)];
            ++cnt;
          }
          state_.hopLossCount[size_t(k)] = cnt;
          state_.hopLossAvg[size_t(k)] = cnt ? float(sum) / float(cnt) : 0.f;
          state_.hopLossPeak[size_t(k)] = peak;

          const bool inHomeNow = ((homeNow >> k) & 1) != 0;
          const bool wasInHome = havePrevChannelMask_ && (((prevHomeMask_ >> k) & 1) != 0);
          const bool onNow = ((state_.channelMask >> k) & 1) != 0;
          const bool wasOn = havePrevChannelMask_ && (((prevChannelMask_ >> k) & 1) != 0);
          if (inHomeNow && !onNow) {
            if (state_.hopAutoDropSec[size_t(k)] < 0xFFFFu) ++state_.hopAutoDropSec[size_t(k)];
            if (wasInHome && wasOn) {
              if (state_.hopAutoDropCount[size_t(k)] < 0xFFFFu) ++state_.hopAutoDropCount[size_t(k)];
              ++state_.hopAutoDropTotalEvents;
            }
          }
        }
        if (diagActive_) {
          ++diagLossTicks_;
          state_.diag.lossTicks = diagLossTicks_;
          for (int k = 0; k < kHops; ++k) {
            const bool inHomeNow = ((homeNow >> k) & 1) != 0;
            const bool wasInHome = havePrevChannelMask_ && (((prevHomeMask_ >> k) & 1) != 0);
            const bool onNow = ((state_.channelMask >> k) & 1) != 0;
            const bool wasOn = havePrevChannelMask_ && (((prevChannelMask_ >> k) & 1) != 0);
            if (onNow) {
              diagLossSum_[size_t(k)] += state_.hopLoss[size_t(k)];
              if (diagLossCount_[size_t(k)] < 0xFFFFu) ++diagLossCount_[size_t(k)];
              if (state_.hopLoss[size_t(k)] > diagLossPeak_[size_t(k)]) diagLossPeak_[size_t(k)] = state_.hopLoss[size_t(k)];
            }
            if (inHomeNow && !onNow) {
              if (diagAutoDropSec_[size_t(k)] < 0xFFFFu) ++diagAutoDropSec_[size_t(k)];
              if (wasInHome && wasOn && diagAutoDropCount_[size_t(k)] < 0xFFFFu) ++diagAutoDropCount_[size_t(k)];
            }
            state_.diag.lossCount[size_t(k)] = diagLossCount_[size_t(k)];
            state_.diag.lossAvg[size_t(k)] =
                diagLossCount_[size_t(k)] ? float(diagLossSum_[size_t(k)]) / float(diagLossCount_[size_t(k)]) : 0.f;
            state_.diag.lossPeak[size_t(k)] = diagLossPeak_[size_t(k)];
            state_.diag.autoDropCount[size_t(k)] = diagAutoDropCount_[size_t(k)];
            state_.diag.autoDropSec[size_t(k)] = diagAutoDropSec_[size_t(k)];
          }
        }
        prevChannelMask_ = state_.channelMask;
        prevHomeMask_ = homeNow;
        havePrevChannelMask_ = true;
      } else {
        havePrevChannelMask_ = false;
      }
    }
    if (fwNow >= 0x0034) {
      const uint8_t rd[4] = {0, 0, 0, 0};
      if (Command(kHopTuning, rd, 4, &r) && r.status == 0) {
        std::lock_guard lock(mutex_);
        state_.hopTuning.badPct = r.data[0];
        state_.hopTuning.minOn = r.data[1];
        state_.hopTuning.everywherePct = r.data[2];
        state_.hopTuning.lowerQuartile = (r.data[3] & 1u) != 0;
        state_.hopTuning.lockManual = (r.data[3] & 2u) != 0;
        state_.haveHopTuning = true;
      }
    }
    if (fwNow >= 0x0051) {
      const uint8_t rd = 0xFF;
      if (Command(0x4A, &rd, 1, &r) && r.status == 0) {
        std::lock_guard lock(mutex_);
        state_.lowLatency = r.data[0] != 0;
        for (int k = 0; k < kSlots; ++k) state_.latencyRadio[k] = r.data[1 + k];
        state_.haveLatency = true;
      }
    }
    bool dcdc = false;
    if (fwNow >= 0x0052) {
      const uint8_t rd = 0xFF;
      if (Command(0x4B, &rd, 1, &r) && r.status == 0) {
        std::lock_guard lock(mutex_);
        state_.testFlags = r.data[0];
        for (int k = 0; k < kSlots; ++k) state_.testRadio[k] = r.data[1 + k];
        state_.haveTesting = true;
        // the switches each radio takes follow (0xFF: not known yet). A real mask is never 0: a dongle with
        // zeros there (upstream 0x0056, USB counters) has no DC/DC switch.
        bool masks = false;
        for (int k = 0; k < kSlots; ++k) masks |= r.data[1 + kSlots + k] != 0;
        state_.haveDcdc = dcdc = fwNow >= 0x0058 && masks;
        if (state_.haveDcdc)
          for (int k = 0; k < kSlots; ++k) state_.testMask[k] = r.data[1 + kSlots + k];
      }
    }
    if (dcdc) {                                              // each slot's own converter setting (0x4C)
      const uint8_t rd = 0xFF;
      if (Command(0x4C, &rd, 1, &r) && r.status == 0) {
        std::lock_guard lock(mutex_);
        for (int k = 0; k < kSlots; ++k) state_.testDcdc[k] = r.data[k] <= 2 ? r.data[k] : 0;
      }
    }
    if (!probed_) ProbeFeatures();
    PollAntenna(now);
    const uint8_t keep = 0xFF;
    if (Command(kLink, &keep, 1, &r)) { std::lock_guard lock(mutex_); state_.linkOn = r.data[0]; }
    // names, kept on the dongle (0x0025+): every paired slot's, once a second
    bool names = false;
    { std::lock_guard lock(mutex_); names = state_.firmware >= 0x0025; state_.names = names; }
    for (int i = 0; names && i < kSlots; ++i) {
      { std::lock_guard lock(mutex_); if (state_.slots[i].pairId.empty()) continue; }
      const uint8_t a = uint8_t(i);
      if (!Command(kGetName, &a, 1, &r) || r.status != 0) continue;
      const size_t n = std::min<size_t>(r.data[0], kNameMax);
      std::lock_guard lock(mutex_);
      state_.slots[i].nickname.assign(reinterpret_cast<const char*>(r.data.data() + 1), n);
      state_.slots[i].nameRead = true;
    }
    // identities: 'H' from our firmware, tried a few times per slot as it joins
    for (int i = 0; i < kSlots; ++i) {
      bool want;
      {
        std::lock_guard lock(mutex_);
        const auto& s = state_.slots[i];
        want = s.active && s.id.serial.empty() && identTried_[i] < 3;
      }
      if (want) { identTried_[i]++; Ident(i); }
      // No 'H' (HTC's and Valve's main firmware don't send it): read the device's config for its
      // serial and model, unless the driver is running (it names devices and reads them itself).
      bool read;
      {
        std::lock_guard lock(mutex_);
        const auto& s = state_.slots[i];
        read = autoIdentify_ && s.active && s.id.serial.empty() && identTried_[i] >= 1 && configTried_[i] < 3 &&
               now >= configNext_[i];
      }
      if (read) {
        configTried_[i]++;
        configNext_[i] = now + 10;
        Identify(i, nullptr);
      }
    }
    // totals for the header
    std::lock_guard lock(mutex_);
    state_.joined = state_.paired = 0;
    state_.kBytesPerSec = 0;
    for (const auto& s : state_.slots) {
      state_.paired += s.used;
      state_.joined += s.active;
      if (s.active) state_.kBytesPerSec += s.kBytesPerSec;
    }
  }
  PollTiming(now);
  PollRepeater(now);
  if (now >= nextStats_) {  // every paired slot's counters once a second, all together
    nextStats_ = now + 1.0;
    for (int slot = 0; slot < kSlots; ++slot) {
      bool used;
      { std::lock_guard lock(mutex_); used = state_.slots[slot].used; }
      if (used) PollStats(slot, now);
    }
  }
}

void Dongle::PollStats(int slot, double now) {
  Reply r, c;
  const uint8_t a = uint8_t(slot);
  if (!Command(kStats, &a, 1, &r)) return;
  const bool codec = Command(kCodec, &a, 1, &c);
  uint32_t v[15];
  std::memcpy(v, r.data.data(), sizeof v);
  auto& k = counters_[slot];
  std::lock_guard lock(mutex_);
  auto& s = state_.slots[slot];
  if (k.have && now > k.t) {
    const double dt = now - k.t;
    const auto rate = [&](int i) { return double(v[i] - k.v[i]) / dt; };
    s.pollsPerSec = rate(0);
    const uint32_t polls = v[0] - k.v[0], ok = v[1] - k.v[1];
    s.lossPercent = polls ? 100.0 * (1.0 - double(std::min(ok, polls)) / polls) : -1;
    s.crcPerSec = rate(2);
    s.timeoutsPerSec = rate(3);
    s.dupPerSec = rate(4);
    s.framesPerSec = rate(5);
    s.kBytesPerSec = rate(6) / 1000;
    s.dropsPerSec = rate(7);
    s.resendsPerSec = rate(9);
    if (codec) {
      s.airKBytesPerSec = double(Rd32(c.data.data()) - k.air) / dt / 1000;
      s.deviceDropsPerSec = double(uint16_t(Rd32(c.data.data() + 12) - k.devDrops)) / dt;
      s.deviceReplyDropsPerSec = double(uint16_t(Rd32(c.data.data() + 16) - k.devReplyDrops)) / dt;
    }
    s.imuHz = double(k.imu - k.imu0) / dt;
    s.lightPerSec = double(k.light - k.light0) / dt;
    s.inputPerSec = double(k.input - k.input0) / dt;
    if (!s.active) s.pollsPerSec = s.framesPerSec = s.kBytesPerSec = s.airKBytesPerSec = s.imuHz = s.lightPerSec = 0;
    Push(s.lossHistory, s.active ? float(std::max(0.0, s.lossPercent)) : 0.f);
    Push(s.rssiHistory, s.active ? float(s.rssiDongle) : -100.f);
    Push(s.kbpsHistory, float(s.kBytesPerSec));
  }
  s.deviceMissed = int(v[12]);
  s.deviceCrc = int(v[13]);
  s.frames = v[5];
  s.drops = v[7];
  k.have = true;
  k.t = now;
  std::memcpy(k.v, v, sizeof v);
  if (codec) {
    k.air = Rd32(c.data.data());
    k.devDrops = uint16_t(Rd32(c.data.data() + 12));
    k.devReplyDrops = uint16_t(Rd32(c.data.data() + 16));
  }
  k.imu0 = k.imu; k.light0 = k.light; k.input0 = k.input;
}

// ---- timing mode (0x2D) and repeaters (0x3C-0x3F) ----
// 0x2D is read with the other slow reads every second, and every 0.5 s for up to 10 s after this app set a
// mode. A pinned mode is written once at connect / after a reset (never to a dongle in the repeater role).
// Commands go through Command() (seq 128..255); a failed read is tried again at its next time.

void Dongle::Note(const std::string& text, bool error) {
  std::lock_guard lock(mutex_);
  state_.timingNote = text;
  state_.timingNoteError = error;
  state_.timingNotes++;
}

bool Dongle::ReadTiming(uint8_t mode, double now) {
  Reply r;
  if (!Command(kTiming, &mode, 1, &r)) return false;
  TakeTiming(r.data.data(), now);
  return true;
}

// A 0x2D reply: the link timing, answer sizing, and (firmware with timing modes) the mode.
void Dongle::TakeTiming(const uint8_t* d, double now) {
  std::lock_guard lock(mutex_);
  state_.haveTiming = true;
  state_.timingTime = now;
  state_.cycleUs = Rd32(d);
  state_.slotUs = Rd32(d + 4);
  state_.exAvgUs = Rd32(d + 12);
  state_.exMaxUs = Rd32(d + 16);
  state_.answerBytes = d[21];
  const bool sizing = state_.firmware >= 0x0028;
  state_.normalAnswerBytes = sizing ? d[32] : 0;
  state_.saturationPercent = sizing ? d[30] : -1;
  state_.largeAnswers = sizing && d[31];
  for (int i = 0; i < kSlots; ++i) state_.slots[i].saturationPercent = sizing ? d[34 + i] : -1;
  if (!state_.extras) return;
  state_.modeRequested = d[20];
  state_.modeNow = d[44];
  // confirmed; or someone else (another tool) has asked for another mode since
  if (state_.modeTarget >= 0 && (state_.modeNow == state_.modeTarget || state_.modeRequested != state_.modeTarget)) state_.modeTarget = -1;
}

// Firmware without timing modes and repeaters answers 0x3F with status 1 (unknown command).
// Antenna diversity (0x70 / 0x71, boards with an antenna switch; elsewhere 0x70 is an unknown command, status 1).
// Asked once after connect or a restart; with a switch, the mode and every paired slot's page once a second.
void Dongle::PollAntenna(double now) {
  if (antProbe_ == 0) return;
  Reply r;
  const uint8_t read[2] = {0, 0};   // set nothing: only reads
  if (!Command(0x70, read, sizeof read, &r)) {
    if (r.status > 0) {             // answered: no switch on this board
      antProbe_ = 0;
      std::lock_guard lock(mutex_);
      state_.haveAntenna = false;
    }
    else if (antProbe_ < 0 && ++antMisses_ >= 5) antProbe_ = 0;   // never answers: stop asking (300 ms each)
    return;                          // no answer: ask again next second
  }
  antMisses_ = 0;
  antProbe_ = r.data[0] == 1 ? 1 : 0;
  {
    std::lock_guard lock(mutex_);
    state_.haveAntenna = antProbe_ == 1;
    state_.antMode = r.data[1];
    state_.antNow = r.data[9];
  }
  if (antProbe_ != 1) return;
  for (int slot = 0; slot < kSlots; ++slot) {
    bool active;
    {
      std::lock_guard lock(mutex_);
      if (slot >= state_.slotCount) break;
      active = state_.slots[size_t(slot)].active;
    }
    auto& c = antCounters_[size_t(slot)];
    if (!active) {
      c.have = false;
      std::lock_guard lock(mutex_);
      auto& s = state_.slots[size_t(slot)];
      s.antPref = -1;
      s.ant = {};
      s.antRetryPercent = -1;
      continue;
    }
    const uint8_t page[2] = {uint8_t(slot), 0};
    if (!Command(0x71, page, sizeof page, &r)) continue;
    const uint8_t* d = r.data.data();
    const auto u16 = [d](int at) { return int(d[at] | d[at + 1] << 8); };
    const uint32_t polls[2] = {Rd32(d + 6), Rd32(d + 14)};
    std::lock_guard lock(mutex_);
    auto& s = state_.slots[size_t(slot)];
    s.antPref = d[1] <= 1 ? d[1] : -1;
    for (int k = 0; k < 2; ++k) {
      auto& side = s.ant[size_t(k)];
      const int dbm16 = u16(22 + 2 * k);
      const int samples = d[26 + k];
      side.rssi = dbm16 && samples ? -int(std::lround(dbm16 / 16.0)) : 0;
      side.lossPercent = samples || polls[k] ? u16(30 + 2 * k) * 100.0 / 4096.0 : -1;
      if (c.have && now > c.t) side.pollsPerSec = (polls[k] - c.polls[k]) / (now - c.t);
    }
    s.antSwitches = u16(34);
    const uint32_t retries = Rd32(d + 36), answered = Rd32(d + 40);
    s.antRetryPercent = retries ? 100.0 * answered / retries : -1;
    c.have = true;
    c.t = now;
    c.polls[0] = polls[0];
    c.polls[1] = polls[1];
  }
}

void Dongle::SetAntennaMode(int mode, Done done) {
  if (mode < 0 || mode > 2) { if (done) done(false, "unknown antenna mode"); return; }
  const char* what = mode == 0 ? "Antennas: automatic" : mode == 1 ? "Antenna A only" : "Antenna B only";
  if (fake_) {
    { std::lock_guard lock(mutex_); state_.antMode = mode; }
    if (done) done(true, what);
    return;
  }
  Queue([=, this] {
    const uint8_t a[3] = {1, 0, uint8_t(mode)};   // set bit 0: the mode only
    Reply r;
    if (!Command(0x70, a, sizeof a, &r) || r.data[0] != 1) { if (done) done(false, "this dongle has no antenna switch"); return; }
    {
      std::lock_guard lock(mutex_);
      state_.antMode = r.data[1];
      state_.antNow = r.data[9];
    }
    if (done) done(true, what);
  });
}

void Dongle::ProbeFeatures() {
  Reply r;
  Command(kRole, &kKeep, 1, &r);
  if (r.status < 0) return;   // no answer: ask again next time
  probed_ = true;
  std::lock_guard lock(mutex_);
  state_.extras = r.status == 0;
}

void Dongle::PollTiming(double now) {
  bool extras, haveRole, repeater;
  {
    std::lock_guard lock(mutex_);
    extras = state_.extras;
    haveRole = state_.haveRole;
    repeater = state_.haveRole && (state_.role == 1 || state_.roleRunning == 1);
  }
  if (!extras) return;
  if (now < confirmUntil_ && now >= nextTiming_) {   // after a mode change: every 0.5 s until it's in effect
    nextTiming_ = now + 0.5;
    if (ReadTiming(kKeep, now)) {
      std::lock_guard lock(mutex_);
      if (state_.modeTarget < 0) confirmUntil_ = 0;
    }
  }
  // Connected, or back from a reset: the dongle runs mode 3; write the pinned mode once. A mode set later by
  // another tool is left alone. A repeater follows its main's cycle: the pin waits until it's a normal dongle
  // again (and for the first role read).
  if (repeater) {
    applyTries_ = 0;
    wasRepeater_ = true;
  } else if (wasRepeater_ && haveRole) {
    wasRepeater_ = false;
    applyPending_ = true;
  }
  if (!applyPending_ || keepMode_ == -2 || !haveRole || repeater) return;
  const int keep = keepMode_;
  if (!TimingModeOffered(keep)) { applyPending_ = false; return; }
  const std::string who = ShortSerial(serial_);
  if (ReadTiming(uint8_t(keep), now)) {   // (the reply's mode in effect is still the one before)
    applyPending_ = false;
    bool changed;
    {
      std::lock_guard lock(mutex_);
      changed = state_.modeNow != keep;
      state_.modeTarget = changed ? keep : -1;
    }
    confirmUntil_ = now + 10;
    nextTiming_ = now + 0.5;
    if (changed) Note(who + ": pinned mode " + std::to_string(keep) + " restored", false);
  } else if (++applyTries_ >= 3) {
    applyPending_ = false;
    Note(who + ": pinned mode not restored. No answer from dongle.", true);
  }
}

// Every second: 0x3F (role), then on a main 0x3E pages 0 and 1, on a repeater 0x3D pages 0 and 1. Totals only.
void Dongle::PollRepeater(double now) {
  bool fw;
  { std::lock_guard lock(mutex_); fw = state_.extras; }
  if (!fw || now < nextRepeater_) return;
  nextRepeater_ = now + 1.0;
  Reply r;
  if (!Command(kRole, &kKeep, 1, &r)) return;
  const int role = r.data[0], running = r.data[11];
  {
    std::lock_guard lock(mutex_);
    state_.haveRole = true;
    state_.autoRepeater = role == 0 && running == 1;
    state_.role = state_.autoRepeater ? 1 : role;   // the UI treats it as the repeater it is now
    state_.roleRunning = running;
    if (!state_.autoRepeater) {   // (one on its own: its main and id come with 0x3D)
      state_.satId = r.data[1] < kMaxRepeaters ? r.data[1] : 0;   // the UI shifts by it
      state_.mainBase = Rd32(r.data.data() + 2);
    }
    state_.netBase = Rd32(r.data.data() + 6);
    state_.satMask = r.data[10];
    state_.repeaterEnabled = r.data[12] != 0;
    state_.ledAlwaysOn = state_.firmware >= 0x0059 && r.data[13] != 0;
  }
  RepCounters c;
  c.t = now;
  c.running = running;
  // no rates over a role change: the other role's counters aren't these
  const double dt = rep_.have && rep_.running == running ? now - rep_.t : 0;
  const auto rate = [&](uint32_t a, uint32_t b) { return dt > 0 ? double(a - b) / dt : 0.0; };
  if (running == 0) {   // a main: what its repeaters bring
    const uint8_t p0[2] = {0, 0}, p1[2] = {1, 0}, p2[2] = {1, 4};
    Reply a, b0, b1;
    if (!Command(kRelayStats, p0, 2, &a) || !Command(kRelayStats, p1, 2, &b0) || !Command(kRelayStats, p2, 2, &b1)) return;
    for (int k = 0; k < kMaxRepeaters; ++k)
      for (int j = 0; j < 3; ++j) c.sat[k][j] = Rd32(a.data.data() + 1 + 16 * k + 4 * j);   // asked, SREPs, taken
    const auto entry = [&](int i) { return (i < 6 ? b0 : b1).data.data() + 1 + 9 * (i < 6 ? i : i - 4); };   // 0-5, 4-9
    for (int i = 0; i < kSlots; ++i) {
      const uint8_t* e = entry(i);
      for (int j = 0; j < 2; ++j) c.slot[i][j] = Rd32(e + 4 * j);   // relayed, taken
    }
    Reply z;
    const bool fw32 = a.data[38] != 0 || a.data[52] != 0 || a.data[53] != 0;   // (older firmware leaves these 0)
    const uint8_t p3[2] = {2, 0};
    const bool haveAuto = (a.data[38] & 3) && Command(kRelayStats, p3, 2, &z);
    std::lock_guard lock(mutex_);
    state_.reserveUs = a.data[34] | a.data[35] << 8;
    state_.relaying = a.data[36] == 1;
    state_.uselessFor = fw32 ? a.data[37] : 0;
    state_.autoMask = a.data[38] & 3;
    state_.autoSeen = uint8_t((state_.autoSeen | state_.autoMask) & ~(state_.satMask & ~state_.autoMask));
    for (int k = 0; k < kMaxRepeaters; ++k) {
      auto& x = state_.autoReps[k];
      if (!(state_.autoMask >> k & 1)) { x = {}; continue; }
      x.heardRssi = fw32 && a.data[52 + k] ? -int(a.data[52 + k]) : 0;
      if (!haveAuto) continue;
      const uint8_t* e = z.data.data() + 1 + 20 * k;   // base, id x8, board, fw x2, -dBm of the main, LED state, ...
      char b[9];
      std::snprintf(b, sizeof b, "%08X", unsigned(Rd32(e + 4)));
      x.serial = Rd32(e + 4) ? b : "";
      x.board = e[12]; x.firmware = e[13] | e[14] << 8; x.state = e[16]; x.hearsMainRssi = e[15] ? -int(e[15]) : 0;
    }
    for (int k = 0; k < kMaxRepeaters; ++k) {
      auto& s = state_.relaySats[k];
      s.msSinceSrep = Rd32(a.data.data() + 1 + 16 * k + 12);
      s.asksPerSec = rate(c.sat[k][0], rep_.sat[k][0]);
      s.srepsPerSec = rate(c.sat[k][1], rep_.sat[k][1]);
      s.acceptedPerSec = rate(c.sat[k][2], rep_.sat[k][2]);
    }
    for (int i = 0; i < kSlots; ++i) {
      const uint8_t rssi = entry(i)[8];
      state_.relaySatRssi[i] = rssi ? -int(rssi) : 0;
      state_.relayRelayedPerSec[i] = rate(c.slot[i][0], rep_.slot[i][0]);
      state_.relayAcceptedPerSec[i] = rate(c.slot[i][1], rep_.slot[i][1]);
    }
  } else {              // a repeater on USB: its own view
    const uint8_t p0 = 0, p1 = 1;
    Reply a, b;
    if (!Command(kSatStatus, &p0, 1, &a) || !Command(kSatStatus, &p1, 1, &b)) return;
    const uint8_t* d = a.data.data();
    c.me[0] = Rd32(d + 4); c.me[1] = Rd32(d + 8); c.me[2] = Rd32(d + 12);
    for (int i = 0; i < kSlots; ++i) c.heard[i] = Rd32(b.data.data() + 1 + 4 * i);
    std::lock_guard lock(mutex_);
    state_.satSynced = d[1];
    state_.satState = state_.firmware >= 0x0032 ? d[30] : -1;
    if (Rd32(d + 17)) { state_.mainBase = Rd32(d + 17); state_.satId = d[2] < kMaxRepeaters ? d[2] : 0; }   // the main it chose itself
    state_.satChannel = d[3];
    state_.satMainRssi = d[16] ? -int(d[16]) : 0;
    for (int i = 0; i < kSlots; ++i) state_.satHeardRssi[i] = b.data[41 + i] ? -int(b.data[41 + i]) : 0;
    state_.satCyclesPerSec = rate(c.me[0], rep_.me[0]);
    state_.satNeedsPerSec = rate(c.me[1], rep_.me[1]);
    state_.satSrepsPerSec = rate(c.me[2], rep_.me[2]);
    for (int i = 0; i < kSlots; ++i) state_.satHeardPerSec[i] = rate(c.heard[i], rep_.heard[i]);
  }
  c.have = true;
  rep_ = c;
}

void Dongle::SetRole(int role, int satId, uint32_t mainBase, Done done) {
  Queue([=, this] {
    uint8_t a[6] = {uint8_t(role), uint8_t(satId)};
    std::memcpy(a + 2, &mainBase, 4);
    Reply r;
    if (!Command(kRole, a, sizeof a, &r)) { if (done) done(false, "the dongle refused the role"); return; }
    {
      std::lock_guard lock(mutex_);
      state_.role = r.data[0];
      state_.satId = r.data[1] < kMaxRepeaters ? r.data[1] : 0;
      state_.mainBase = Rd32(r.data.data() + 2);
    }
    rep_.have = false;
    nextRepeater_ = 0;
    if (done) done(true, role ? "Now a repeater (id " + std::to_string(satId) + ")" : "Back to a normal dongle");
  });
}

std::vector<uint8_t> Dongle::RepeaterCommand(int satId, const std::vector<uint8_t>& inner, double timeout) {
  uint8_t args[61] = {uint8_t(satId), uint8_t(inner.size())};
  if (inner.size() > 58) return {};
  std::memcpy(args + 2, inner.data(), inner.size());
  Reply r;
  if (!Command(0x43, args, 2 + inner.size(), &r)) return {};
  const uint8_t seq = r.data[1];
  const double until = Now() + timeout;
  const uint8_t read = 0xFF;
  while (Now() < until && alive_ && !stop_) {
    ReadPending(3);
    if (Command(0x43, &read, 1, &r) && r.data[0] == 2 && r.data[1] == seq) {
      const int n = r.data[2];
      std::vector<uint8_t> out(r.data.begin() + 3, r.data.begin() + 3 + std::min(n, 58));
      if (n > 58) {   // the rest: a second read from byte 58 (one read carries 58)
        const uint8_t more[2] = {0xFF, 58};
        if (!Command(0x43, more, 2, &r) || r.data[1] != seq) return {};
        out.insert(out.end(), r.data.begin() + 3, r.data.begin() + 3 + std::min(n - 58, 58));
      }
      return out;
    }
  }
  return {};
}

void Dongle::RepeaterBankUpdate(int satId, std::function<std::vector<uint8_t>(int, bool, int)> image,
                                std::function<void(float)> progress, Done done) {
  Queue([=, this] {
    auto fail = [&](const std::string& why) { if (done) done(false, why); };
    // its info: board [3+57], softdevice build [3+6], running bank [3+59]
    auto info = RepeaterCommand(satId, {0x01, 0x80}, 3);
    if (info.size() < 3 + 60 || info[2] != 0 || std::memcmp(info.data() + 3, "OHDG", 4) != 0) return fail(TR("the repeater didn't answer (update its firmware by cable once)"));
    std::vector<uint8_t> img = image(info[3 + 57], info[3 + 6] != 0, info[3 + 59]);
    if (img.size() < 1024) return fail("its firmware is missing next to the app");
    img.resize((img.size() + 3) & ~size_t(3), 0xFF);
    const uint32_t size = uint32_t(img.size()), crc = lh::dongle_bank::Crc32(img);
    std::vector<uint8_t> begin = {lh::dongle_bank::kBegin, 0x81};
    for (int b = 0; b < 4; ++b) begin.push_back(uint8_t(size >> (8 * b)));
    for (int b = 0; b < 4; ++b) begin.push_back(uint8_t(crc >> (8 * b)));
    // it erases first, its radio stopped for seconds: it comes back and answers then
    auto r = RepeaterCommand(satId, begin, 30);
    if (r.size() < 3 || r[2] != 0) return fail("the repeater didn't start the update");
    constexpr uint32_t kChunk = 48;   // [0x41][seq][offset u32][n][n bytes] fits a relayed command
    for (uint32_t off = 0; off < size; off += kChunk) {
      const uint8_t n = uint8_t(std::min(kChunk, size - off));
      std::vector<uint8_t> w = {lh::dongle_bank::kWrite, uint8_t(0x80 | (off / kChunk & 0x7F))};
      for (int b = 0; b < 4; ++b) w.push_back(uint8_t(off >> (8 * b)));
      w.push_back(n);
      w.insert(w.end(), img.begin() + off, img.begin() + off + n);
      bool ok = false;
      for (int attempt = 0; attempt < 5 && !ok; ++attempt) {   // the same bytes again: harmless
        r = RepeaterCommand(satId, w, 2);
        ok = r.size() >= 3 && r[2] == 0;
      }
      if (!ok) return fail("sending failed at byte " + std::to_string(off) + " (weak signal?); it keeps its firmware");
      if (progress) progress(float(off + n) / float(size));
    }
    r = RepeaterCommand(satId, {lh::dongle_bank::kCommit, 0x82}, 5);
    if (r.size() < 3 || r[2] != 0) return fail(TR("the new firmware didn't check out; it keeps its firmware"));
    if (done) done(true, TR("Done: the repeater restarts with the new firmware"));
  });
}

void Dongle::SetRepeaterMode(bool on, Done done) {
  Queue([=, this] {
    const uint8_t a = on ? 1 : 0;
    Reply r;
    if (!Command(0x31, &a, 1, &r)) { if (done) done(false, "the dongle refused it (update its firmware)"); return; }
    {
      std::lock_guard lock(mutex_);
      state_.repeaterEnabled = r.data[0] != 0;
      nextRepeater_ = 0;   // its role again at once
    }
    if (done) done(true, on ? "Repeater mode on" : "Repeater mode off");
  });
}

void Dongle::SetLedAlwaysOn(bool on, Done done) {
  if (fake_) {
    { std::lock_guard lock(mutex_); state_.ledAlwaysOn = on; }
    if (done) done(true, on ? "LED always on" : "LED auto-dim after 60 s");
    return;
  }
  Queue([=, this] {
    const uint8_t a = on ? 1 : 0;
    Reply r;
    if (!Command(0x4D, &a, 1, &r)) { if (done) done(false, "the dongle refused it (update its firmware)"); return; }
    {
      std::lock_guard lock(mutex_);
      state_.ledAlwaysOn = r.data[0] != 0;
    }
    if (done) done(true, on ? "LED always on" : "LED auto-dim after 60 s");
  });
}

void Dongle::SetLowLatency(bool on, Done done) {
  if (fake_) {
    { std::lock_guard lock(mutex_); state_.lowLatency = on; }
    if (done) done(true, "Saved");
    return;
  }
  Queue([=, this] {
    const uint8_t a = on ? 1 : 0;
    Reply r;
    if (!Command(0x4A, &a, 1, &r) || r.status != 0) { if (done) done(false, "the dongle refused it (update its firmware)"); return; }
    { std::lock_guard lock(mutex_); state_.lowLatency = r.data[0] != 0; }
    if (done) done(true, "Saved");
  });
}

void Dongle::SetTestFlags(uint8_t flags, Done done) {
  if (fake_) {
    { std::lock_guard lock(mutex_); state_.testFlags = flags; }
    if (done) done(true, "Applied");
    return;
  }
  Queue([=, this] {
    Reply r;
    if (!Command(0x4B, &flags, 1, &r) || r.status != 0) { if (done) done(false, "the dongle refused it (update its firmware)"); return; }
    { std::lock_guard lock(mutex_); state_.testFlags = r.data[0]; }
    if (done) done(true, "Applied");
  });
}

void Dongle::SetRepeaters(uint8_t mask, bool save, Done done) {
  Queue([=, this] {
    Reply r;
    const uint8_t a[2] = {mask, uint8_t(save ? 1 : 0)};
    if (!Command(kRepeaters, a, 2, &r)) { if (done) done(false, "the dongle refused"); return; }
    { std::lock_guard lock(mutex_); state_.satMask = r.data[0]; }
    nextRepeater_ = 0;
    if (done) done(true, mask ? "Repeater use on" : "Repeater use off");
  });
}

void Dongle::Run() {
  if (!OpenControl()) {
    std::lock_guard lock(mutex_);
    state_.error = "can't open it (in use, or no permission: see the udev rule in the README)";
    alive_ = false;
    return;
  }
  { std::lock_guard lock(mutex_); state_.open = true; }
  while (!stop_ && alive_) {
    std::function<void()> action;
    {
      std::lock_guard lock(mutex_);
      if (!actions_.empty()) { action = std::move(actions_.front()); actions_.pop_front(); }
    }
    if (action) action();
    const double now = Now();
    Poll(now);
    PollDiag(now);
    if (nextStreamToOpen_ < kInterfaces && !stop_) OpenNextStream();
    ReadPending(5);
  }
  if (diagActive_) FinishDiag(Now());
  Close();
  std::lock_guard lock(mutex_);
  state_.open = false;
}

// ---- actions ----

void Dongle::Pair(int seconds, int slot, Done done, bool replace) {
  Queue([=, this] {
    const uint8_t a[4] = {uint8_t(std::clamp(seconds, 0, 255)), uint8_t(slot >= 0 && slot < kSlots ? slot + 1 : 0), 0,
                          uint8_t(replace ? 1 : 0)};
    Reply r;
    const bool ok = Command(kPair, a, sizeof a, &r);
    if (ok) {
      std::lock_guard lock(mutex_);
      state_.pairing = seconds > 0;
      state_.pairTarget = seconds > 0 && slot >= 0 && state_.firmware >= 4 ? slot : -1;
      state_.pairUntil = seconds > 0 ? Now() + seconds : 0;
    }
    if (done) {
      if (!ok) done(false, TR("the dongle didn't answer"));
      else if (slot >= 0 && state_.firmware < 4) done(true, "Pairing (this dongle firmware pairs into the first free slot: update it to choose)");
      else done(true, slot >= 0 ? "Pairing into slot " + std::to_string(slot) : "Pairing into the first free slot");
    }
  });
}

void Dongle::StopPairing(Done done) {
  Queue([=, this] {
    const uint8_t a[2] = {0, 0};
    const bool ok = Command(kPair, a, 2, nullptr);
    if (ok) { std::lock_guard lock(mutex_); state_.pairing = false; state_.pairUntil = 0; }
    if (done) done(ok, ok ? TR("Pairing stopped") : TR("the dongle didn't answer"));
  });
}

void Dongle::PollPairedList(double now) {
  int fw;
  { std::lock_guard lock(mutex_); fw = state_.firmware; }
  if (fw < 0x003B || now < nextList_) return;
  nextList_ = now + (wantList_.exchange(false) ? 2.0 : 15.0);
  std::vector<PairedDevice> list;
  int max = 0, count = -1;
  Reply r;
  for (int i = 0; i < 64 && (count < 0 || int(list.size()) < count); ++i) {
    const uint8_t arg = uint8_t(i);
    if (!Command(kListEntry, &arg, 1, &r) || r.status != 0) return;   // a half list: shown next time
    const uint8_t* d = r.data.data();
    max = d[0]; count = d[1];
    if (i >= max) break;
    if (!d[2]) continue;
    PairedDevice p;
    p.index = i; p.slot = d[3] < kSlots ? d[3] : -1; p.on = d[4] != 0;
    p.pairId = Hex(d + 5, 8); p.radio = Rd32(d + 13);
    p.name.assign(reinterpret_cast<const char*>(d + 18), std::min<size_t>(d[17], 43));
    list.push_back(std::move(p));
  }
  std::lock_guard lock(mutex_);
  state_.pairList = true; state_.pairMax = max; state_.pairedList = std::move(list);
}

void Dongle::ForgetPaired(int index, Done done) {
  Queue([=, this] {
    const uint8_t a = uint8_t(index);
    Reply r;
    const bool ok = Command(kForgetEntry, &a, 1, &r) && r.status == 0;
    nextList_ = 0; nextLive_ = 0;
    if (done) done(ok, ok ? std::string(TR("Unpaired")) : std::string(TR("the dongle didn't answer")));
  });
}

void Dongle::RenamePaired(int index, std::string name, Done done) {
  if (name.size() > 43) {
    size_t n = 43;
    while (n > 0 && (uint8_t(name[n]) & 0xC0) == 0x80) --n;
    name.resize(n);
  }
  Queue([=, this] {
    uint8_t a[2 + 43] = {uint8_t(index), uint8_t(name.size())};
    std::memcpy(a + 2, name.data(), name.size());
    Reply r;
    const bool ok = Command(kNameEntry, a, 2 + name.size(), &r) && r.status == 0;
    nextList_ = 0;
    if (ok) {
      std::lock_guard lock(mutex_);
      for (auto& p : state_.pairedList)
        if (p.index == index) {
          p.name = name;
          if (p.slot >= 0) { state_.slots[size_t(p.slot)].nickname = name; state_.slots[size_t(p.slot)].nameRead = true; }
        }
    }
    if (done) done(ok, ok ? std::string(TR("Renamed")) : std::string(TR("the dongle didn't answer")));
  });
}

void Dongle::Forget(int slot, Done done) {
  Queue([=, this] {
    const uint8_t a = slot < 0 ? 0xFF : uint8_t(slot);
    const bool ok = Command(kForget, &a, 1, nullptr);
    if (done) done(ok, ok ? (slot < 0 ? TR("Every slot unpaired") : lh::i18n::Fmt(TR("Slot %d unpaired"), slot)) : TR("the dongle didn't answer"));
  });
}

void Dongle::PowerOff(int slot, Done done) {
  Queue([=, this] {
    const uint8_t a[2 + 7] = {uint8_t(slot), 7, 'P', 0x9f, 4, 'o', 'f', 'f', '!'};
    const bool ok = Command(kDown, a, sizeof a, nullptr);
    if (done) done(ok, ok ? lh::i18n::Fmt(TR("Power off sent to slot %d"), slot) : TR("the dongle didn't answer"));
  });
}

void Dongle::PowerOffAll(Done done) {
  std::vector<int> on;
  {
    std::lock_guard lock(mutex_);
    for (int i = 0; i < kSlots; ++i) if (state_.slots[i].active) on.push_back(i);
  }
  if (on.empty()) { if (done) done(true, TR("Nothing is on")); return; }
  Queue([=, this] {
    int sent = 0;
    for (int slot : on) {
      const uint8_t a[2 + 7] = {uint8_t(slot), 7, 'P', 0x9f, 4, 'o', 'f', 'f', '!'};
      sent += Command(kDown, a, sizeof a, nullptr);
    }
    if (done) done(sent > 0, sent ? lh::i18n::Fmt(TR("Turning off %d devices"), sent) : TR("the dongle didn't answer"));
  });
}

void Dongle::SetCompat(bool on, Done done) {
  if (fake_) {
    { std::lock_guard lock(mutex_); state_.compat = on; state_.usbMode = on ? 1 : 0; state_.slotsLive = on ? 4 : 10; }
    if (done) done(true, on ? TR("Compatibility Mode on") : TR("Compatibility Mode off"));
    return;
  }
  Queue([=, this] {
    const uint8_t a = on ? 1 : 0;
    Reply r;
    if (!Command(kCompat, &a, 1, &r)) { if (done) done(false, TR("the dongle refused it (update its firmware)")); return; }
    { std::lock_guard lock(mutex_); state_.compat = r.data[0] != 0; }
    if (done) done(true, on ? TR("Compatibility Mode on, the dongle restarts") : TR("Compatibility Mode off, the dongle restarts"));
  });
}

void Dongle::Identify(int slot, Done done) {
  Queue([=, this] {
    std::string json, error;
    const auto read = [&](uint8_t* data, size_t size) -> int {
      return FeatureRead(slot, data, size) ? int(size) : -1;
    };
    const bool ok = lh::usb::ReadDeviceConfig(read, &json, &error);
    if (!ok) { if (done) done(false, "no config from the device (" + error + ")"); return; }
    const auto j = nlohmann::json::parse(json, nullptr, false);
    Identity id;
    id.serial = j.is_object() ? j.value("device_serial_number", std::string()) : std::string();
    id.model = j.is_object() ? ModelName(j) : std::string();
    id.source = "config";
    {
      std::lock_guard lock(mutex_);
      auto& s = state_.slots[slot];
      if (!id.serial.empty()) s.id = id;
    }
    if (done) done(!id.serial.empty(), id.serial.empty() ? "the config has no serial" : "Slot " + std::to_string(slot) + ": " + id.serial + " (" + id.model + ")");
  });
}

bool Dongle::RunOneScanSweep(std::vector<uint8_t>* sweep, uint8_t antenna) {
  sweep->clear();
  for (uint8_t first : {uint8_t(0), uint8_t(60)}) {  // 60 channels a request: 2400..2480 MHz in two
    Reply r;
    /* A scan request is dropped now and then: measured at 6/40 and 13/40 requests while the
       dongle was scanned repeatedly, with no reply at all rather than a late one, and nothing in
       the feature-report path either. A sweep is two requests, so one loss failed the
       whole scan about a third of the time. Retry each half; the gap lets the radio finish the
       cycle that was most likely the reason the request was lost, so the retry is not a repeat of
       the same collision. */
    bool ok = false;
    for (int attempt = 0; attempt < kScanAttempts && !stop_ && alive_; ++attempt) {
      const uint8_t args[2] = {first, antenna};   // byte 1: the antenna (boards with a switch; others ignore it)
      if (Command(kScan, args, antenna ? 2 : 1, &r, 1500)) { ok = true; break; }
      if (attempt + 1 < kScanAttempts) {
        const double until = Now() + kScanRetryGap;
        while (!stop_ && Now() < until) ReadPending(20);
      }
    }
    if (!ok) return false;
    sweep->insert(sweep->end(), r.data.begin(), r.data.begin() + 60);
  }
  sweep->resize(kScanBins);
  return true;
}

void Dongle::FinishDiag(double now) {
  diagActive_ = false;
  std::lock_guard lock(mutex_);
  state_.diag.active = false;
  state_.diag.elapsedSec = std::max(0.0, now - diagStart_);
  state_.diag.hasReport = (diagLossTicks_ > 0 || diagRfPasses_ > 0);
}

void Dongle::PollDiag(double now) {
  if (!diagActive_) return;
  if (diagStopReq_) {
    FinishDiag(now);
    return;
  }
  if (now >= nextDiagClock_) {
    nextDiagClock_ = now + 0.2;
    std::lock_guard lock(mutex_);
    state_.diag.elapsedSec = std::max(0.0, now - diagStart_);
  }
  if (diagMode_ == DiagMode::Passive) return;
  if (now < nextDiagRf_) return;
  std::vector<uint8_t> sweep;
  if (!RunOneScanSweep(&sweep)) {
    nextDiagRf_ = Now() + 1.0;
    return;
  }
  for (size_t i = 0; i < kScanBins; ++i) {
    if (sweep[i] == 0xFF) continue;
    if (diagRfPeak_[i] == 0xFF || sweep[i] < diagRfPeak_[i]) diagRfPeak_[i] = sweep[i];
    diagRfSum_[i] += sweep[i];
    ++diagRfCnt_[i];
    if (sweep[i] < 75) ++diagRfBusy_[i];
  }
  ++diagRfPasses_;
  std::vector<uint8_t> avg(kScanBins, 0xFF), busyPct(kScanBins, 0);
  for (size_t i = 0; i < kScanBins; ++i) {
    if (diagRfCnt_[i] == 0) continue;
    avg[i] = uint8_t((diagRfSum_[i] + diagRfCnt_[i] / 2) / diagRfCnt_[i]);
    busyPct[i] = uint8_t((100u * diagRfBusy_[i] + diagRfCnt_[i] / 2) / diagRfCnt_[i]);
  }
  bool anyActive = false;
  const double after = Now();
  {
    std::lock_guard lock(mutex_);
    state_.diag.rfPeak = diagRfPeak_;
    state_.diag.rfAvg = avg;
    state_.diag.rfBusyPct = busyPct;
    state_.diag.rfPasses = diagRfPasses_;
    state_.diag.elapsedSec = std::max(0.0, after - diagStart_);
    // Also mirror live into the 2.4 GHz spectrum graph on the Channels page.
    state_.scan = diagRfPeak_;
    state_.scanAvg = std::move(avg);
    state_.scanBusyPct = std::move(busyPct);
    state_.scanFirst = 0;
    state_.scanTime = after;
    state_.scanPeakHold = diagRfPasses_ > 1;
    state_.scanPasses = diagRfPasses_;
    for (const auto& s : state_.slots) anyActive |= s.active;
  }
  if (diagMode_ == DiagMode::Hybrid) nextDiagRf_ = after + (anyActive ? 4.0 : 0.35);
  else nextDiagRf_ = after + (anyActive ? 0.85 : 0.05);
}

void Dongle::StartChannelDiag(DiagMode mode) {
  diagStopReq_ = false;
  Queue([=, this] {
    diagMode_ = mode;
    diagStart_ = Now();
    nextDiagRf_ = diagStart_;
    nextDiagClock_ = diagStart_;
    diagLossTicks_ = 0;
    diagRfPasses_ = 0;
    diagLossSum_ = {};
    diagLossCount_ = {};
    diagLossPeak_ = {};
    diagAutoDropCount_ = {};
    diagAutoDropSec_ = {};
    diagRfPeak_.assign(kScanBins, 0xFF);
    diagRfSum_ = {};
    diagRfCnt_ = {};
    diagRfBusy_ = {};
    diagActive_ = true;
    std::lock_guard lock(mutex_);
    state_.diag = {};
    state_.diag.active = true;
    state_.diag.mode = mode;
    state_.diag.startedAt = diagStart_;
  });
}

void Dongle::StopChannelDiag() {
  diagStopReq_ = true;
  Queue([this] {
    if (diagActive_) FinishDiag(Now());
  });
}

void Dongle::ClearChannelDiag() {
  diagStopReq_ = true;
  Queue([this] {
    diagActive_ = false;
    std::lock_guard lock(mutex_);
    state_.diag = {};
  });
}

void Dongle::Scan(Done done, int passes) {
  passes = std::clamp(passes, 1, 20);
  Queue([=, this] {
    if (diagActive_) FinishDiag(Now());
    bool both = false;   // a board with an antenna switch: every pass sweeps antenna A, then B
    {
      std::lock_guard lock(mutex_);
      state_.scanProgress = 0;
      state_.scanTotal = passes;
      both = state_.haveAntenna;
    }
    // per antenna (one without a switch: [0] only): peak (strongest), sum, count, busy passes per 1 MHz bin
    struct Acc {
      std::vector<uint8_t> peak = std::vector<uint8_t>(kScanBins, 0xFF);
      std::array<uint32_t, kScanBins> sum{};
      std::array<uint16_t, kScanBins> cnt{}, busy{};
      void Add(const std::vector<uint8_t>& sweep) {
        for (size_t i = 0; i < kScanBins; ++i) {
          if (sweep[i] == 0xFF) continue;
          if (peak[i] == 0xFF || sweep[i] < peak[i]) peak[i] = sweep[i];
          sum[i] += sweep[i];
          ++cnt[i];
          if (sweep[i] < 75) ++busy[i];  // stronger than -75 dBm
        }
      }
      DongleState::AntennaScan Result() const {
        DongleState::AntennaScan out{peak, std::vector<uint8_t>(kScanBins, 0xFF), std::vector<uint8_t>(kScanBins, 0)};
        for (size_t i = 0; i < kScanBins; ++i) {
          if (cnt[i] == 0) continue;
          out.avg[i] = uint8_t((sum[i] + cnt[i] / 2) / cnt[i]);
          out.busyPct[i] = uint8_t((100u * busy[i] + cnt[i] / 2) / cnt[i]);
        }
        return out;
      }
    };
    std::array<Acc, 2> acc;
    // Trackers drop back to joining after 1 s without a poll: leave a ~0.7 s tracking window between sweeps
    // while devices are connected so deep RF scans never force rejoins.
    const auto pause = [this] {
      bool anyActive = false;
      {
        std::lock_guard lock(mutex_);
        for (const auto& s : state_.slots) anyActive |= s.active;
      }
      const double resumeUntil = Now() + (anyActive ? 0.70 : 0.025);
      while (!stop_ && Now() < resumeUntil) ReadPending(20);
    };
    bool ok = true;
    int completed = 0;
    for (int p = 0; p < passes && !stop_ && ok; ++p) {
      for (int a = 0; a < (both ? 2 : 1); ++a) {
        if (a) pause();
        std::vector<uint8_t> sweep;
        if (!RunOneScanSweep(&sweep, both ? uint8_t(1 + a) : uint8_t(0))) { ok = false; break; }
        acc[size_t(a)].Add(sweep);
      }
      if (!ok) break;
      ++completed;
      std::array<DongleState::AntennaScan, 2> res{acc[0].Result(), both ? acc[1].Result() : DongleState::AntennaScan{}};
      DongleState::AntennaScan worse = res[0];
      if (both)   // per channel the worse antenna: the stronger noise (smaller -dBm), the busier
        for (size_t i = 0; i < kScanBins; ++i) {
          const auto stronger = [](uint8_t x, uint8_t y) { return x == 0xFF ? y : y == 0xFF ? x : std::min(x, y); };
          worse.peak[i] = stronger(res[0].peak[i], res[1].peak[i]);
          worse.avg[i] = stronger(res[0].avg[i], res[1].avg[i]);
          worse.busyPct[i] = std::max(res[0].busyPct[i], res[1].busyPct[i]);
        }
      {
        std::lock_guard lock(mutex_);
        state_.scan = std::move(worse.peak);
        state_.scanAvg = std::move(worse.avg);
        state_.scanBusyPct = std::move(worse.busyPct);
        if (both) state_.scanAnt = std::move(res);
        else state_.scanAnt = {};
        state_.scanFirst = 0;
        state_.scanTime = Now();
        state_.scanPeakHold = completed > 1;
        state_.scanPasses = completed;
        state_.scanProgress = completed;
      }
      if (p + 1 < passes && !stop_) pause();
    }
    {
      std::lock_guard lock(mutex_);
      state_.scanProgress = 0;
      state_.scanTotal = 0;
    }
    if (done) {
      std::string msg = "Band scanned";
      if (completed > 1) {
        char buf[64];
        std::snprintf(buf, sizeof buf, "Deep RF scan done (%d passes)", completed);
        msg = buf;
      }
      done(ok && completed > 0, (ok && completed > 0) ? msg : "the dongle didn't answer the scan");
    }
  });
}

void Dongle::SetHome(uint16_t mask, Done done) {
  Queue([=, this] {
    const uint8_t a[2] = {uint8_t(mask), uint8_t(mask >> 8)};
    Reply r;
    const bool ok = Command(kHome, a, 2, &r);
    if (ok && r.status == 0) {
      std::lock_guard lock(mutex_);
      state_.homeMask = uint16_t(r.data[0] | r.data[1] << 8);
      state_.channelMask = uint16_t(r.data[2] | r.data[3] << 8);
      state_.haveHome = true;
      if (done) done(true, "Channel mask applied");
    } else if (done) {
      done(false, !ok ? TR("the dongle didn't answer")
                      : r.status == 2 ? "home needs at least 4 channels (5 before fw 0x003A, 8 before 0x0030)"
                                      : "this dongle firmware doesn't support home channels");
    }
  });
}

void Dongle::SetHopTuning(const lh::DoormanChannelPolicy::HopTuning& tuning, Done done) {
  Queue([=, this] {
    const uint8_t flags = uint8_t(0x80u | (tuning.lowerQuartile ? 1u : 0u) | (tuning.lockManual ? 2u : 0u));
    const uint8_t a[4] = {
        uint8_t(std::clamp<int>(tuning.badPct, 2, 25)),
        tuning.minOn == 0 ? uint8_t(0xFF) : uint8_t(std::clamp<int>(tuning.minOn, 3, kHops)),
        uint8_t(std::clamp<int>(tuning.everywherePct, 10, 50)),
        flags,
    };
    Reply r;
    const bool ok = Command(kHopTuning, a, 4, &r);
    if (ok && r.status == 0) {
      std::lock_guard lock(mutex_);
      state_.hopTuning.badPct = r.data[0];
      state_.hopTuning.minOn = r.data[1];
      state_.hopTuning.everywherePct = r.data[2];
      state_.hopTuning.lowerQuartile = (r.data[3] & 1u) != 0;
      state_.hopTuning.lockManual = (r.data[3] & 2u) != 0;
      state_.haveHopTuning = true;
      if (done) done(true, "Hop thresholds applied");
    } else if (done) {
      done(false, !ok ? TR("the dongle didn't answer")
                      : r.status == 2 ? "invalid hop threshold value"
                                      : "custom hop thresholds need firmware 0x0034+");
    }
  });
}

void Dongle::ResetChannelStats() {
  Queue([this] {
    chHistory_.clear();
    havePrevChannelMask_ = false;
    std::lock_guard lock(mutex_);
    state_.hopLossAvg = {};
    state_.hopLossPeak = {};
    state_.hopLossCount = {};
    state_.hopLossSamples = 0;
    state_.hopAutoDropCount = {};
    state_.hopAutoDropSec = {};
    state_.hopAutoDropTotalEvents = 0;
  });
}

void Dongle::Reset(Done done) {
  Queue([=, this] {
    const bool ok = Command(kReset, nullptr, 0, nullptr);
    if (done) done(ok, ok ? TR("Dongle restarting") : TR("the dongle didn't answer"));
  });
}

void Dongle::EnterBootloader(Done done) {
  Queue([=, this] {
    const bool ok = Command(kBootloader, nullptr, 0, nullptr);
    if (done) done(ok, ok ? TR("Dongle in update mode") : TR("the dongle didn't answer"));
  });
}

void Dongle::BankUpdate(std::vector<uint8_t> image, std::function<void(float)> progress, Done done) {
  Queue([=, this, image = std::move(image)]() mutable {
    image.resize((image.size() + 3) & ~size_t(3), 0xFF);
    const uint32_t crc = lh::dongle_bank::Crc32(image);
    uint8_t args[61];
    const uint32_t size = uint32_t(image.size());
    std::memcpy(args, &size, 4); std::memcpy(args + 4, &crc, 4);
    Reply r;
    if (!Command(lh::dongle_bank::kBegin, args, 8, &r, 15000) || r.status) { if (done) done(false, TR("the dongle didn't start the update")); return; }  // erases first
    for (uint32_t off = 0; off < size; off += lh::dongle_bank::kChunk) {
      const uint8_t n = uint8_t(std::min<uint32_t>(lh::dongle_bank::kChunk, size - off));
      std::memcpy(args, &off, 4); args[4] = n; std::memcpy(args + 5, image.data() + off, n);
      if (!Command(lh::dongle_bank::kWrite, args, 5u + n, &r, 1000) || r.status) { if (done) done(false, TR("writing failed")); return; }
      if (progress) progress(float(off + n) / float(size));
    }
    if (!Command(lh::dongle_bank::kCommit, nullptr, 0, &r, 2000) || r.status) { if (done) done(false, TR("the new firmware didn't check out")); return; }
    if (done) done(true, TR("Done: the dongle restarts with the new firmware"));
  });
}

std::vector<uint8_t> Dongle::AirRequest(int slot, char sub, const std::string& payload,
                                        std::function<bool(const std::vector<uint8_t>&)> want, int tries, int* sends) {
  std::string f = std::string("\xF0", 1) + sub + payload;
  uint8_t args[62] = {uint8_t(slot), uint8_t(std::min<size_t>(f.size(), 60))};
  std::memcpy(args + 2, f.data(), args[1]);
  if (sends) *sends = 0;
  // A refused kDown is the dongle still sending the frame before (it resends until acked, longer with loss):
  // waited out, not counted as a try. Counted, the tries went in ~80 ms and an update failed at the first loss.
  const double giveUp = Now() + 1.5 * tries + 3.0;
  for (int attempt = 0; attempt < tries && alive_ && !stop_ && Now() < giveUp;) {
    airSlot_ = slot; airSub_ = sub; airWant_ = want; airDone_ = false;
    if (!Command(kDown, args, 2u + args[1], nullptr)) { ReadPending(20); continue; }
    ++attempt;
    if (sends) *sends = attempt;
    const double until = Now() + 1.5;
    while (!airDone_ && Now() < until && alive_ && !stop_) ReadPending(5);
    if (airDone_) break;
  }
  airSlot_ = -1;
  airWant_ = nullptr;
  return airDone_ ? airReply_ : std::vector<uint8_t>();
}

void Dongle::UpdateRadio(int slot, std::string image, uint32_t version, std::function<void(float)> progress, Done done) {
  Queue([=, this, image = std::move(image)]() mutable {
    const std::string sig = lh::radio::Signature(image);
    image.resize((image.size() + 3) & ~size_t(3), '\xFF');
    // Another dongle's link key: its radio refuses this dongle's updates (the dongle doesn't even send them)
    const auto keyOther = [&] { std::lock_guard l(mutex_); return slot >= 0 && slot < int(state_.slots.size()) && state_.slots[size_t(slot)].key == 4; };
    const char* const keyError = TR("it's paired with another dongle's key: pair it again, then it updates");
    if (keyOther()) { if (done) done(false, keyError); return; }
    std::vector<uint8_t> r;
    const auto send = [&]() -> std::string {
      r = AirRequest(slot, 'Y', "");
      if (r.size() < 3 || r[2]) return keyOther() ? keyError : TR("the device didn't answer (is it on?)");
      constexpr size_t kBlock = 48;
      for (size_t off = 0; off < image.size(); off += kBlock) {
        const std::string block = image.substr(off, kBlock);
        std::string payload(4, '\0');
        for (int b = 0; b < 4; ++b) payload[size_t(b)] = char(off >> (8 * b));
        const uint32_t end = uint32_t(off + block.size());
        r = AirRequest(slot, 'Z', payload + block, [&](const std::vector<uint8_t>& fr) {
          return fr.size() >= 7 && (fr[2] != 0 || Rd32(fr.data() + 3) == end);
        });
        if (r.size() < 3 || r[2]) return "sending failed at byte " + std::to_string(off) + " (weak signal?); its radio is unchanged";
        if (progress) progress(float(end) / float(image.size()));
      }
      return {};
    };
    std::string error = send();
    for (int retry = 0; retry < 2 && !error.empty() && !keyOther() && alive_ && !stop_; ++retry) {
      const double until = Now() + 3;
      while (Now() < until && alive_ && !stop_) ReadPending(20);
      error = send();
    }
    if (!error.empty()) { if (done) done(false, error); return; }
    int sends = 0;
    r = AirRequest(slot, '[', sig, nullptr, 4, &sends);
    // A '[' sent more than once doesn't say whether it committed: its answer can be lost on the way back, and an
    // older radio answers the resend of the '[' that committed with 1. No answer at all says nothing either. A 2.0
    // device is restarted as below then, which is safe (an image that isn't committed never installs): its version
    // tells. (A 1.0 device fails as before.)
    const bool unsure = lh::radio::FamilyOf(version) == lh::radio::Family::Newer && sends > 0 &&
                        (r.size() < 3 || (r[2] && sends > 1));
    if (!unsure && (r.size() < 3 || r[2])) { if (done) done(false, "the radio's check of the firmware failed; its radio is unchanged"); return; }
    // The dongle remembers it (firmware 0x002D+) only once the radio runs it: a staged image that never got
    // installed read as updated, and the device, still on its old radio, couldn't be used.
    const auto remember = [&] {
      uint8_t set[5] = {uint8_t(slot)};
      std::memcpy(set + 1, &version, 4);
      Command(0x39, set, sizeof set, nullptr);
    };
    // Valve's radios (wm3) restart into it: done once it says it runs the new version. HTC's (1.0 devices)
    // install at the next power-on: turned off, the user turns it on.
    if (lh::radio::FamilyOf(version) == lh::radio::Family::Newer) {
      // The whole device restarts (host reboot 0x95), which installs the staged radio. A restart of the radio
      // alone ('R') left the main MCU deaf to the new radio until a power cycle.
      const uint8_t reboot[] = {uint8_t(slot), 3, 'P', 0x95, 0};
      Command(kDown, reboot, sizeof reboot, nullptr);
      double again = Now() + 5;
      const double until = Now() + 20;
      while (Now() < until && alive_ && !stop_) {
        if (Now() > again) { Command(kDown, reboot, sizeof reboot, nullptr); again = Now() + 5; }
        r = AirRequest(slot, 'X', "", nullptr, 1);
        if (r.size() >= 6 && Rd32(r.data() + 2) == version) {
          remember();
          radioTries_[size_t(slot)] = 0;
          if (done) done(true, "restarting");
          return;
        }
        // Restarted on its old radio (staging closed and empty again, ver open off[4]): it hadn't committed.
        if (unsure && r.size() >= 11 && r[6] == 0 && Rd32(r.data() + 7) == 0) {
          if (done) done(false, "it restarted on its old radio: the firmware didn't check out; its radio is unchanged");
          return;
        }
      }
      if (done) done(false, unsure ? "the answer to the firmware check was lost and it didn't restart; turn it off and on"
                                   : "it didn't restart into the new radio; turn it off and on");
      return;
    }
    const uint8_t off[] = {uint8_t(slot), 7, 'P', 0x9f, 4, 'o', 'f', 'f', '!'};
    Command(kDown, off, sizeof off, nullptr);
    remember();   // (checked when it's back on: the updater watches its version)
    if (done) done(true, "turnOn");
  });
}

void Dongle::SetTimingMode(int mode, Done done) {
  Queue([=, this] {
    bool fw;
    { std::lock_guard lock(mutex_); fw = state_.extras; }
    if (!fw) { if (done) done(false, "this dongle firmware has no timing modes"); return; }
    const double now = Now();
    if (!ReadTiming(uint8_t(mode), now)) { if (done) done(false, "no answer from dongle"); return; }
    {
      std::lock_guard lock(mutex_);
      state_.modeTarget = state_.modeNow == mode ? -1 : mode;   // byte 44 is still the old mode: confirm later
    }
    confirmUntil_ = now + 10;
    nextTiming_ = now + 0.5;
    if (done) done(true, "Mode " + std::to_string(mode) + " set");
  });
}

void Dongle::ClearCrash(Done done) {
  Queue([=, this] {
    const bool ok = Command(kClearCrash, nullptr, 0, nullptr);
    if (done) done(ok, ok ? "Crash record cleared" : TR("the dongle didn't answer"));
  });
}

// ---------------------------------------------------------------------------------------------
// A Dongle's destructor waits for its thread, which can sit in a USB call on a device that's going
// away (Windows takes its time there): never on the UI thread.
static std::atomic<int> g_dropping{0};
static void DropLater(std::shared_ptr<Dongle> d) {
  if (!d) return;
  ++g_dropping;
  std::thread([d = std::move(d)]() mutable { d.reset(); --g_dropping; }).detach();
}

DongleManager::DongleManager() {
  hid_init();
  scanner_ = std::thread([this] { Scan(); });
  // OPENHOUSE_DONGLE_FAKE_RECEIVER=N (testing, with the snapshot): a NekoVR receiver's N radios, a few devices on each;
  // 0: one plain dongle instead.
  if (const char* fake = std::getenv("OPENHOUSE_DONGLE_FAKE_RECEIVER")) {
    const bool plain = std::atoi(fake) == 0;
    const int n = plain ? 1 : std::clamp(std::atoi(fake), 1, 7);
    for (int k = 1; k <= n; ++k) {
      DongleState st;
      st.serial = "OHDG-FAKE00" + std::to_string(k);
      st.open = true;
      st.firmware = 0x0052;
      st.haveLatency = true;
      st.haveTesting = true;
      st.testRadio.fill(0);
      st.testRadio[2] = 0xFF;
      st.haveDcdc = true;
      st.testMask.fill(0x17);
      st.testMask[2] = 0xFF;
      st.testMask[3] = 0x07;   // a radio without the DC/DC switch (a 1.0 device's)
      st.latencyRadio.fill(0);
      st.latencyRadio[2] = 0xFF;   // one device on an older radio
      st.board = plain ? 0 : 24;
      st.softdeviceVariant = true;
      st.bank = 1 + (k & 1);
      st.slotCount = 10;
      st.hub = plain ? "" : "fake-hub";
      st.hubPort = k;
      st.pairList = true;
      st.pairMax = 16;
      st.syncMode = plain ? 0 : k == 1 ? 1 : 2;
      st.syncRank = k - 1;
      // OPENHOUSE_DONGLE_FAKE_USB=compat|failsafe (testing): compatibility mode on, or the first radio in the USB fail-safe
      if (const char* usb = std::getenv("OPENHOUSE_DONGLE_FAKE_USB")) {
        st.firmware = 0x005A;
        st.usbMode = 0; st.slotsLive = 10;
        if (std::string(usb) == "compat") { st.compat = true; st.usbMode = 1; st.slotsLive = 4; }
        if (std::string(usb) == "failsafe" && k == 1) { st.usbMode = 2; st.failsafeWhy = 1; }
      }
      for (int i = 0; i < (plain ? 6 : (k * 3) % 5); ++i) {
        auto& sl = st.slots[i];
        sl.used = true;
        sl.active = i != 1;
        sl.pairId = "A1B2C3D4E5F6070" + std::to_string(k);
        sl.id = {"LHR-" + std::to_string(k) + "F00" + std::to_string(i), k & 1 ? "VIVE Tracker 3.0" : "Tundra Tracker", "remembered"};
        sl.rssiDongle = -52 - 4 * i;
        sl.lossPercent = 0.4 * i;
        sl.kBytesPerSec = 2.1;
        sl.imuHz = 1000;
        sl.lightPerSec = 120;
        sl.key = 1 + (i + k) % 5;   // every link-key state somewhere
        st.pairedList.push_back({i, i, sl.active, sl.pairId, "", 0x6A000029u});
        st.paired++;
        st.joined += sl.active;
      }
      st.kBytesPerSec = 2.1 * st.joined;
      // OPENHOUSE_DONGLE_FAKE_ANTENNA (with a plain one): a Doorman Dongle, its antenna switch and two band scans
      if (plain && std::getenv("OPENHOUSE_DONGLE_FAKE_ANTENNA")) {
        st.board = 100;
        st.softdeviceVariant = false;
        st.firmware = 0x0059;
        st.haveAntenna = true;
        st.antNow = 1;
        for (int i = 0; i < kSlots; ++i) {
          auto& sl = st.slots[size_t(i)];
          if (!sl.active) continue;
          sl.antPref = i == 4 ? 0 : 1;
          sl.ant[0] = {-56 - i, 5.0 + i, i == 4 ? 140.0 : 12.0};
          sl.ant[1] = {-49 - i, 1.0 + 0.5 * i, i == 4 ? 20.0 : 150.0};
          sl.antSwitches = 3 * i;
          sl.antRetryPercent = 90 + i;
        }
        constexpr int kBins = 81;   // 2400..2480 MHz
        for (int a = 0; a < 2; ++a) {
          auto& sc = st.scanAnt[size_t(a)];
          sc.peak.assign(kBins, 95);
          for (int i = 0; i < kBins; ++i) {
            const int wifi = std::abs(i - 37) < 10 ? 40 - 3 * std::abs(i - 37) : std::abs(i - 12) < 10 ? 30 - 3 * std::abs(i - 12) : 0;
            sc.peak[size_t(i)] = uint8_t(std::clamp(95 - wifi + (a ? 6 : 0) - (i * 7 + a * 3) % 5, 30, 100));
          }
          sc.avg = sc.peak;
          for (auto& v : sc.avg) v = uint8_t(std::min(100, v + 8));
          sc.busyPct.assign(kBins, 0);
        }
        st.scan = st.scanAnt[0].peak;
        st.scanAvg = st.scanAnt[0].avg;
        st.scanBusyPct = st.scanAnt[0].busyPct;
        st.scanPeakHold = true;
        st.scanPasses = 12;
        st.scanTime = Now();
      }
      dongles_.push_back(std::make_shared<Dongle>(std::move(st)));
    }
  }
}
DongleManager::~DongleManager() {
  stop_ = true;
  // Every dongle told to stop first, then dropped on threads of their own: one after another, each
  // waited for its thread to finish the request it was in (over the air, up to seconds).
  for (auto& d : dongles_) d->RequestStop();
  for (auto& d : dongles_) DropLater(std::move(d));
  dongles_.clear();
  if (scanner_.joinable()) scanner_.join();
  // Dongles still closing on their own threads: hidapi must outlive them (bounded: we're exiting).
  for (int i = 0; i < 30 && g_dropping > 0; ++i) std::this_thread::sleep_for(std::chrono::milliseconds(100));
  if (g_dropping == 0) hid_exit();
}

void DongleManager::Scan() {
  while (!stop_) {
    std::vector<Found> found;
    // Zero USB I/O on Windows (SetupAPI + CfgMgr32 via ListHid); sysfs on Linux.
    for (const auto& d : lh::usb::ScanDoormanDongles()) {
      if (d.paths[0].empty()) continue;
      Found f;
      f.paths = d.paths;
      f.serial = d.serial;
      f.hubPort = lh::dfu::NekoVrHubPort(0x6767, 0x0727, d.serial, &f.hub);   // (on a NekoVR receiver: its radio number)
      found.push_back(std::move(f));
    }
    {
      std::lock_guard lock(foundMutex_);
      found_ = std::move(found);
      foundFresh_ = true;
    }
    for (int i = 0; i < 20 && !stop_; ++i) std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
}

void DongleManager::Poll(double) {
  for (auto it = dongles_.begin(); it != dongles_.end();) {
    if (!(*it)->Alive() && (*it)->Snapshot().error.empty()) { DropLater(std::move(*it)); it = dongles_.erase(it); }
    else ++it;
  }
  std::vector<Found> found;
  {
    std::lock_guard lock(foundMutex_);
    if (!foundFresh_) return;
    foundFresh_ = false;
    found = found_;
  }
  for (const auto& f : found) {
    bool have = false;
    for (auto& x : dongles_)
      if (x->Serial() == f.serial) {
        have = true;
        if (!x->Alive()) {  // retry one that failed to open
          DropLater(std::move(x));
          x = std::make_shared<Dongle>(f.paths, f.serial);
        }
        x->SetHub(f.hub, f.hubPort);
      }
    if (!have) {
      dongles_.push_back(std::make_shared<Dongle>(f.paths, f.serial));
      dongles_.back()->SetHub(f.hub, f.hubPort);
    }
  }
}

}  // namespace openhouse::dongle
