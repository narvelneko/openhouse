#include "doorman_dongle.hpp"
#include "doorman_versions.h"

#include <hidapi/hidapi.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <future>
#include <iterator>
#include <mutex>
#include <set>
#include <system_error>
#include <utility>

#include "common/radio_image.hpp"
#include "device_config.hpp"
#include "platform/platform.hpp"
#include "usb_transport.hpp"

namespace lh::usb {
namespace {

constexpr uint16_t kVid = 0x6767, kPid = 0x0727;
// Radio path latency on top of the wired 0.9 ms the IMU parser already subtracts
// (sample -> LPC -> SPI -> air -> USB; radios from 0x6A000027 / 0x0A000018 answer with what came
// up to just before their poll, older ones up to a whole TDMA cycle more). ClockSync follows the
// minimum over a window (ClockSync::SetMinimumWindow).
constexpr double kExtraLatency = 0.0015;
constexpr double kFeatureTimeout = 0.15;

constexpr uint8_t kCmdChannels = 0x27, kCmdHopTuning = 0x30, kCmdHome = 0x36, kCmdRadios = 0x38, kCmdRejoin = 0x33, kCmdSetName = 0x34, kCmdGetName = 0x35, kCmdPacked = 0x37, kCmdInfo = 0x01, kCmdReset = 0x12;
constexpr size_t kNameMax = 59;   // what the dongle keeps (link.c DML_NAME_MAX): 43 from 0x003B (its pairing list)
size_t NameMax(int firmware) { return firmware >= 0x003B ? 43 : kNameMax; }
constexpr uint8_t kCmdRole = 0x3F, kCmdRepStatus = 0x3D, kCmdRelay = 0x3E, kCmdSync = 0x44;   // repeaters (ai/doorman/protocol.md)
constexpr uint8_t kCmdDown = 0x21, kCmdStats = 0x23, kCmdPair = 0x24, kCmdSlots = 0x25, kCmdLive = 0x29, kCmdIdent = 0x2A;

uint32_t Rd32(const uint8_t* p) { uint32_t v; std::memcpy(&v, p, 4); return v; }

std::string Narrow(const wchar_t* w) {
  std::string s;
  for (; w && *w; ++w) s += char(*w < 128 ? *w : '?');
  return s;
}

// "device_serial_number" from a device config JSON, "" if absent.
std::string ConfigSerial(const std::string& json) {
  size_t k = json.find("\"device_serial_number\"");
  if (k == std::string::npos) return "";
  k = json.find(':', k);
  if (k == std::string::npos) return "";
  const size_t a = json.find('"', k), b = a == std::string::npos ? a : json.find('"', a + 1);
  if (b == std::string::npos || b - a > 40) return "";
  return json.substr(a + 1, b - a - 1);
}

void AddSensorType(std::string* json, int type) {
  const size_t brace = json->find('{');
  if (brace == std::string::npos || json->find("\"sensor_type\"") != std::string::npos) return;
  json->insert(brace + 1, "\"sensor_type\":" + std::to_string(type) + ",");
}

}  // namespace

int DoormanInterfaceCount(unsigned short firmware) { return firmware >= 0x002B ? 5 : 4; }

bool DongleOutdated(int firmware) { return firmware > 0 && firmware != DONGLE_FW_VERSION; }   // older or newer
// Only radios running openhouse's firmware (0x6A Index family, 0x0A HTC): a stock radio is the
// installer's to replace by cable, not an update.
bool RadioOutdated(uint32_t radio) { return radio::Outdated(radio); }

namespace {
std::mutex g_radioMutex;
std::string g_radioDir;
std::map<int, std::shared_ptr<const radio::Image>> g_radioImages;   // by family, loaded once
}  // namespace

void SetRadioImageDirectory(const std::string& dir) {
  std::lock_guard lock(g_radioMutex);
  if (dir == g_radioDir) return;
  g_radioDir = dir;
  g_radioImages.clear();
}

std::shared_ptr<const radio::Image> RadioImageFor(uint32_t version, std::string* error) {
  const radio::Family family = radio::FamilyOf(version);
  if (family == radio::Family::Unsupported) { *error = "not an openhouse radio"; return nullptr; }
  std::lock_guard lock(g_radioMutex);
  if (auto it = g_radioImages.find(int(family)); it != g_radioImages.end()) return it->second;
  if (g_radioDir.empty()) { *error = "no radio firmware here (reinstall openhouse)"; return nullptr; }
  const std::string path = g_radioDir + "/" + radio::FileName(family);
  std::string bytes;
  {
    std::ifstream in(platform::FsPath(path), std::ios::binary);
    bytes.assign(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
  }
  auto image = std::make_shared<radio::Image>();
  if (bytes.empty() || !radio::Parse(bytes, image.get(), error) || image->family != family) {
    if (bytes.empty()) *error = std::string(radio::FileName(family)) + " is missing (reinstall openhouse)";
    else if (error->empty()) *error = std::string(radio::FileName(family)) + " is for another radio";
    return nullptr;
  }
  g_radioImages[int(family)] = image;
  return image;
}

const char* RadioUpdateStateName(RadioUpdateState s) {
  switch (s) {
    case RadioUpdateState::None: return "none";
    case RadioUpdateState::WaitingForDevice: return "waiting";
    case RadioUpdateState::Sending: return "sending";
    case RadioUpdateState::Checking: return "checking";
    case RadioUpdateState::Restarting: return "restarting";
    case RadioUpdateState::TurnOn: return "turnOn";
    case RadioUpdateState::Done: return "done";
    case RadioUpdateState::Failed: return "failed";
  }
  return "none";
}

std::vector<DoormanDongleFound> FindDoormanDongles(const std::vector<HidEntry>& list, std::map<std::string, int>* shared) {
  // Every interface carries the dongle's USB serial: that groups them, whatever order they're listed in.
  struct Listed { std::array<std::vector<std::string>, kDoormanInterfaces> paths; unsigned short firmware = 0; };
  std::map<std::string, Listed> bySerial;
  for (const HidEntry& d : list) {
    if (d.vid != kVid || d.pid != kPid || d.path.empty()) continue;
    // "Doorman Dongle <board>", "Doorman Valve Index Radio"; unknown (empty): taken
    if (!d.product.empty() && Narrow(d.product.c_str()).rfind("Doorman ", 0) != 0) continue;
    if (d.iface < 0 || d.iface >= kDoormanInterfaces) continue;
    auto& l = bySerial[Narrow(d.serial.c_str())];
    l.paths[size_t(d.iface)].push_back(d.path);
    l.firmware = std::max(l.firmware, d.release);
  }
  std::vector<DoormanDongleFound> out;
  for (const auto& [usbSerial, found] : bySerial) {
    const std::string serial = "OHDG-" + usbSerial;
    // Version unknown (0, not in the listing): as many interfaces as are listed.
    const int count = found.firmware ? DoormanInterfaceCount(found.firmware) : found.paths[4].empty() ? 4 : 5;
    size_t most = 0, fewest = SIZE_MAX;
    for (int i = 0; i < count; ++i) {
      most = std::max(most, found.paths[size_t(i)].size());
      fewest = std::min(fewest, found.paths[size_t(i)].size());
    }
    if (most > 1) {   // several dongles: whose interfaces are whose?
      if (shared) (*shared)[serial] = int(most);
      continue;
    }
    if (fewest == 0) continue;   // not every interface listed yet
    DoormanDongleFound f{serial, {}};
    for (int i = 0; i < count; ++i) f.paths[size_t(i)] = found.paths[size_t(i)].front();
    out.push_back(std::move(f));
  }
  return out;
}

std::vector<DoormanDongleFound> FindDoormanDongles(const hid_device_info* list, std::map<std::string, int>* shared) {
  std::vector<HidEntry> entries;
  for (const hid_device_info* d = list; d; d = d->next) {
    if (!d->path) continue;
    HidEntry e;
    e.path = d->path;
    e.vid = d->vendor_id;
    e.pid = d->product_id;
    e.iface = d->interface_number;
    if (d->serial_number) e.serial = d->serial_number;
    e.release = d->release_number;
    if (d->product_string) e.product = d->product_string;
    entries.push_back(std::move(e));
  }
  return FindDoormanDongles(entries, shared);
}

bool g_doormanHidapiScan = false;

std::vector<DoormanDongleFound> ScanDoormanDongles(std::map<std::string, int>* shared) {
#ifdef _WIN32
  if (!g_doormanHidapiScan) return FindDoormanDongles(ListHid(kVid), shared);
#endif
  hid_device_info* list = hid_enumerate(kVid, kPid);
  auto found = FindDoormanDongles(list, shared);
  hid_free_enumeration(list);
  return found;
}

std::optional<DoormanCarriers::Carrier> DoormanCarriers::Take(const DeviceId& device, const std::string& dongle, int slot) {
  if (Wired(device)) return Carrier{"USB", -1};
  const auto [it, fresh] = carriers_.try_emplace(device, Carrier{dongle, slot});
  if (fresh || (it->second.dongle == dongle && it->second.slot == slot)) return std::nullopt;
  return it->second;
}

void DoormanCarriers::Release(const DeviceId& device, const std::string& dongle, int slot) {
  const auto it = carriers_.find(device);
  if (it != carriers_.end() && it->second.dongle == dongle && it->second.slot == slot) carriers_.erase(it);
}

DoormanDongle::DoormanDongle(std::string serial, IInputSink* sink, DecodeQueue* decoder, RawCaptureWriter* capture,
                             std::atomic<uint16_t>* nextEp, std::string steamConfigDir, LogFn log, DoormanCarriers* carriers)
    : serial_(std::move(serial)), sink_(sink), decoder_(decoder), capture_(capture), nextEp_(nextEp),
      steamConfigDir_(std::move(steamConfigDir)), log_(std::move(log)), carriers_(carriers) {
  if (steamConfigDir_.empty()) steamConfigDir_ = platform::SteamConfigDirectory();
}

DoormanDongle::~DoormanDongle() { Close(); }

bool g_doormanNoOpenThread = false;

namespace {
// One hid_open_path at a time: it resets and sets hidapi's process-wide error string, which
// parallel opens would free twice.
std::mutex g_openMutex;
// ... but not for as long as a device takes to answer. On Windows, hid_open_path reads the
// serial, manufacturer and product strings from the device last, after every write of that error
// string: a dongle whose control requests time out (#158) takes 15 s per handle there, ~90 s per
// dongle, and every other dongle waited that long to open. Still waiting after this long, an open
// is in those reads (all before them is local), so the next one goes ahead. On Linux,
// hid_open_path writes the error string after open() and one ioctl, which return at once: the
// early release doesn't come into play there.
constexpr auto kOpenAlone = std::chrono::seconds(1);
// That order is hidapi 0.15's code, not something hidapi promises: with another version each open
// holds the mutex for the whole call, as before.
#if defined(HID_API_VERSION_MAJOR) && defined(HID_API_VERSION_MINOR) && HID_API_VERSION_MAJOR == 0 && HID_API_VERSION_MINOR == 15
constexpr bool kReleaseEarly = true;
#else
constexpr bool kReleaseEarly = false;
#endif

// An open that took longer goes into `slow` ("interface 2 15.0 s"), with "(failed)" if it then
// failed: that would mean it set the error string late, which the above says it doesn't.
hid_device_* OpenPath(const std::string& path, const std::string& what, std::string* slow) {
  using Clock = std::chrono::steady_clock;
  std::unique_lock lock(g_openMutex);
  std::promise<Clock::time_point> began;   // when the call starts on its thread
  std::future<Clock::time_point> begun;
  std::future<hid_device_*> open;
  if constexpr (kReleaseEarly) {
    try {
      if (g_doormanNoOpenThread) throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
      begun = began.get_future();
      open = std::async(std::launch::async, [&path, &began] {
        began.set_value(Clock::now());
        return hid_open_path(path.c_str());
      });
    } catch (const std::exception&) {   // no thread to run it on: opened below, as before
    }
  }
  Clock::time_point start;
  hid_device_* dev = nullptr;
  if (open.valid()) {
    // The second counts from the call's start: a thread that starts late doesn't let the mutex go
    // before the call has even begun.
    start = begun.get();
    if (open.wait_until(start + kOpenAlone) == std::future_status::timeout) lock.unlock();
    dev = open.get();
  } else {
    start = Clock::now();
    dev = hid_open_path(path.c_str());   // the whole call under the mutex
  }
  const std::chrono::duration<double> took = Clock::now() - start;
  if (took > kOpenAlone) {
    char b[80];
    std::snprintf(b, sizeof b, "%s%s %.1f s%s", slow->empty() ? "" : ", ", what.c_str(), took.count(), dev ? "" : " (failed)");
    *slow += b;
  }
  return dev;
}

// Every interface of a dongle, or none (a slot on a missing interface would never be heard); with
// writeHandle, a second handle on interface 0 for the writer thread too.
void OpenInterfaces(const std::array<std::string, kDoormanInterfaces>& paths,
                    std::array<hid_device_*, kDoormanInterfaces>* devs, hid_device_** writeDev, bool writeHandle,
                    std::string* slow) {
  for (size_t i = 0; i < paths.size() && !paths[i].empty(); ++i) {
    (*devs)[i] = OpenPath(paths[i], "interface " + std::to_string(i), slow);
    if (!(*devs)[i]) {
      for (auto& d : *devs) if (d) { hid_close(d); d = nullptr; }
      return;
    }
    hid_set_nonblocking((*devs)[i], 1);
  }
  // Blocking: the writer thread waits in hid_write, not the reader. None: Send writes from the
  // reader thread, as before.
  if (writeHandle) *writeDev = OpenPath(paths[0], "writer", slow);
}
}  // namespace

bool DoormanDongle::Open(const DoormanDongleFound& found, double now) {
  if (dev_ || TakeOpened()) return true;
  if (opener_.joinable() || now < nextOpen_) return false;   // still opening, or tried less than 2 s ago
  nextOpen_ = now + 2.0;
  if (g_doormanInlineIo) {
    OpenInterfaces(found.paths, &openedDevs_, &openedWriteDev_, false, &openedSlow_);
    return TakeOpened();
  }
  openerDone_ = false;
  opener_ = std::thread([this, paths = found.paths] {
    OpenInterfaces(paths, &openedDevs_, &openedWriteDev_, true, &openedSlow_);
    openerDone_ = true;
  });
  return false;
}

bool DoormanDongle::TakeOpened() {
  if (opener_.joinable()) {
    if (!openerDone_) return false;
    opener_.join();
  }
  if (!openedSlow_.empty()) log_(LogLevel::Warn, "Doorman Dongle " + serial_ + ": slow to open: " + std::exchange(openedSlow_, {}));
  if (!openedDevs_[0]) return false;   // not opened (all or nothing)
  devs_ = std::exchange(openedDevs_, {});
  dev_ = devs_[0];
  writeDev_ = std::exchange(openedWriteDev_, nullptr);
  if (writeDev_) StartWriter();
  {
    std::lock_guard lock(mutex_);
    opened_ = true;
  }
  for (auto& s : slots_) {
    s.used = s.active = s.noIdent = false; s.identSeq = -1; s.identTries = 0;
    s.relayedPs = s.takenPs = -1; s.haveTaken = false;
    s.haveStats = s.logHave = false; s.lossN = s.lossAt = 0;   // a reopened dongle may have restarted: its link stats start over
  }
  for (int i = 0; i < kSlots; ++i) { frag_[i].clear(); packSeq_[i] = -1; }
  const uint8_t on = 1;
  Send(kCmdPacked, &on, 1);   // full stream reports; a dongle without it ignores the command and sends whole frames
  slotCount_ = 8;
  sentHome_ = -1;               // it may still have a home from before (until it's unplugged): told again
  haveSentTuning_ = false;
  chLogLastMask_ = 0; chLogSamples_ = 0; chLogLossSum_ = {}; chLogOnCount_ = {};
  Send(kCmdInfo, nullptr, 0);   // how many slots it has
  nextLive_ = 0;
  repFw_ = -1; roleTries_ = 0; roleSeq_ = -1; repSeq_ = {-1, -1, -1, -1}; readRole_ = true; nextRep_ = 0;
  rep_ = {};
  satTotals_ = slotTotals_[0] = slotTotals_[1] = heardTotals_ = {};
  repPage0_ = repInWindow_ = false;
  syncSeq_ = syncMode_ = -1; nextSync_ = 0; haveSync_ = false;
  log_(LogLevel::Info, "Doorman Dongle " + serial_ + " opened");
  return true;
}

bool g_doormanInlineIo = false;

void DoormanDongle::StartWriter() {
  writerStop_ = false;
  writeFailed_ = false;
  writer_ = std::thread([this] {
    for (;;) {
      std::array<uint8_t, 65> buf;
      {
        std::unique_lock lock(writeMutex_);
        writeCv_.wait(lock, [&] { return writerStop_ || !writes_.empty(); });
        if (writerStop_) return;
        buf = writes_.front();
        writes_.pop_front();
      }
      if (hid_write(writeDev_, buf.data(), buf.size()) < 0) { writeFailed_ = true; return; }
    }
  });
}

void DoormanDongle::StopWriter() {
  if (writer_.joinable()) {
    {
      std::lock_guard lock(writeMutex_);
      writerStop_ = true;
    }
    writeCv_.notify_all();
    writer_.join();
  }
  if (writeDev_) hid_close(writeDev_);
  writeDev_ = nullptr;
  std::lock_guard lock(writeMutex_);
  writes_.clear();
}

void DoormanDongle::Drop() {
  if (!dev_) return;
  StopWriter();
  // Each slot is forgotten as when its device turns off: plugged back in, the dongle's devices are
  // identified and attached again. Keeping the serial meant nothing re-attached them (listed in
  // SteamVR, never tracked).
  for (int i = 0; i < kSlots; ++i) {
    Slot& s = slots_[i];
    if (s.attached) Detach(i);
    s.serial.clear();
    s.noIdent = false;
    s.identTries = 0;
    s.identSeq = -1;
    s.sensorType = -1;
    s.ringN = s.ringPos = 0;
    s.waiting = false;   // its wait for another dongle ends with this one
    s.waitConfig.clear();
    frag_[i].clear();
    packSeq_[i] = -1;
  }
  for (auto& d : devs_) if (d) { hid_close(d); d = nullptr; }
  dev_ = nullptr;
  {
    std::lock_guard lock(mutex_);
    opened_ = false;
  }
  log_(LogLevel::Info, "Doorman Dongle " + serial_ + " closed");
}

void DoormanDongle::Close() {
  Drop();
  if (opener_.joinable()) opener_.join();   // still opening: waits for it, and closes what it opened
  for (auto& d : openedDevs_) if (d) { hid_close(d); d = nullptr; }
  if (openedWriteDev_) hid_close(openedWriteDev_);
  openedWriteDev_ = nullptr;
  {
    std::lock_guard lock(mutex_);
    for (auto& w : featureWaits_) w->done = true;
    featureWaits_.clear();
  }
  cv_.notify_all();
  for (auto& s : slots_) if (s.worker.joinable()) s.worker.join();
}

void DoormanDongle::Send(uint8_t cmd, const uint8_t* args, size_t n) {
  if (!dev_) return;
  // Every program on the dongle sees every reply, matched by [cmd][seq]: the driver numbers its
  // commands 1..127, scripts 128..191, the dongle manager and installer 192..255, so a reply to one
  // is never taken for the other's (the manager's slots 6-7 read as the driver's 0-5 dropped them all).
  seq_ = uint8_t(seq_ % 127 + 1);
  std::array<uint8_t, 65> buf{0, cmd, seq_};
  std::memcpy(buf.data() + 3, args, std::min<size_t>(n, 62));
  if (writeDev_) {
    {
      std::lock_guard lock(writeMutex_);
      writes_.push_back(buf);
    }
    writeCv_.notify_one();
  } else if (hid_write(dev_, buf.data(), buf.size()) < 0) {
    Drop();
  }
}

void DoormanDongle::Downlink(int slot, const uint8_t* frame, size_t n) {
  uint8_t a[62] = {uint8_t(slot), uint8_t(n)};
  std::memcpy(a + 2, frame, std::min<size_t>(n, 60));
  Send(kCmdDown, a, 2 + std::min<size_t>(n, 60));
}

bool DoormanDongle::TakeChannels(ChannelReport* out) {
  std::lock_guard lock(channelsMutex_);
  if (!channels_) return false;
  *out = *channels_;
  channels_.reset();
  return true;
}

bool DoormanDongle::TakesHome(int channels) const {
  return firmware_ >= 0x002F && channels >= DoormanMinHomeChannels(firmware_);
}

void DoormanDongle::SetHopTuning(const DoormanChannelPolicy::HopTuning& tuning) {
  std::lock_guard lock(mutex_);
  wantTuning_ = tuning;
}

void DoormanDongle::Pump(double now) {
  if (!dev_ && !TakeOpened()) return;   // the transport opens it again when it's listed again
  if (writeFailed_) { Drop(); return; }   // unplugged: the writer saw it first
  for (int i = 0; i < slotCount_; ++i) RunRadioUpdate(i, now);
  if (watchChannels_ && firmware_ >= 0x002F && now >= nextChannels_) {
    nextChannels_ = now + 2.0;   // the dongle's own round
    Send(kCmdChannels, nullptr, 0);
  }
  if (firmware_ >= 0x002F && int(wantHome_) != sentHome_) {
    uint16_t home = wantHome_;
    int channels = 0;
    for (int k = 0; k < 16; ++k) channels += (home >> k) & 1;
    if (!TakesHome(channels)) home = 0xFFFF;   // an older dongle: the transport warns about it
    const uint8_t args[2] = {uint8_t(home), uint8_t(home >> 8)};
    Send(kCmdHome, args, 2);
    sentHome_ = wantHome_;
    char b[96];
    std::snprintf(b, sizeof b, ": home channels %04X", unsigned(home));
    log_(LogLevel::Info, "Doorman Dongle " + serial_ + b);
  }
  if (firmware_ > 0) {
    DoormanChannelPolicy::HopTuning want;
    { std::lock_guard lock(mutex_); want = wantTuning_; }
    const DoormanChannelPolicy::HopTuning def{};
    if (!haveSentTuning_ || want != sentTuning_) {
      if (firmware_ >= 0x0034) {
        const uint8_t flags = uint8_t(0x80u | (want.lowerQuartile ? 1u : 0u) | (want.lockManual ? 2u : 0u));
        const uint8_t args[4] = {
            uint8_t(std::clamp<int>(want.badPct, 2, 25)),
            want.minOn == 0 ? uint8_t(0xFF) : uint8_t(std::clamp<int>(want.minOn, 3, kDoormanChannels)),
            uint8_t(std::clamp<int>(want.everywherePct, 10, 50)),
            flags,
        };
        Send(kCmdHopTuning, args, 4);
        if (haveSentTuning_ || want != def) {
          char minBuf[16];
          if (want.minOn == 0) std::snprintf(minBuf, sizeof minBuf, "auto");
          else std::snprintf(minBuf, sizeof minBuf, "%u", unsigned(args[1]));
          char b[160];
          std::snprintf(b, sizeof b, ": hop tuning bad=+%u%%, min=%s, everywhere=%u%%%s%s", unsigned(args[0]),
                        minBuf, unsigned(args[2]), want.lowerQuartile ? ", clean-baseline" : "",
                        want.lockManual ? ", locked" : "");
          log_(LogLevel::Info, "Doorman Dongle " + serial_ + b);
        }
        sentTuning_ = want;
        haveSentTuning_ = true;
      } else {
        if (want != def && !warnedOldTuning_) {
          warnedOldTuning_ = true;
          log_(LogLevel::Warn, "Doorman Dongle " + serial_ +
                                   ": custom hop thresholds need firmware 0x0034+; update it in the openhouse installer");
        }
        sentTuning_ = want;
        haveSentTuning_ = true;
      }
    }
  }
  if (now >= nextLive_) {
    nextLive_ = now + 0.25;
    for (int page = 0; page < 2; ++page) {   // 6 slots per reply
      const uint8_t first = uint8_t(page * 6);
      Send(kCmdLive, &first, 1);
      liveSeq_[page] = seq_;
    }
  }
  if (now >= nextIds_) {               // which device each slot is paired to: a re-pair can swap it with no gap
    nextIds_ = now + 1.0;
    for (int page = 0; page < 2; ++page) {
      const uint8_t first = uint8_t(page * 6);
      Send(kCmdSlots, &first, 1);
      idsSeq_[page] = seq_;
    }
  }
  if (firmware_ >= 0x0035 && now >= nextSync_) {   // in step with other dongles: once a second
    nextSync_ = now + 1.0;
    Send(kCmdSync, nullptr, 0);
    syncSeq_ = seq_;
  }
  if (now >= nextStats_) {             // one paired slot's counters every 1/kSlots s: each slot once a second
    nextStats_ = now + 1.0 / kSlots;
    for (int k = 0; k < kSlots; ++k) {
      const int i = (statsSlot_ + k) % kSlots;
      if (!slots_[i].used) continue;
      statsSlot_ = (i + 1) % kSlots;
      const uint8_t a = uint8_t(i);
      Send(kCmdStats, &a, 1);
      statsSeq_ = seq_ | (i << 8);
      break;
    }
    RefreshStatsCache(now);
  }
  if (repFw_ != 0 && now >= nextRep_) PollRepeater(now);
  if (now >= nextLinkLog_) {           // each connected slot's link over the last 30 s, for logs sent in by users
    const bool first = nextLinkLog_ == 0;
    nextLinkLog_ = now + 30;
    std::string line;
    for (int i = 0; i < kSlots; ++i) {
      Slot& s = slots_[i];
      const uint32_t taken = s.haveTaken ? s.taken - s.logTaken : 0;   // answers taken from a repeater since the last line
      s.logTaken = s.taken;
      if (!s.active || !s.haveStats) { s.logHave = false; continue; }
      if (s.logHave && !first && s.statsT > s.logT) {
        const double dt = s.statsT - s.logT;
        const uint32_t dp = s.polls - s.logPolls, dok = s.respOk - s.logOk;
        char b[224];
        const int k = std::snprintf(b, sizeof b, "%s slot %d: loss %.1f%%, %.1f kB/s, drops %.1f/s, rssi %d/%d dBm",
                      line.empty() ? "" : ";", i, dp ? 100.0 * (1.0 - double(std::min(dok, dp)) / dp) : 0.0,
                      (s.bytesUp - s.logBytes) / dt / 1000, (s.drops - s.logDrops) / dt, s.rssiD, s.rssiT);
        if (repInWindow_ && k > 0 && size_t(k) < sizeof b)   // only with repeaters: the line is as before without
          std::snprintf(b + k, sizeof b - size_t(k), ", %u answers from a repeater (%.1f%%)", unsigned(taken),
                        dok ? std::min(100.0, 100.0 * taken / dok) : 0.0);
        line += b;
      }
      s.logHave = true; s.logT = s.statsT;
      s.logPolls = s.polls; s.logOk = s.respOk; s.logBytes = s.bytesUp; s.logDrops = s.drops;
    }
    if (!line.empty()) {
      log_(LogLevel::Info, "Doorman Dongle " + serial_ + " link (30 s):" + line);
      if (chLogSamples_ > 0) {
        uint16_t home = sentHome_ >= 0 ? uint16_t(sentHome_) : uint16_t(0xFFFF);
        if (!TakesHome(DoormanPopcount(home))) home = 0xFFFF;
        char hdr[96];
        std::snprintf(hdr, sizeof hdr, " home %04X, mask %04X (%d/%d on), avg loss%%:", unsigned(home),
                      unsigned(chLogLastMask_), DoormanPopcount(chLogLastMask_), DoormanPopcount(home));
        std::string chLine = hdr;
        for (int k = 0; k < kDoormanChannels; ++k) {
          if (!((home >> k) & 1)) continue;
          char e[24];
          if (chLogOnCount_[size_t(k)] > 0) {
            const double avg = double(chLogLossSum_[size_t(k)]) / chLogOnCount_[size_t(k)];
            std::snprintf(e, sizeof e, " %d=%.0f", DoormanHopFreqMHz(k), avg);
          } else {
            std::snprintf(e, sizeof e, " %d=off", DoormanHopFreqMHz(k));
          }
          chLine += e;
        }
        log_(LogLevel::Info, "Doorman Dongle " + serial_ + " channels (30 s):" + chLine);
      }
    }
    chLogSamples_ = 0; chLogLossSum_ = {}; chLogOnCount_ = {};
    repInWindow_ = rep_.role == 0 && rep_.mask;
  }
  {   // names kept on the dongle: writes first, then every paired slot's every 2 s
    std::vector<std::pair<int, std::string>> writes;
    { std::lock_guard lock(mutex_); writes.swap(nameWrites_); }
    for (const auto& [slot, name] : writes) {
      uint8_t a[2 + kNameMax] = {uint8_t(slot), uint8_t(name.size())};
      std::memcpy(a + 2, name.data(), name.size());
      Send(kCmdSetName, a, 2 + name.size());
      slots_[slot].name = name;   // shown at once; the next read confirms it
      nextNames_ = 0;
    }
    if (now >= nextNames_) {
      nextNames_ = now + 2.0;
      for (int i = 0; i < kSlots; ++i) {
        if (!slots_[i].used) { slots_[i].name.clear(); slots_[i].haveName = false; continue; }
        const uint8_t a = uint8_t(i);
        Send(kCmdGetName, &a, 1);
        slots_[i].nameSeq = seq_;
      }
    }
  }
  std::optional<int> pair;
  int pairSlot = -1;
  std::deque<std::pair<int, std::vector<uint8_t>>> downs;
  struct Request { int slot; uint8_t id, tag; };
  std::vector<Request> requests;
  {
    std::lock_guard lock(mutex_);
    pair.swap(pairMs_);
    pairSlot = pairSlot_;
    // The main MCU's answers carry no id and the radio tags them in order, so an answer to a write
    // must not land while a read waits: writes to a device wait for its read's answer, and a read
    // waits 50 ms after a write (time for the write's answer, if there is one).
    std::array<bool, kSlots> reading{};
    for (auto& w : featureWaits_)
      if (w->sent && !w->done && w->slot >= 0 && w->slot < kSlots) reading[w->slot] = true;
    for (auto it = downlinks_.begin(); it != downlinks_.end();) {
      if (it->first >= 0 && it->first < kSlots && reading[it->first]) { ++it; continue; }
      if (it->first >= 0 && it->first < kSlots) readsAfter_[it->first] = now + 0.05;
      downs.push_back(std::move(*it));
      it = downlinks_.erase(it);
    }
    for (auto& w : featureWaits_)
      if (!w->sent && !(w->slot >= 0 && w->slot < kSlots && now < readsAfter_[w->slot])) {
        w->sent = true;
        w->tag = nextTag_++;
        requests.push_back({w->slot, w->id, w->tag});
      }
  }
  if (pair) {
    // [secs][slot + 1] (0: the first free slot; older dongle firmware ignores it)[any: 0][replace: 1]. SteamVR's
    // pairing always replaces: with every slot's device on, the one connected last gives its slot up (0x003C+).
    const uint8_t args[4] = {uint8_t(std::clamp((*pair + 999) / 1000, 0, 255)), uint8_t(pairSlot + 1), 0, 1};
    Send(kCmdPair, args, sizeof args);
  }
  for (auto& [slot, frame] : downs) {
    Downlink(slot, frame.data(), frame.size());
    if (slot >= 0 && slot < kSlots) slots_[slot].hostBusyT = now;
  }
  for (const auto& r : requests) {
    const uint8_t f[3] = {0xC5, r.tag, r.id};   // the radio answers [0xC4][tag][reply]
    Downlink(r.slot, f, 3);
    if (r.slot >= 0 && r.slot < kSlots) slots_[r.slot].hostBusyT = slots_[r.slot].mcuBusyT = now;
  }
  for (int i = 0; i < kSlots; ++i) {
    Slot& s = slots_[i];
    WatchSilent(i, now);
    WatchLight(i, now);
    if (s.workerDone) {
      s.worker.join();
      s.workerDone = false;
      if (s.serial.empty() && !s.fetchedSerial.empty()) {
        s.serial = s.fetchedSerial;
        s.gyro = s.fetchedGyro;
        s.accel = s.fetchedAccel;
      }
      if (s.sensorType < 0) s.sensorType = s.fetchedSensorType;
      if (s.active && !s.serial.empty() && !s.attached) {
        std::string config = s.fetchedConfig;
        if (config.empty()) config = UsbTransport::LoadSteamConfig(steamConfigDir_, s.serial);
        Attach(i, config);
      }
    }
    if (s.attached && carriers_ && carriers_->Wired(s.serial)) {   // plugged in by USB: the cable carries it
      std::string config = s.fetchedConfig;
      if (config.empty()) config = UsbTransport::LoadSteamConfig(steamConfigDir_, s.serial);
      Detach(i, /*handedOver=*/true);
      Attach(i, config);   // waits (Take says USB) until it's unplugged
    }
    if (s.waiting && s.active && !s.attached) Attach(i, s.waitConfig);   // has the other carrier let go?
    // Its radio's firmware, once per device (logged, and the overlay warns when it's old).
    // An old one is asked again every 10 s: updated by an app while the driver ran (a Valve radio's restart is too
    // short to see it gone), it kept its old version and SteamVR kept showing an update.
    const bool recheck = s.active && s.radio && RadioOutdated(s.radio) &&
                         (s.job.state == RadioUpdateState::None || s.job.state == RadioUpdateState::Done || s.job.state == RadioUpdateState::Failed) &&
                         now - s.radioAskT > 10.0;
    if (recheck) { s.radioAskT = now; const uint8_t ask[2] = {0xF0, 'X'}; Downlink(i, ask, sizeof ask); }
    if (s.active && !s.serial.empty() && !s.radio && s.radioTries < 5 && now - s.radioAskT > 3.0) {
      s.radioAskT = now;
      ++s.radioTries;
      const uint8_t ask[2] = {0xF0, 'X'};
      Downlink(i, ask, sizeof ask);
    }
    if (s.active && s.serial.empty() && s.noIdent && !s.worker.joinable() && now - s.identAskT > 5.0) {
      s.identAskT = now;
      StartConfigFetch(i);   // retried every 5 s until the device answers
    } else if (s.active && s.serial.empty() && !s.noIdent && !s.worker.joinable() && now - s.identAskT > 0.5) {
      s.identAskT = now;
      if (++s.identTries > 4) { s.noIdent = true; s.identAskT = -1e9; continue; }   // no 'H': identify it from its config
      const uint8_t a = uint8_t(i);
      Send(kCmdIdent, &a, 1);
      s.identSeq = seq_;
    }
  }
  if (!dev_) return;
  auto drain = [&](hid_device_* dev) {
    uint8_t buf[2][64];
    int n[2] = {0, 0}, cur = 0;
    n[cur] = hid_read(dev, buf[cur], 64);
    for (int count = 0; n[cur] > 0 && count < 64; ++count) {
      const int next = cur ^ 1;
      n[next] = hid_read(dev, buf[next], 64);
      OnReport(now, buf[cur], n[cur], n[next] <= 0);
      cur = next;
    }
    return n[cur] >= 0;
  };
  for (auto* d : devs_)
    if (d && !drain(d)) { Drop(); return; }
}

void DoormanDongle::OnReport(double t, const uint8_t* r, int n, bool last) {
  if (n < 3) return;
  if (r[0] == 0x82 && n >= 5) {
    // Packed (cmd 0x37): the slot's [len][frame] items back to back across reports. A missing report
    // (seq gap) loses what was being put together; reading starts again where an item begins.
    const int slot = r[1], len = std::min<int>(r[2], n - 5), seq = r[3], first = r[4];
    if (slot >= kSlots) return;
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
      const int fl = buf[i];
      if (!fl) { buf.clear(); packSeq_[slot] = -1; return; }   // never sent: out of step
      OnFrame(slot, t, buf.data() + i + 1, fl, last && i + 1 + fl >= buf.size());
      i += 1 + fl;
    }
    buf.erase(buf.begin(), buf.begin() + long(i));
    return;
  }
  if (r[0] == 0x80 || r[0] == 0x81) {
    const int slot = r[1], len = std::min<int>(r[2], n - 3);
    if (slot >= kSlots) return;
    auto& frag = frag_;   // this dongle's own: another dongle's reports come in between
    const uint8_t* body = r + 3;
    if (r[0] == 0x81) {
      frag[slot].insert(frag[slot].end(), body, body + len);
      // The first buffered byte is the frame's length (protocol.md: a fragment carries the raw
      // bytes of [len][frame]). A fragment that brought none — its start was lost, or a short
      // report — leaves the accumulator empty, and reading its first byte there is past the end.
      if (!frag[slot].empty() && frag[slot].size() >= size_t(1 + frag[slot][0])) {
        OnFrame(slot, t, frag[slot].data() + 1, frag[slot][0], last);
        frag[slot].clear();
      }
      return;
    }
    frag[slot].clear();
    for (int i = 0; i < len && i + 1 + body[i] <= len;) {
      const int fl = body[i];
      if (!fl) break;
      OnFrame(slot, t, body + i + 1, fl, last && i + 1 + fl >= len);
      i += 1 + fl;
    }
    return;
  }
  const uint8_t* d = r + 3;
  const int livePage = r[1] == liveSeq_[0] ? 0 : r[1] == liveSeq_[1] ? 1 : -1;
  if (r[0] == kCmdLive && r[2] == 0 && n >= 63 && livePage >= 0) {
    liveSeq_[livePage] = -1;
    for (int i = livePage * 6; i < kSlots && i < livePage * 6 + 6; ++i) {
      const uint8_t* e = d + (i - livePage * 6) * 10;
      Slot& s = slots_[i];
      s.used = e[0] & 1;
      const bool active = (e[0] & 2) != 0;
      if (s.active && !active) ResetSlot(i);
      s.active = active;
    }
  } else if (r[0] == kCmdSlots && r[2] == 0 && n >= 63 && (r[1] == idsSeq_[0] || r[1] == idsSeq_[1])) {
    const int page = r[1] == idsSeq_[0] ? 0 : 1;
    idsSeq_[page] = -1;
    for (int i = page * 6; i < kSlots && i < page * 6 + 6; ++i) {
      const uint8_t* e = d + (i - page * 6) * 10;
      Slot& s = slots_[i];
      if (!e[0]) { s.havePairId = false; continue; }   // not paired
      std::array<uint8_t, 8> id;
      std::memcpy(id.data(), e + 2, 8);
      if (s.havePairId && id != s.pairId) {
        log_(LogLevel::Info, "Doorman Dongle " + serial_ + " slot " + std::to_string(i) + ": paired to another device" +
                                 (s.serial.empty() ? std::string() : " (was " + s.serial + ")"));
        ResetSlot(i);
      }
      s.pairId = id;
      s.havePairId = true;
    }
  } else if (r[0] == kCmdSync && syncSeq_ >= 0 && r[1] == (syncSeq_ & 0xff)) {
    syncSeq_ = -1;
    if (r[2] == 0 && n >= 3 + 34) OnSyncStatus(t, d);
  } else if (r[0] == kCmdStats && r[2] == 0 && n >= 63 && statsSeq_ >= 0 && r[1] == (statsSeq_ & 0xff)) {
    Slot& s = slots_[statsSeq_ >> 8];
    statsSeq_ = -1;
    uint32_t v[15];
    std::memcpy(v, d, sizeof v);
    // A dongle that restarted (reset, replugged) counts from 0 again: against the old totals the
    // first rates came out as ~4e9 (140,000 kB/s, 143M drops/s in the 30 s line). Both start over.
    if (v[0] < s.polls || v[1] < s.respOk || v[5] < s.framesUp || v[6] < s.bytesUp || v[7] < s.drops) {
      s.haveStats = s.logHave = false;
      s.lossN = s.lossAt = 0;
    }
    if (s.haveStats && t > s.statsT) {
      const double dt = t - s.statsT;
      const uint32_t dp = v[0] - s.polls, dok = v[1] - s.respOk;
      s.fps = (v[5] - s.framesUp) / dt;
      s.kBps = (v[6] - s.bytesUp) / dt / 1000;
      s.dps = (v[7] - s.drops) / dt;
      s.lossPolls[size_t(s.lossAt)] = dp; s.lossOk[size_t(s.lossAt)] = std::min(dok, dp);
      s.lossAt = (s.lossAt + 1) % Slot::kLossWindow;
      s.lossN = std::min(s.lossN + 1, Slot::kLossWindow);
      uint64_t polls = 0, ok = 0;
      for (int k = 0; k < s.lossN; ++k) { polls += s.lossPolls[size_t(k)]; ok += s.lossOk[size_t(k)]; }
      s.loss = polls ? 100.0 * (1.0 - double(ok) / double(polls)) : -1;
    }
    if (s.haveStats && t > s.statsT) {
      s.pollsPs = (v[0] - s.polls) / (t - s.statsT);
      s.okPs = (v[1] - s.respOk) / (t - s.statsT);
    }
    s.haveStats = true; s.statsT = t;
    std::copy(std::begin(v), std::end(v), s.raw.begin());
    s.polls = v[0]; s.respOk = v[1]; s.framesUp = v[5]; s.bytesUp = v[6]; s.drops = v[7];
    s.rssiD = -std::abs(int32_t(v[10])); s.rssiT = -std::abs(int32_t(v[11]));   // dongle keeps magnitudes
  } else if (r[0] == kCmdRole && r[1] == roleSeq_) {
    roleSeq_ = -1;
    if (r[2] == 1) { repFw_ = 0; return; }   // unknown command: firmware without repeaters
    if (r[2] != 0 || n < 15) return;
    repFw_ = 1;
    readRole_ = false;
    const int running = d[11];
    const bool autoRole = d[0] == 0 && running == 1;   // a repeater on its own: the main it chose comes with 0x3D
    const uint32_t mainBase = autoRole ? rep_.mainBase : Rd32(d + 2);
    if (running != rep_.role || (running == 1 && !autoRole && (d[1] != rep_.id || mainBase != rep_.mainBase))) {
      char b[96];
      if (running == 1) std::snprintf(b, sizeof b, ": repeater %d of the main with network base %08X", d[1], unsigned(mainBase));
      else std::snprintf(b, sizeof b, ": main, repeaters in use 0x%X", d[10]);
      log_(LogLevel::Info, "Doorman Dongle " + serial_ + b);
      rep_ = {};
      for (auto& s : slots_) { s.relayedPs = s.takenPs = -1; s.haveTaken = false; }
      repLogged_ = {}; repLogged_.mask = running == 0 ? d[10] : 0;   // what that line said: changes from it are logged
      repPage0_ = false; repLogNext_ = 0; repNoSerialT_ = -1;
    }
    rep_.role = running; rep_.autoRole = autoRole; if (!autoRole) rep_.id = d[1]; rep_.mainBase = mainBase; rep_.netBase = Rd32(d + 6); rep_.mask = d[10];
    nextRep_ = 0;
  } else if ((r[0] == kCmdRepStatus || r[0] == kCmdRelay) && r[2] == 0 && n >= 63 &&
             std::find(repSeq_.begin(), repSeq_.end(), r[1]) != repSeq_.end()) {
    const int kind = int(std::find(repSeq_.begin(), repSeq_.end(), r[1]) - repSeq_.begin());
    repSeq_[size_t(kind)] = -1;
    OnRepeaterReply(t, r[0], kind, d);
  } else if (r[0] == kCmdGetName) {
    for (auto& s : slots_) {
      if (s.nameSeq != r[1]) continue;
      s.nameSeq = -1;
      s.haveName = r[2] == 0;   // older firmware: not a command it knows
      if (s.haveName) s.name.assign(reinterpret_cast<const char*>(d + 1), std::min<size_t>(d[0], kNameMax));
      break;
    }
  } else if (r[0] == kCmdInfo && n >= 64 && std::memcmp(r + 3, "OHDG", 4) == 0) {
    slotCount_ = r[63] >= 1 && r[63] <= kSlots ? r[63] : 8;
    board_ = r[3 + 57];   // 0 from firmware before 0x002A: 8 slots
    const int firmware = r[7] | r[8] << 8;
    if (firmware != firmware_) {
      firmware_ = firmware;
      haveSentTuning_ = false;
      char b[160];
      std::snprintf(b, sizeof b, ": firmware 0x%04X%s", firmware,
                    DongleOutdated(firmware) ? " (not this openhouse's; the Doorman Firmware Updater installs it)" : "");
      log_(DongleOutdated(firmware) ? LogLevel::Warn : LogLevel::Info, "Doorman Dongle " + serial_ + b);
      if (firmware >= 0x002C) Send(kCmdRadios, nullptr, 0);   // the radios it remembers, devices off too
    }
  } else if (r[0] == kCmdChannels && r[2] == 0 && n >= 37) {
    ChannelReport c;
    c.mask = uint16_t(d[0] | d[1] << 8);
    for (int k = 0; k < kDoormanChannels; ++k) c.loss[size_t(k)] = d[18 + k];
    chLogLastMask_ = c.mask;
    ++chLogSamples_;
    for (int k = 0; k < kDoormanChannels; ++k) {
      if ((c.mask >> k) & 1) {
        chLogLossSum_[size_t(k)] += c.loss[size_t(k)];
        ++chLogOnCount_[size_t(k)];
      }
    }
    std::lock_guard lock(channelsMutex_);
    channels_ = c;
  } else if (r[0] == kCmdHome && r[2] != 0) {
    log_(LogLevel::Warn, "Doorman Dongle " + serial_ + ": home channels refused (status " + std::to_string(r[2]) + ")");
  } else if (r[0] == kCmdHopTuning && r[2] != 0) {
    log_(LogLevel::Warn, "Doorman Dongle " + serial_ + ": hop tuning refused (status " + std::to_string(r[2]) + ")");
  } else if (r[0] == kCmdRadios && r[2] == 0) {
    const int count = std::min<int>(d[0], kSlots);
    for (int i = 0; i < count; ++i) {
      uint32_t v;
      std::memcpy(&v, d + 1 + 4 * i, 4);
      slots_[size_t(i)].storedRadio = v;
      if (v && !slots_[size_t(i)].active) {
        char b[160];
        std::snprintf(b, sizeof b, " slot %d: radio 0x%08X (remembered)%s", i, unsigned(v), RadioOutdated(v) ? ", not this openhouse's" : "");
        log_(RadioOutdated(v) ? LogLevel::Warn : LogLevel::Info, "Doorman Dongle " + serial_ + b);
      }
    }
  } else if (r[0] == kCmdIdent && n >= 19) {
    for (int i = 0; i < kSlots; ++i) {
      Slot& s = slots_[i];
      if (s.identSeq != r[1]) continue;
      s.identSeq = -1;
      if (r[2] == 0 && d[0] == 'H') { if (s.active) OnIdent(i, d, 16); }
      else if (r[2] == 0 && d[0] == 0) {   // the device sent no 'H': not our firmware
        s.noIdent = true;
        s.identAskT = -1e9;                 // read its config now: the 5 s is only between retries
      }
      break;
    }
  }
}

// Sent once a second. Until the role is known: 0x3F, whose answer also shows whether the firmware has
// repeaters. Then 0x3D page 0, whose role byte shows a role change (the role is then read again), and: on a
// main, 0x3E page 0 (per repeater) and page 1 (per slot, 6 slots per reply, alternating between slots 0-5 and
// 4-9 when 6-9 are paired); on a repeater, 0x3D page 1 (the slots it hears).
// None of these reads resets a counter.
void DoormanDongle::PollRepeater(double now) {
  nextRep_ = now + 1.0;
  if (readRole_) {
    if (repFw_ < 0 && ++roleTries_ > 5) { repFw_ = 0; return; }   // no answer in 5 tries: stop asking
    const uint8_t a = 0xFF;   // 0xFF: read only
    Send(kCmdRole, &a, 1);
    roleSeq_ = seq_;
    return;
  }
  LogRepeaters(now);   // from the replies to the last round
  const uint8_t p0[2] = {0, 0}, p1 = 1;
  Send(kCmdRepStatus, p0, 1);
  repSeq_[0] = seq_;
  if (rep_.role == 1) {
    Send(kCmdRepStatus, &p1, 1);
    repSeq_[1] = seq_;
    return;
  }
  Send(kCmdRelay, p0, 2);
  repSeq_[1] = seq_;
  if (autoMask_) {                         // repeaters that joined on their own: who they are
    const uint8_t a2[2] = {2, 0};
    Send(kCmdRelay, a2, 2);
    repSeq_[3] = seq_;
  }
  if (!rep_.mask) return;
  bool high = false;
  for (int i = 6; i < kSlots; ++i) high |= slots_[i].used;
  relayFirst_ = high && relayFirst_ == 0 ? 4 : 0;
  const uint8_t a[2] = {1, uint8_t(relayFirst_)};
  Send(kCmdRelay, a, 2);
  repSeq_[2] = seq_;
}

bool DoormanDongle::Rates(Totals& last, double t, const uint32_t* v, int n, double* rates) {
  bool ok = last.have && last.role == rep_.role && t > last.t;
  for (int i = 0; ok && i < n; ++i)
    if (v[i] < last.v[size_t(i)]) { ok = false; readRole_ = true; }   // a total went down: restarted, maybe in a new role
  for (int i = 0; i < n; ++i) {
    if (ok) rates[i] = double(v[i] - last.v[size_t(i)]) / (t - last.t);
    last.v[size_t(i)] = v[i];
  }
  last.have = true; last.role = rep_.role; last.t = t;
  return ok;
}

void DoormanDongle::OnRepeaterReply(double t, uint8_t cmd, int kind, const uint8_t* d) {
  if (cmd == kCmdRepStatus && kind == 0) {   // 0x3D page 0
    if (d[0] != rep_.role) readRole_ = true;   // the role changed: read it again (0x3F)
    if (rep_.role == 1) {
      rep_.following = d[1] != 0;
      rep_.mainRssi = d[16] ? -int(d[16]) : 0;
      rep_.state = firmware_ >= 0x0032 ? d[30] : -1;
      if (firmware_ >= 0x0032 && Rd32(d + 17)) { rep_.mainBase = Rd32(d + 17); rep_.id = d[2]; }   // the main it chose itself
    }
  } else if (cmd == kCmdRepStatus && rep_.role == 1) {   // 0x3D page 1: per slot RESPs heard (from 1), -dBm (from 41)
    uint32_t v[kSlots];
    double r[kSlots];
    for (int i = 0; i < kSlots; ++i) v[i] = Rd32(d + 1 + 4 * i);
    const bool ok = Rates(heardTotals_, t, v, kSlots, r);
    for (int i = 0; i < kSlots; ++i) {
      rep_.heardPerSec[size_t(i)] = ok ? r[i] : 0;
      rep_.heardRssi[size_t(i)] = d[41 + i] ? -int(d[41 + i]) : 0;
    }
  } else if (cmd == kCmdRelay && kind == 1 && rep_.role == 0) {   // 0x3E page 0: per repeater
    rep_.mask = d[33];
    rep_.relaying = d[36] == 1;
    rep_.uselessFor = d[37];
    autoMask_ = firmware_ >= 0x0032 ? d[38] & 3 : 0;
    for (int k = 0; k < 2; ++k) autoBase_[size_t(k)] = autoMask_ >> k & 1 ? Rd32(d + 39 + 4 * k) : 0;
    repPage0_ = true;
    repInWindow_ |= rep_.mask != 0;
    uint32_t v[4];
    double r[4];
    for (int k = 0; k < 2; ++k) { v[2 * k] = Rd32(d + 1 + 16 * k); v[2 * k + 1] = Rd32(d + 1 + 16 * k + 4); }   // asked, SREPs
    const bool ok = Rates(satTotals_, t, v, 4, r);
    rep_.repeaters.clear();
    for (int k = 0; k < 2; ++k) {
      if (!(rep_.mask >> k & 1)) continue;
      DoormanRepeaterStatus::Repeater x;
      x.id = k;
      const uint32_t ms = Rd32(d + 1 + 16 * k + 12);
      x.lastAnswer = ms == 0xFFFFFFFFu ? -1 : ms / 1000.0;
      x.answering = ms < 5000;
      if (ok) { x.asksPerSec = r[2 * k]; x.answersPerSec = r[2 * k + 1]; }
      x.wireless = autoMask_ >> k & 1;
      if (firmware_ >= 0x0032 && d[52 + k]) x.heardRssi = -int(d[52 + k]);
      if (x.wireless) {   // what page 2 said last, if it's the same repeater
        const auto& w = autoInfo_[size_t(k)];
        if (w.base == Rd32(d + 39 + 4 * k)) { x.serial = w.serial; x.board = w.board; x.firmware = w.firmware; x.state = w.state; x.hearsMainRssi = w.hearsMain; }
      }
      rep_.repeaters.push_back(x);
    }
    if (!rep_.mask)
      for (auto& s : slots_) s.relayedPs = s.takenPs = -1;
  } else if (cmd == kCmdRelay && kind == 3 && rep_.role == 0) {   // 0x3E page 2: repeaters that joined on their own
    for (int k = 0; k < 2; ++k) {
      const uint8_t* e = d + 1 + 20 * k;   // base, id x8, board, fw x2, -dBm of the main, LED state, -dBm at the main, 0.1 s
      auto& w = autoInfo_[size_t(k)];
      w = {};
      w.base = Rd32(e);
      if (!w.base) continue;
      char b[9];
      std::snprintf(b, sizeof b, "%08X", unsigned(Rd32(e + 4)));
      if (Rd32(e + 4)) w.serial = b;
      w.board = e[12]; w.firmware = e[13] | e[14] << 8; w.state = e[16]; w.hearsMain = e[15] ? -int(e[15]) : 0;
      for (auto& x : rep_.repeaters)
        if (x.id == k && x.wireless) { x.serial = w.serial; x.board = w.board; x.firmware = w.firmware; x.state = w.state; x.hearsMainRssi = w.hearsMain; }
    }
  } else if (cmd == kCmdRelay && kind == 2 && rep_.role == 0) {   // 0x3E page 1: 6 slots from relayFirst_
    const int first = relayFirst_;
    uint32_t v[12];
    double r[12];
    for (int k = 0; k < 6; ++k) { v[2 * k] = Rd32(d + 1 + 9 * k); v[2 * k + 1] = Rd32(d + 1 + 9 * k + 4); }   // relayed, taken
    for (int k = 0; k < 6; ++k) {   // the total for the 30 s line, counted from when it's first seen or went down
      Slot& s = slots_[first + k];
      if (!s.haveTaken || v[2 * k + 1] < s.taken) s.logTaken = v[2 * k + 1];
      s.taken = v[2 * k + 1]; s.haveTaken = true;
    }
    if (!Rates(slotTotals_[first / 4], t, v, 12, r)) return;
    for (int k = 0; k < 6; ++k) { slots_[first + k].relayedPs = r[2 * k]; slots_[first + k].takenPs = r[2 * k + 1]; }
  }
}

// A main's repeaters joining and leaving, and relaying starting and stopping: one line when that changes, at
// most every 30 s (relaying can go on and off within seconds), with the state then. A repeater that joined on
// its own is named by its serial, which comes a few seconds after it joined: a line waits up to 8 s for it.
void DoormanDongle::LogRepeaters(double now) {
  if (rep_.role != 0 || !repPage0_) return;
  RepLog cur;
  cur.mask = rep_.mask;
  cur.relaying = rep_.mask && rep_.relaying;
  bool noSerial = false;
  for (const auto& x : rep_.repeaters) {
    if (x.id < 0 || x.id > 1) continue;
    const size_t k = size_t(x.id);
    cur.base[k] = x.wireless ? autoBase_[k] : 0;
    cur.serial[k] = !x.serial.empty() || cur.base[k] != repLogged_.base[k] ? x.serial : repLogged_.serial[k];
    noSerial |= x.wireless && x.serial.empty();
  }
  if (!noSerial) repNoSerialT_ = -1;
  else if (repNoSerialT_ < 0) repNoSerialT_ = now;
  if (cur.mask == repLogged_.mask && cur.relaying == repLogged_.relaying && cur.base == repLogged_.base) {
    repLogged_.serial = cur.serial;   // (one known only now: for the line when it leaves)
    return;
  }
  if (now < repLogNext_ || (noSerial && now - repNoSerialT_ < 8)) return;
  const auto named = [](const std::string& s) { return s.empty() ? std::string() : " (" + s + ")"; };
  char b[48];
  std::snprintf(b, sizeof b, ": repeaters in use 0x%X", unsigned(cur.mask));
  std::string line = "Doorman Dongle " + serial_ + b;
  for (size_t k = 0; k < 2; ++k) {
    const bool is = cur.mask >> k & 1, was = repLogged_.mask >> k & 1;
    const bool other = is && was && cur.base[k] != repLogged_.base[k] && repLogged_.base[k];   // another one took its id
    const std::string id = ", repeater " + std::to_string(k);
    if (was && (!is || other)) line += id + named(repLogged_.serial[k]) + " left";
    if (is) line += id + named(cur.serial[k]) + (!was || other ? " joined" : "");
  }
  if (cur.mask) line += cur.relaying ? ", relaying" : ", standby";
  log_(LogLevel::Info, line);
  repLogged_ = cur;
  repLogNext_ = now + 30;
}

void DoormanDongle::SyncTiming::Observe(uint8_t value) {
  changes += value != latest;
  latest = value;
  low = std::min(low, value);
  high = std::max(high, value);
}

// cmd 0x44 (doorman/dongle-fw/src/link.c): [mode 0 alone / 1 leading / 2 following][rank][cycle]
// [slot/8 us][count][error s16][corrections u32][leader lost u32][leader base u32][beacon lag][heard]
// [listen windows u32][windows with an accepted leader beacon u32][cycle restarts u32][repeater reserve/8 us]
void DoormanDongle::OnSyncStatus(double now, const uint8_t* d) {
  const int mode = d[0];
  int16_t err;
  std::memcpy(&err, d + 5, 2);
  const uint32_t root = Rd32(d + 15);
  const SyncCounts counts{Rd32(d + 21), Rd32(d + 25), Rd32(d + 11), Rd32(d + 29)};
  const std::string who = "Doorman Dongle " + serial_;
  if (haveSync_) {
    if (counts.lost > syncCounts_.lost)
      log_(LogLevel::Warn, who + ": lost the leading dongle's timing" + (counts.lost - syncCounts_.lost > 1 ? " (" + std::to_string(counts.lost - syncCounts_.lost) + " times)" : std::string()) +
                               ", on its own until it hears it again");
    if (counts.behind > syncCounts_.behind)
      log_(LogLevel::Warn, who + ": its cycle fell behind and restarted" +
                               (counts.behind - syncCounts_.behind > 1 ? " (" + std::to_string(counts.behind - syncCounts_.behind) + " times)" : std::string()) + " while in step");
  }
  if (!haveSync_ || mode != syncMode_ || (mode == 2 && root != syncRoot_)) {
    char b[160];
    if (mode == 1) std::snprintf(b, sizeof b, ": in step, leading (%u other dongle%s, slot %u us x %u)", unsigned(d[20]), d[20] == 1 ? "" : "s",
                                 unsigned(d[3]) * 8u, unsigned(d[4]));
    else if (mode == 2) std::snprintf(b, sizeof b, ": in step, following the dongle with network base %08X (rank %u, error %+d us)",
                                      unsigned(root), unsigned(d[1]), int(err));
    else std::snprintf(b, sizeof b, ": on its own (no other dongle in step)");
    if (haveSync_ || mode != 0) log_(LogLevel::Info, who + b);
  }
  const bool reset = !haveSync_ || counts.windows < syncCounts_.windows || counts.heard < syncCounts_.heard ||
                     counts.lost < syncCounts_.lost || counts.behind < syncCounts_.behind;
  const uint8_t slot = d[3], reserve = d[33];   // applied by the leader, last accepted beacon on the follower
  if (!reset) {
    // Polling at 1 Hz undercounts timing changes that happen between replies.
    syncSlot_.Observe(slot);
    syncReserve_.Observe(reserve);
  }
  const bool logDue = !reset && now >= nextSyncLog_;
  if (logDue) {
    if (mode == 1 || mode == 2) {
      char windows[96] = "";
      if (mode == 2)
        std::snprintf(windows, sizeof windows, ", %u listen windows, %u with leader beacon",
                      unsigned(counts.windows - syncLogBase_.windows), unsigned(counts.heard - syncLogBase_.heard));
      const auto timingSuffix = [](const SyncTiming& timing) -> std::string {
        if (!timing.changes) return {};
        char details[48];
        std::snprintf(details, sizeof details, " (%u-%u us, %u change%s)", unsigned(timing.low) * 8u,
                      unsigned(timing.high) * 8u, timing.changes, timing.changes == 1 ? "" : "s");
        return details;
      };
      char b[320];
      std::snprintf(b, sizeof b, " sync (30 s): %s%s, %u sync losses, %u cycle restarts,"
                                " shared slot %u us x %u%s, repeater reserve %u us%s",
                    mode == 2 ? "following" : "leading", windows, unsigned(counts.lost - syncLogBase_.lost),
                    unsigned(counts.behind - syncLogBase_.behind), unsigned(slot) * 8u, unsigned(d[4]),
                    timingSuffix(syncSlot_).c_str(), unsigned(reserve) * 8u, timingSuffix(syncReserve_).c_str());
      log_(LogLevel::Info, who + b);
    }
  }
  if (reset || (logDue && (mode == 1 || mode == 2))) {   // out of step at the mark: the interval runs on to the next line
    syncLogBase_ = counts;
    syncSlot_ = {slot, slot, slot};
    syncReserve_ = {reserve, reserve, reserve};
    nextSyncLog_ = now + 30;
  }
  haveSync_ = true; syncMode_ = mode; syncCounts_ = counts; syncRoot_ = root;
}

void DoormanDongle::OnFrame(int slot, double t, const uint8_t* f, int n, bool last) {
  Slot& s = slots_[slot];
  if (f[0] == 'p' || f[0] == 'q' || f[0] == 's') {
    if (s.silentStage)
      log_(LogLevel::Warn, "Doorman Dongle " + serial_ + " slot " + std::to_string(slot) + ": data back after " +
                                  std::to_string(int(t - s.lastDataT)) + " s");
    s.silentStage = 0;
    s.lastDataT = t;
    if (!s.streamed) s.lastLightT = std::max(s.lastLightT, t);   // (WatchLight: no light yet counts from here)
    s.streamed = true;
  }
  if (f[0] == 0xF0 && n >= 6 && f[1] == 'X') { OnRadioStatus(slot, f, n); return; }   // older radios: version only
  if (f[0] == 0xF0 && n >= 3 && (f[1] == 'Y' || f[1] == 'Z' || f[1] == '[' || f[1] == 'R')) { OnAirReply(slot, t, f, n); return; }
  if (f[0] == 0xF0 && n >= 2 && (f[1] == 'Q' || f[1] == 'A' || f[1] == 'q')) return;   // low-latency / late-answers / testing acks: the dongle tracks them
  // A radio too old for this dongle's air codec: its device is listed but not tracked (its data
  // can't be trusted) until the radio is updated.
  if (radio::Incompatible(s.radio) && (f[0] == 'p' || f[0] == 'q' || f[0] == 's')) return;
  switch (f[0]) {
    case 0xC4: {
      if (n < 2) return;
      std::lock_guard lock(mutex_);
      for (auto& w : featureWaits_) {
        if (w->slot != slot || !w->sent || w->done || w->tag != f[1]) continue;
        w->reply.assign(1, w->id);
        w->reply.insert(w->reply.end(), f + 2, f + n);
        w->done = true;
        cv_.notify_all();
        break;
      }
      return;
    }
    case 'H':
      OnIdent(slot, f, n);
      return;
    case 'p': {
      if (n != 18) return;
      CheckImuStream(slot, t, f);
      std::memcpy(s.ring[s.ringPos].data(), f + 1, 17);
      if (s.ringN == 0) s.ring[1] = s.ring[2] = s.ring[0];
      s.ringPos = (s.ringPos + 1) % 3;
      s.ringN = std::min(s.ringN + 1, 3);
      if (!s.attached) return;
      uint8_t rep[1 + 3 * 17] = {0x20};
      for (int k = 0; k < 3; ++k) std::memcpy(rep + 1 + 17 * k, s.ring[k].data(), 17);
      capture_->WriteReport(t - kExtraLatency, s.epImu, last, rep, sizeof rep);
      decoder_->OnReport(t - kExtraLatency, s.epImu, last, rep, sizeof rep);
      return;
    }
    case 'q': {
      s.lastLightT = t; s.streamedLight = true; s.lightRejoined = false;
      if (!s.attached || n < 9 || (n - 1) % 8 || n > 57) return;
      uint8_t rep[0x39];
      std::memset(rep, 0xff, sizeof rep);
      rep[0] = 0x21;
      std::memcpy(rep + 1, f + 1, size_t(n - 1));
      capture_->WriteReport(t, s.epOpt, last, rep, sizeof rep);
      decoder_->OnReport(t, s.epOpt, last, rep, sizeof rep);
      return;
    }
    case 's': {   // LH2 stream: wired 0x28 is [0x28][len][stream]
      s.lastLightT = t; s.streamedLight = true; s.lightRejoined = false;
      if (!s.attached || n < 2) return;
      uint8_t rep[64] = {0x28, uint8_t(std::min(n - 1, 62))};
      std::memcpy(rep + 2, f + 1, rep[1]);
      capture_->WriteReport(t, s.epOpt, last, rep, sizeof rep);
      decoder_->OnReport(t, s.epOpt, last, rep, sizeof rep);
      return;
    }
    case 't': {   // a main firmware the radio answered 'u' 3 sends its input as 't' [kind][report]
      if (n < 3) return;                     // 't' [kind] alone sets the mode
      if (f[1] == 0 || f[1] == 1) {          // the radio files these as its 'Q' / 'n' (radio 1632527453, 0x8b64)
        uint8_t g[80];                       // DMB_MAXF: a radio frame's longest
        const int m = std::min(n - 1, int(sizeof g));
        g[0] = f[1] == 0 ? 'Q' : 'n';
        std::memcpy(g + 1, f + 2, size_t(m - 1));
        OnFrame(slot, t, g, m, last);
        return;
      }
      if (f[1] != 2 || !s.attached) return;
      // 2: the mapped-input record, which a wired device sends in type 0x0900 ([3] length, record from [4]).
      // An EOZ glove's is 25 bytes.
      uint8_t rep[64] = {0x01, 0x00, 0x09, uint8_t(std::min(n - 2, 60))};
      std::memcpy(rep + 4, f + 2, rep[3]);
      capture_->WriteReport(t, s.epBtn, last, rep, sizeof rep);
      decoder_->OnReport(t, s.epBtn, last, rep, sizeof rep);
      return;
    }
    case 'Q':     // input: the wired buttons report's bytes 8..23 (u32 buttons at 8, trackpad at 0x14)
    case 'n':     // Index input: wired type 0x0700 bytes 8.. (buttons, trigger, axes, 0xa1 record at 20)
    case 'V': {   // other controller reports: the wired report from byte 2
      if (!s.attached) return;
      uint8_t rep[64] = {0x01};
      if (f[0] == 'Q') {
        if (n < 17) return;
        rep[2] = 1; rep[3] = 0x3C;
        std::memcpy(rep + 8, f + 1, 16);
      } else if (f[0] == 'n') {
        if (n < 2) return;
        rep[1] = 0x00; rep[2] = 0x07;
        std::memcpy(rep + 8, f + 1, size_t(std::min(n - 1, 56)));
      } else {
        std::memcpy(rep + 2, f + 1, size_t(std::min(n - 1, 62)));
      }
      capture_->WriteReport(t, s.epBtn, last, rep, sizeof rep);
      decoder_->OnReport(t, s.epBtn, last, rep, sizeof rep);
      return;
    }
    case 'B':
      if (s.attached && n >= 2) decoder_->Call([serial = s.serial, level = f[1]](IInputSink* sink) { sink->OnBattery(serial, {0.0, level}); });
      return;
    default: {
      // A frame no parser takes: logged once per kind, so a new device's input can be found
      // from a bug report.
      if (s.unknownSeen.size() < 16 && s.unknownSeen.insert(f[0]).second) {
        std::string hex;
        char b[4];
        for (int i = 0; i < std::min(n, 32); ++i) { std::snprintf(b, sizeof b, "%02x", f[i]); hex += b; }
        log_(LogLevel::Info, "Doorman Dongle " + serial_ + " slot " + std::to_string(slot) + ": unhandled frame " + hex +
                                 " (" + std::to_string(n) + " bytes)");
      }
      return;
    }
  }
}

void DoormanDongle::OnIdent(int slot, const uint8_t* f, int n) {
  if (n < 16 || f[1] != 1) return;
  Slot& s = slots_[slot];
  char serial[16];
  std::snprintf(serial, sizeof serial, "LHR-%08X", unsigned(Rd32(f + 2)));
  if (s.serial == serial && (s.attached || s.waiting)) return;   // waiting: on another dongle for now
  if (s.attached) Detach(slot);
  s.waiting = false;
  s.waitConfig.clear();
  s.serial = serial;
  s.gyro = int8_t(f[6]);
  s.accel = int8_t(f[7]);
  const uint32_t hw = Rd32(f + 8);
  s.sensorType = (hw & 0xff) <= 11 && hw ? int(hw & 0xff) : -1;
  std::string config = UsbTransport::LoadSteamConfig(steamConfigDir_, s.serial);
  if (!config.empty()) Attach(slot, config);
  else if (!s.worker.joinable()) StartConfigFetch(slot);
}

void DoormanDongle::StartConfigFetch(int slot) {
  Slot& s = slots_[slot];
  s.fetchedConfig.clear();
  s.workerDone = false;
  s.fetchedSerial.clear();
  const std::string serial = s.serial;
  const std::string who = serial.empty() ? serial_ + " slot " + std::to_string(slot) : serial;
  log_(LogLevel::Info, who + ": reading device config over the radio");
  s.worker = std::thread([this, slot, serial, who] {
    Slot& w = slots_[slot];
    std::string json, error;
    const auto t0 = std::chrono::steady_clock::now();
    auto read = [&](uint8_t* data, size_t size) { return FeatureRead(slot, data, size); };
    // The config first: its read retries until the main MCU answers. Right after a device joins
    // (Index controller just switched on) the main MCU doesn't answer feature reads yet, and one
    // early try for the IMU ranges left them unknown: every IMU sample was then dropped
    // (ImuEmitter::Emit) and the device stayed "not tracked" for good.
    const bool ok = ReadDeviceConfig(read, &json, &error, true);
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    if (serial.empty()) {          // unidentified device: IMU ranges from feature 0x01 (as wired)
      w.fetchedGyro = w.fetchedAccel = -1;
      for (int a = 0; a < 10 && w.fetchedGyro < 0; ++a) {
        if (a) std::this_thread::sleep_for(std::chrono::milliseconds(100));
        uint8_t r[64] = {0x01};
        if (read(r, sizeof r) >= 3 && r[0] == 0x01) { w.fetchedGyro = int8_t(r[1]); w.fetchedAccel = int8_t(r[2]); }
      }
    }
    w.fetchedSensorType = -1;
    if (w.sensorType < 0) {        // sensor type: hardware id low byte in feature 0x05 at [41] (as wired:
      for (int a = 0; a < 5 && w.fetchedSensorType < 0; ++a) {   // without it, OOTX decoding guesses)
        if (a) std::this_thread::sleep_for(std::chrono::milliseconds(100));
        uint8_t r[64] = {0x05};
        if (read(r, sizeof r) >= 45 && r[0] == 0x05) {
          const uint32_t build = Rd32(r + 1), hw = Rd32(r + 41);
          if (build && hw && (hw & 0xff) <= 11) w.fetchedSensorType = int(hw & 0xff);
          break;
        }
      }
      log_(LogLevel::Info, who + ": sensor type " + (w.fetchedSensorType < 0 ? std::string("unavailable") :
                               std::to_string(w.fetchedSensorType)) + " (feature 0x05)");
    }
    if (ok) {
      w.fetchedConfig = json;
      if (serial.empty()) {
        if (w.fetchedGyro < 0 || w.fetchedAccel < 0) {
          // without the ranges its IMU can't be used: don't attach it yet, read again in 5 s
          log_(LogLevel::Warn, who + ": IMU ranges unavailable (feature 0x01): reading again in 5 s");
        } else {
          w.fetchedSerial = ConfigSerial(json);
        }
      }
      log_(LogLevel::Info, who + ": read device config (" + std::to_string(json.size()) + " bytes) in " +
                               std::to_string(int(ms)) + " ms" +
                               (serial.empty() ? ", serial " + (!w.fetchedSerial.empty() ? w.fetchedSerial : w.fetchedGyro < 0 || w.fetchedAccel < 0 ? "not yet" : "missing") +
                                                     ", IMU ranges gyro " + std::to_string(w.fetchedGyro) + " accel " +
                                                     std::to_string(w.fetchedAccel)
                                               : ""));
    } else {
      log_(LogLevel::Warn, who + ": device config unavailable (" + error + ")");
    }
    w.workerDone = true;
  });
}

int DoormanDongle::FeatureRead(int slot, uint8_t* data, size_t size) {
  auto w = std::make_shared<FeatureWait>();
  w->slot = slot;
  w->id = data[0];
  std::unique_lock lock(mutex_);
  if (!opened_) return -1;
  featureWaits_.push_back(w);
  cv_.wait_for(lock, std::chrono::duration<double>(kFeatureTimeout), [&] { return w->done; });
  std::erase(featureWaits_, w);
  if (w->reply.empty()) return -1;
  const size_t n = std::min(size, w->reply.size());
  std::memcpy(data, w->reply.data(), n);
  return int(n);
}

void DoormanDongle::Attach(int slot, const std::string& configIn) {
  Slot& s = slots_[slot];
  if (carriers_) {
    if (const auto other = carriers_->Take(s.serial, serial_, slot)) {
      if (!s.waiting) {  // once per episode: it waits until the other lets go or this slot goes quiet
        if (other->slot < 0)
          log_(LogLevel::Info, s.serial + ": plugged in by USB; Doorman Dongle " + serial_ + " slot " +
                                   std::to_string(slot) + " waits until it's unplugged");
        else
          log_(LogLevel::Info, s.serial + ": also on Doorman Dongle " + serial_ + " slot " + std::to_string(slot) +
                                   "; kept on Doorman Dongle " + other->dongle + " slot " + std::to_string(other->slot));
      }
      s.waiting = true;
      s.waitConfig = configIn;
      return;
    }
  }
  std::string config = configIn;   // before the clear below: configIn may be s.waitConfig
  s.waiting = false;
  s.waitConfig.clear();
  if (s.sensorType >= 0 && !config.empty()) AddSensorType(&config, s.sensorType);
  if (config.empty()) log_(LogLevel::Warn, s.serial + ": no config (plug it in by USB once, or check the radio link)");
  EndpointInfo imu;
  imu.ep = (*nextEp_)++;
  imu.vid = kVid;
  imu.pid = kPid;
  imu.iface = uint8_t(slot);
  imu.kind = EndpointKind::Imu;
  imu.serial = s.serial;
  imu.gyroRange = s.gyro;
  imu.accelRange = s.accel;
  imu.configJson = config;
  EndpointInfo opt = imu;
  opt.ep = (*nextEp_)++;
  opt.kind = EndpointKind::Optical;
  opt.configJson.clear();
  EndpointInfo btn = opt;
  btn.ep = (*nextEp_)++;
  btn.kind = EndpointKind::Buttons;
  s.epImu = imu.ep;
  s.epOpt = opt.ep;
  s.epBtn = btn.ep;
  capture_->WriteEndpoint(imu);
  capture_->WriteEndpoint(opt);
  capture_->WriteEndpoint(btn);
  decoder_->AddEndpoint(imu);
  decoder_->AddEndpoint(opt);
  decoder_->AddEndpoint(btn);
  s.attached = true;
  {
    std::lock_guard lock(mutex_);
    eps_.push_back(imu);
    eps_.push_back(opt);
    eps_.push_back(btn);
  }
  log_(LogLevel::Info, s.serial + ": connected on Doorman Dongle " + serial_ + " slot " + std::to_string(slot));
}

namespace {
std::string SlotCounters(const std::array<uint32_t, 15>& v, const std::array<uint32_t, 15>* since) {
  static const char* kNames[] = {"polls", "resp_ok", "crc_err", "timeouts", "dup", "frames_up", "bytes_up", "drops",
                                 "down_frames", "down_resends", "rssi_dongle", "rssi_device", "device_missed",
                                 "device_crc", "ms_since_resp"};
  std::string out;
  for (int k = 0; k < 15; ++k) {
    const bool delta = since && k != 10 && k != 11 && k != 14;
    out += std::string(k ? " " : "") + kNames[k] + (delta ? " +" : " ") +
           std::to_string(delta ? v[size_t(k)] - (*since)[size_t(k)] : v[size_t(k)]);
  }
  return out;
}
}  // namespace

// A device that streamed and then went quiet while its slot still answers: the stall that needs a
// power cycle. At 3 s the dongle's counters and the radio's own status go to the log; at 6 s the
// counters again (what kept moving), then the dongle makes it rejoin (firmware 0x0024 and newer).
void DoormanDongle::WatchSilent(int i, double now) {
  Slot& s = slots_[i];
  if (!s.active || !s.streamed || !s.haveStats) { s.silentStage = 0; return; }
  // Talking to its main MCU (a firmware update, a config read) can pause its data: left alone.
  if (now - s.hostBusyT < 10) { s.lastDataT = std::max(s.lastDataT, now - 2); return; }
  const double quiet = now - s.lastDataT;
  const std::string who = "Doorman Dongle " + serial_ + " slot " + std::to_string(i) +
                          (s.serial.empty() ? std::string() : " (" + s.serial + ")");
  if (s.silentStage == 0 && quiet > 3) {
    s.silentStage = 1;
    s.silentRaw = s.raw;
    log_(LogLevel::Warn, who + ": connected but no data for 3 s; " + SlotCounters(s.raw, nullptr));
    const uint8_t ask[2] = {0xF0, 'X'};   // the radio's status, if its uplink still works
    Downlink(i, ask, sizeof ask);
  } else if (s.silentStage == 1 && quiet > 6) {
    s.silentStage = 2;
    log_(LogLevel::Warn, who + ": still no data at 6 s, last 3 s: " + SlotCounters(s.raw, &s.silentRaw) +
                                "; making it rejoin");
    const uint8_t a = uint8_t(i);
    Send(kCmdRejoin, &a, 1);
    ++s.silentRejoins;
  } else if (s.silentStage == 2 && quiet > 20) {
    s.silentStage = 3;
    log_(LogLevel::Warn, who + ": still connected with no data after the rejoin; " + SlotCounters(s.raw, &s.silentRaw));
  }
}

// A device that keeps sending IMU but no light (its radio stopped passing the light frames on, or
// came back from a rejoin without them): connected, never tracking. WatchSilent misses it since data
// still flows. After 15 s without light while other devices see it, it's made to rejoin, at most once
// a minute. A rejoin hasn't always been enough (live: controllers dark through two reconnects, back
// only when the dongle restarted): still dark 30 s after one, the dongle is restarted, once per device
// per run, since every device on it drops for a moment and one that is only put away looks the same.
// Light mode commands and haptics don't hold this off (sent every few seconds to a dark device in a
// room with both kinds of stations, they kept it off for good); a feature read does.
void DoormanDongle::WatchLight(int i, double now) {
  Slot& s = slots_[i];
  if (!s.active || !s.streamed) return;
  if (now - s.mcuBusyT < 10) { s.lastLightT = std::max(s.lastLightT, now - 5); return; }
  if (now - s.lastDataT > 1 || now - s.lastLightT < 15) return;
  // Covered, or the base stations off: no light for anyone. Only a device alone in the dark rejoins.
  bool othersLit = false;
  for (int k = 0; k < kSlots; ++k)
    if (k != i && slots_[k].active && now - slots_[k].lastLightT < 2) othersLit = true;
  if (!othersLit) return;
  const std::string who = "Doorman Dongle " + serial_ + " slot " + std::to_string(i) +
                          (s.serial.empty() ? std::string() : " (" + s.serial + ")");
  static std::mutex restartedMutex;
  static std::set<std::string> restartedFor;   // devices the dongle was restarted for, this run
  if (s.lightRejoined && now - s.lightRejoinT >= 30 && !s.serial.empty()) {
    std::lock_guard lock(restartedMutex);
    if (restartedFor.insert(s.serial).second) {
      log_(LogLevel::Warn, who + ": still no light 30 s after the rejoin; " + SlotCounters(s.raw, nullptr) +
                               "; restarting the dongle");
      s.lightRejoinT = now;
      const uint8_t none = 0;
      Send(kCmdReset, &none, 0);
      return;
    }
  }
  if (now - s.lightRejoinT < 60) return;
  s.lightRejoinT = now;
  s.lightRejoined = true;
  ++s.lightRejoins;
  log_(LogLevel::Warn, who + ": IMU but no light for 15 s; " + SlotCounters(s.raw, nullptr) + "; making it rejoin");
  const uint8_t ask[2] = {0xF0, 'X'};
  Downlink(i, ask, sizeof ask);
  const uint8_t a = uint8_t(i);
  Send(kCmdRejoin, &a, 1);
}

// The air codec codes each IMU sample against the ones before it (doorman_codec.h), so the dongle's
// decoder must step exactly as the radio's coder. One corrupted answer that passed the radio's
// CRC-16 puts it out of step for good: every sample after it decodes as plausible garbage, each
// timestamp ~31 s on and the accelerometer ramping by a constant step, and the device sits
// connected, streaming, and never tracking until it rejoins (a power cycle did it). The data
// still flows, so WatchSilent never sees it. Its timestamps give it away: a run of samples that go
// back or leap is answered with a rejoin, which resets the codec on both sides.
void DoormanDongle::CheckImuStream(int i, double now, const uint8_t* f) {
  Slot& s = slots_[i];
  uint32_t ticks;
  std::memcpy(&ticks, f + 13, 4);
  constexpr uint32_t kMaxStepTicks = 48000000u / 5;   // 200 ms of the device's 48 MHz clock
  const uint32_t step = ticks - s.lastImuTicks;
  const bool sane = !s.haveImuTicks || (step > 0 && step < kMaxStepTicks);
  s.lastImuTicks = ticks;
  s.haveImuTicks = true;
  if (sane) { s.garbledImu = 0; return; }
  if (++s.garbledImu < 25 || now - s.garbledRejoinT < 10) return;
  s.garbledImu = 0;
  s.garbledRejoinT = now;
  ++s.garbledRejoins;
  log_(LogLevel::Warn, "Doorman Dongle " + serial_ + " slot " + std::to_string(i) +
                           (s.serial.empty() ? std::string() : " (" + s.serial + ")") +
                           ": IMU stream garbled (the air codec out of step); making it rejoin");
  const uint8_t a = uint8_t(i);
  Send(kCmdRejoin, &a, 1);
}

void DoormanDongle::OnRadioStatus(int slot, const uint8_t* f, int n) {
  uint32_t ver, frames, empty;
  std::memcpy(&ver, f + 2, 4);
  Slot& rs = slots_[size_t(slot)];
  if (!rs.silentStage) {   // asked once the device joined: its version, the rest is for a silent device
    if (ver) rs.storedRadio = ver;   // as the dongle keeps it
    if (ver && ver != rs.radio) {
      rs.radio = ver;
      char v[160];
      std::snprintf(v, sizeof v, ": radio 0x%08X%s", unsigned(ver),
                    RadioOutdated(ver) ? " (not this openhouse's; the Doorman Firmware Updater installs it)" : "");
      log_(RadioOutdated(ver) ? LogLevel::Warn : LogLevel::Info,
           (rs.serial.empty() ? "Doorman Dongle " + serial_ + " slot " + std::to_string(slot) : std::string(rs.serial)) + v);
    }
    return;
  }
  rs.radio = ver;
  if (n < 36) return;
  std::memcpy(&frames, f + 11, 4);
  std::memcpy(&empty, f + 15, 4);
  char b[200];
  std::snprintf(b, sizeof b, ": radio 0x%08x, main MCU frames %u (empty %u), safe %d, safe request %d, sleep %d, "
                "replies queued %d B, quick boots %d", ver, frames, empty, f[19] & 1, (f[19] >> 1) & 1, (f[19] >> 2) & 1,
                f[34], f[35]);
  std::string line = "Doorman Dongle " + serial_ + " slot " + std::to_string(slot) + b;
  if (n >= 60) {
    line += ", main MCU ops:";
    for (int k = 0; k < 6; ++k) {
      const uint8_t* o = f + 36 + 4 * k;
      if (!o[3]) continue;
      std::snprintf(b, sizeof b, " %02x %02x %02x x%d", o[0], o[1], o[2], o[3]);
      line += b;
    }
  }
  log_(slots_[size_t(slot)].silentStage ? LogLevel::Warn : LogLevel::Info, line);
}

void DoormanDongle::ResetSlot(int slot) {
  Slot& s = slots_[slot];
  s.radio = 0; s.radioTries = 0; s.radioAskT = -1e9;
  s.haveImuTicks = false;
  s.garbledImu = 0;
  s.streamed = false;
  s.silentStage = 0;
  if (s.attached) Detach(slot);
  s.serial.clear();
  s.noIdent = false;
  s.identTries = 0;
  s.identAskT = 0;
  s.waiting = false;
  s.waitConfig.clear();
}

void DoormanDongle::Detach(int slot, bool handedOver) {
  Slot& s = slots_[slot];
  if (!s.attached) return;
  decoder_->RemoveEndpoint(s.epImu);
  decoder_->RemoveEndpoint(s.epOpt);
  decoder_->RemoveEndpoint(s.epBtn);
  if (carriers_) carriers_->Release(s.serial, serial_, slot);
  if (!handedOver) decoder_->Call([serial = s.serial](IInputSink* sink) { sink->OnDeviceDetached(serial); });   // handed over: the device itself carries on (USB)
  s.attached = false;
  s.ringN = 0;
  {
    std::lock_guard lock(mutex_);
    std::erase_if(eps_, [&](const EndpointInfo& e) { return e.serial == s.serial; });
  }
  log_(LogLevel::Info, s.serial + ": disconnected from Doorman Dongle " + serial_ + " slot " + std::to_string(slot));
}

std::vector<EndpointInfo> DoormanDongle::Endpoints() const {
  std::lock_guard lock(mutex_);
  return eps_;
}

std::vector<DeviceId> DoormanDongle::Connected() const {
  std::lock_guard lock(mutex_);
  std::vector<DeviceId> v;
  for (auto& e : eps_) if (e.kind == EndpointKind::Imu) v.push_back(e.serial);
  return v;
}

void DoormanDongle::DeviceGone(const DeviceId& serial) {
  std::lock_guard lock(mutex_);
  for (auto& st : statsCache_)
    if (st.serial == serial) st.serial.clear();
}

bool DoormanDongle::Command(const DeviceId& serial, const std::array<uint8_t, 64>& report, const char** status, size_t size) {
  int slot = -1;
  {
    std::lock_guard lock(mutex_);
    for (auto& e : eps_) if (e.serial == serial && e.kind == EndpointKind::Imu) slot = e.iface;
    if (slot < 0) return false;
    // Radio 'P' frame, as Valve's dongles tunnel host feature reports to a device's main MCU
    // (HTC's and Valve's main firmwares, and ours, all read it this way):
    //   [0xff][cmd][len][data] -> [P][cmd][len][data]   (command; cmd >= 0x80)
    //   [id][data] (id < 0x80) -> [P][id][data]         (SET_FEATURE; [P][id] alone is a GET)
    std::vector<uint8_t> frame(1, 'P');
    if (report[0] == 0xff) {
      const size_t n = std::min<size_t>(2 + report[2], 59);
      frame.insert(frame.end(), report.begin() + 1, report.begin() + 1 + long(n));
    } else {
      const size_t n = std::min<size_t>(std::max<size_t>(size, 2), 60);
      frame.insert(frame.end(), report.begin(), report.begin() + long(n));
    }
    downlinks_.emplace_back(slot, std::move(frame));
  }
  *status = "written";
  return true;
}

bool DoormanDongle::SetName(int slot, const std::string& nameIn) {
  if (slot < 0 || slot >= slotCount_) return false;
  std::string name = nameIn;
  if (name.size() > NameMax(firmware_)) {   // cut on a character boundary (UTF-8)
    size_t n = NameMax(firmware_);
    while (n > 0 && (uint8_t(name[n]) & 0xC0) == 0x80) --n;
    name.resize(n);
  }
  std::lock_guard lock(mutex_);
  if (!opened_) return false;
  for (auto& st : statsCache_) if (st.slot == slot) st.name = name;   // seen at once
  nameWrites_.emplace_back(slot, std::move(name));
  return true;
}

bool DoormanDongle::Pair(int milliseconds, int slot) {
  std::lock_guard lock(mutex_);
  if (!opened_ || slot >= slotCount_) return false;   // a slot this dongle doesn't have (an 8-slot one: 8, 9)
  pairMs_ = milliseconds;
  pairSlot_ = slot >= 0 ? slot : -1;
  return true;
}

std::vector<DoormanDongle::SlotStat> DoormanDongle::SlotStats() const {
  std::lock_guard lock(mutex_);
  return opened_ ? statsCache_ : std::vector<SlotStat>();
}

DoormanRepeaterStatus DoormanDongle::Repeater() const {
  std::lock_guard lock(mutex_);
  DoormanRepeaterStatus x = opened_ ? repCache_ : DoormanRepeaterStatus();
  x.board = board_;
  return x;
}

void DoormanDongle::RefreshStatsCache(double now) {     // reader thread: slots_ is its own
  std::vector<SlotStat> out;
  int joined = 0;
  for (const auto& s : slots_) joined += s.active;
  for (int i = 0; i < slotCount_; ++i) {
    const Slot& s = slots_[i];
    SlotStat st;
    st.slot = i; st.used = s.used; st.active = s.active; st.serial = s.attached ? s.serial : DeviceId();
    if (s.active) {
      st.kBytesPerSec = s.kBps; st.framesPerSec = s.fps; st.lossPercent = s.loss; st.dropsPerSec = s.dps;
      st.rssiDongle = s.rssiD; st.rssiDevice = s.rssiT;
      if (rep_.role == 0 && rep_.mask && s.takenPs >= 0) {
        st.viaRepeaterPerSec = s.takenPs;
        st.viaRepeaterPercent = s.okPs > 0 ? std::min(100.0, 100.0 * s.takenPs / s.okPs) : 0;
        if (s.loss >= 0 && s.pollsPs > 0) st.lossAlonePercent = std::min(100.0, s.loss + 100.0 * s.relayedPs / s.pollsPs);
      }
    }
    st.devicesOnDongle = joined;
    st.name = s.name; st.haveName = s.haveName;
    st.dongleFirmware = firmware_; st.dongleOld = DongleOutdated(firmware_);
    st.radio = s.active && s.radio ? s.radio : s.used ? s.storedRadio : 0;
    st.radioOld = RadioOutdated(st.radio);
    st.radioIncompatible = radio::Incompatible(st.radio);
    st.update = s.job.state;
    st.updateProgress = s.job.padded.empty() ? 0.f : float(s.job.offset) / float(s.job.padded.size());
    st.updateError = s.job.error;
    if (s.used) {
      char d[160];
      std::snprintf(d, sizeof d, "last data %.1f s ago, last light %s, rejoins: silent %d, no light %d, garbled %d; ",
                    s.lastDataT > 0 ? now - s.lastDataT : -1.0,
                    s.streamedLight ? (std::to_string(int(now - s.lastLightT)) + " s ago").c_str() : "never",
                    s.silentRejoins, s.lightRejoins, s.garbledRejoins);
      st.diag = d + (s.haveStats ? SlotCounters(s.raw, nullptr) : std::string("no counters yet"));
    }
    out.push_back(st);
  }
  std::lock_guard lock(mutex_);
  statsCache_.swap(out);
  repCache_ = rep_;
}


// ---- device radio updates over the air ----
// The radio's own updater (radio-fw main.c air_update, downlink op 0xF0): 'Y' opens its staging area,
// 'Z' [offset u32][block] writes the next block, '[' [signature] checks it and marks it to install,
// 'R' restarts the radio, whose bootloader then installs it. The device stays on through all of it.

bool DoormanDongle::StartRadioUpdate(int slot) {
  if (slot < 0 || slot >= kSlots) return false;
  std::lock_guard lock(mutex_);
  wantRadioUpdate_[size_t(slot)] = true;
  return true;
}

void DoormanDongle::AirSend(int slot, double now, const std::string& request) {
  Slot& s = slots_[slot];
  s.job.request = request;
  s.job.sentT = now;
  Downlink(slot, reinterpret_cast<const uint8_t*>(request.data()), request.size());
}

void DoormanDongle::EndRadioUpdate(int slot, double now, RadioUpdateState state, const std::string& error) {
  Slot& s = slots_[slot];
  s.job.state = state;
  s.job.error = error;
  s.job.endT = now;
  s.job.request.clear();
  const std::string who = s.serial.empty() ? "Doorman Dongle " + serial_ + " slot " + std::to_string(slot) : std::string(s.serial);
  if (state == RadioUpdateState::Done) {
    // the dongle remembers it (shown while it's off; firmware 0x002D+), now that the radio runs it: a staged
    // image never installed read as updated before
    uint8_t set[5] = {uint8_t(slot)};
    const uint32_t v = s.radio;
    std::memcpy(set + 1, &v, 4);
    Send(0x39, set, sizeof set);
    char b[96];
    std::snprintf(b, sizeof b, ": radio updated to 0x%08X", unsigned(s.radio));
    log_(LogLevel::Info, who + b);
  } else if (state == RadioUpdateState::Failed) {
    log_(LogLevel::Error, who + ": radio update failed: " + error);
  } else if (state == RadioUpdateState::TurnOn) {
    log_(LogLevel::Warn, who + ": radio update sent; turn the device on to finish it");
  }
}

// Lost while sending: wait for the device and continue (ResumeRadioUpdate), a few times. A link that drops
// every 10-20 s never got a whole image through when each drop started it over.
bool DoormanDongle::WaitToResume(int slot, double now) {
  Slot& s = slots_[slot];
  auto& job = s.job;
  if (job.resumes >= 5 || !job.image) return false;
  ++job.resumes;
  job.resume = true;
  job.resync = false;
  job.request.clear();
  job.state = RadioUpdateState::WaitingForDevice;
  job.sentT = now;
  char b[120];
  std::snprintf(b, sizeof b, ": radio update interrupted at %zu of %zu bytes; continuing when it answers again",
                job.offset, job.padded.size());
  log_(LogLevel::Info, (s.serial.empty() ? "Doorman Dongle " + serial_ + " slot " + std::to_string(slot) : std::string(s.serial)) + b);
  return true;
}

void DoormanDongle::ResumeRadioUpdate(int slot, double now) {
  Slot& s = slots_[slot];
  auto& job = s.job;
  job.resume = false;
  job.resync = true;   // the radio's answer to this block says where it really is
  job.tries = 0;
  if (job.offset >= job.padded.size()) {   // everything was taken: the check
    job.resync = false;
    job.state = RadioUpdateState::Checking;
    AirSend(slot, now, std::string("\xF0[", 2) + radio::Signature(job.image->data));
    return;
  }
  job.state = RadioUpdateState::Sending;
  const size_t len = std::min<size_t>(48, job.padded.size() - job.offset);
  std::string req("\xF0Z", 2);
  for (int b = 0; b < 4; ++b) req += char(job.offset >> (8 * b));
  req += job.padded.substr(job.offset, len);
  AirSend(slot, now, req);
}

void DoormanDongle::BeginRadioUpdate(int slot, double now) {
  Slot& s = slots_[slot];
  std::string error;
  auto image = RadioImageFor(s.radio, &error);
  if (!image) { EndRadioUpdate(slot, now, RadioUpdateState::Failed, error); return; }
  // Already what it runs (asked for from a version remembered before the device said its own): nothing to send.
  if (image->version == s.radio) { s.job.image = image; EndRadioUpdate(slot, now, RadioUpdateState::Done); return; }
  s.job.image = image;
  s.job.padded = image->data;
  s.job.padded.resize((s.job.padded.size() + 3) & ~size_t(3), '\xFF');
  s.job.offset = 0;
  s.job.tries = 0;
  s.job.error.clear();
  s.job.resume = s.job.resync = false;
  s.job.resumes = 0;
  s.job.state = RadioUpdateState::Sending;
  char b[120];
  std::snprintf(b, sizeof b, ": updating its radio 0x%08X to 0x%08X", unsigned(s.radio), unsigned(image->version));
  log_(LogLevel::Info, (s.serial.empty() ? "Doorman Dongle " + serial_ + " slot " + std::to_string(slot) : std::string(s.serial)) + b);
  AirSend(slot, now, std::string("\xF0Y", 2));
}

void DoormanDongle::RunRadioUpdate(int slot, double now) {
  Slot& s = slots_[slot];
  auto& job = s.job;
  bool want = false;
  {
    std::lock_guard lock(mutex_);
    want = wantRadioUpdate_[size_t(slot)];
    wantRadioUpdate_[size_t(slot)] = false;
  }
  const bool idle = job.state == RadioUpdateState::None || job.state == RadioUpdateState::Done ||
                    job.state == RadioUpdateState::Failed;
  // On its own: a radio that isn't this openhouse's (older or newer), once a minute at most after a failed try.
  if (!want && idle && autoRadioUpdate_ && s.active && RadioOutdated(s.radio) &&
      (job.state != RadioUpdateState::Failed || now - job.endT > 60)) {
    // Not when the image here is what it already runs (an install with stale radio images): the update
    // would change nothing, and sending it, again every minute, cost the device its link each time.
    std::string error;
    const auto image = RadioImageFor(s.radio, &error);
    if (!image || image->version != s.radio) {
      want = true;
      job.automatic = true;
    }
  }
  if (radio::Incompatible(s.radio) && s.active && !s.incompatibleLogged) {
    s.incompatibleLogged = true;
    char b[200];
    std::snprintf(b, sizeof b, ": radio 0x%08X is too old for this openhouse; the device won't track until its radio is updated",
                  unsigned(s.radio));
    log_(LogLevel::Error, (s.serial.empty() ? "Doorman Dongle " + serial_ + " slot " + std::to_string(slot) : std::string(s.serial)) + b);
  }
  if (want && (idle || job.state == RadioUpdateState::TurnOn || job.state == RadioUpdateState::WaitingForDevice)) {
    if (s.active && s.radio) BeginRadioUpdate(slot, now);
    else job.state = RadioUpdateState::WaitingForDevice, job.error.clear();
    return;
  }
  switch (job.state) {
    case RadioUpdateState::WaitingForDevice:
      if (s.active && s.radio) {
        if (job.resume && job.image) ResumeRadioUpdate(slot, now);
        else BeginRadioUpdate(slot, now);
      }
      return;
    case RadioUpdateState::Sending:
    case RadioUpdateState::Checking:
    case RadioUpdateState::Restarting:
      if (!s.active) {
        // Gone while restarting: it's restarting (it rejoins with the new radio), or it went off.
        if (job.state == RadioUpdateState::Restarting) {
          job.state = RadioUpdateState::TurnOn; job.sentT = now; job.request.clear(); job.left = true;
          return;
        }
        if (job.state == RadioUpdateState::Sending && WaitToResume(slot, now)) return;
        EndRadioUpdate(slot, now, RadioUpdateState::Failed, "the device went away during the update; its radio is unchanged");
        return;
      }
      if (!job.request.empty() && now - job.sentT > 1.5) {
        if (++job.tries > 6) {
          if (job.state == RadioUpdateState::Restarting && job.image->family != radio::Family::Tracker10) {
            // Valve's radios restart into it; the 'R' answer can be lost to the restart: wait for its version
            job.state = RadioUpdateState::TurnOn; job.request.clear(); job.sentT = now; job.left = false;
            return;
          }
          if (job.state == RadioUpdateState::Restarting) {
            // HTC's (1.0 devices): no restart; it installs at the next power-on. Turned off, as the installer does.
            const uint8_t off[] = {'P', 0x9f, 4, 'o', 'f', 'f', '!'};
            Downlink(slot, off, sizeof off);
            job.state = RadioUpdateState::TurnOn;
            job.request.clear();
            job.sentT = now;
            job.left = false;   // gone only once it's seen gone: until then its version is the old one
            log_(LogLevel::Warn, std::string(s.serial) + ": radio update sent; turn the device on to finish it");
            return;
          }
          if (job.state == RadioUpdateState::Sending && WaitToResume(slot, now)) return;
          EndRadioUpdate(slot, now, RadioUpdateState::Failed, "the device stopped answering (weak signal?); its radio is unchanged");
          return;
        }
        AirSend(slot, now, job.request);
      }
      return;
    case RadioUpdateState::TurnOn:
      if (!s.active) { job.left = true; job.backT = -1; return; }
      if (!s.radio || !job.image) return;
      if (s.radio == job.image->version) { EndRadioUpdate(slot, now, RadioUpdateState::Done); return; }
      if (job.left) {
        // Back after going away, still on the old radio: the bootloader didn't install it. Only after a while
        // back: the version it had just before it went can still be the one read first.
        if (job.backT < 0) job.backT = now;
        if (now - job.backT > 20) EndRadioUpdate(slot, now, RadioUpdateState::Failed, "the update didn't install; try again");
      } else if (now - job.sentT > 20 && job.image->family != radio::Family::Tracker10) {
        EndRadioUpdate(slot, now, RadioUpdateState::Failed, "it didn't restart into the new radio; turn it off and on");
      } else if (job.image->family != radio::Family::Tracker10 && now - job.rebootT > 5) {
        static const uint8_t reboot[] = {'P', 0x95, 0};   // not gone yet: the reboot again (a lost downlink)
        Downlink(slot, reboot, sizeof reboot);
        job.rebootT = now;
      } else if (now - job.sentT > 20) {
        // A 1.0 device's radio never restarts: it installs at the next power-on. Turned off, as the installer does.
        const uint8_t off[] = {'P', 0x9f, 4, 'o', 'f', 'f', '!'};
        Downlink(slot, off, sizeof off);
        job.sentT = now;   // (again in 20 s if it's still on)
        log_(LogLevel::Warn, std::string(s.serial) + ": radio update sent; turn the device on to finish it");
      }
      return;
    default:
      return;
  }
}

void DoormanDongle::OnAirReply(int slot, double now, const uint8_t* f, int n) {
  Slot& s = slots_[slot];
  auto& job = s.job;
  if (job.request.size() < 2 || job.request[1] != char(f[1])) return;   // not what's being waited for
  const uint8_t status = f[2];
  switch (f[1]) {
    case 'Y':
      if (status) { EndRadioUpdate(slot, now, RadioUpdateState::Failed, "the radio refused to open its update area"); return; }
      break;
    case 'Z': {
      if (n >= 7 && status == 3) {
        // Not where it is (back after a drop): the radio says where its staging got to; carry on from there. Safe
        // whatever was staged: the signature check before installing ('[') turns down any image not wholly this one.
        const uint32_t at = radio::Rd32(f + 3);
        if (at % 4 == 0 && at <= job.padded.size()) { job.offset = at; job.resync = false; break; }
      }
      if (job.resync && status == 2) {
        // Its staging closed meanwhile (it restarted): from the start.
        job.resync = false;
        job.offset = 0;
        job.tries = 0;
        AirSend(slot, now, std::string("\xF0Y", 2));
        return;
      }
      job.resync = false;
      if (status || n < 7) {
        EndRadioUpdate(slot, now, RadioUpdateState::Failed,
                       "sending the firmware failed at byte " + std::to_string(job.offset) + "; its radio is unchanged");
        return;
      }
      const uint32_t at = radio::Rd32(f + 3);
      if (at <= job.offset) return;   // an answer to a block sent before
      job.offset = at;
      break;
    }
    case '[':
      if (status) { EndRadioUpdate(slot, now, RadioUpdateState::Failed, "the radio's check of the firmware failed; its radio is unchanged"); return; }
      if (job.image->family != radio::Family::Tracker10) {
        // Valve's radios: the whole device restarts (host reboot 0x95), which installs the staged radio. A
        // restart of the radio alone ('R') left the main MCU deaf to the new radio until a power cycle.
        static const uint8_t reboot[] = {'P', 0x95, 0};
        Downlink(slot, reboot, sizeof reboot);
        job.state = RadioUpdateState::TurnOn;
        job.request.clear();
        job.sentT = job.rebootT = now;
        job.left = false;
        return;
      }
      job.state = RadioUpdateState::Restarting;
      job.tries = 0;
      AirSend(slot, now, std::string("\xF0R", 2));
      return;
    case 'R':
      // It restarts in 0.3 s and rejoins on the new radio.
      job.state = RadioUpdateState::TurnOn;
      job.request.clear();
      job.sentT = now;
      job.left = false;
      return;
  }
  job.tries = 0;
  if (job.offset < job.padded.size()) {
    job.state = RadioUpdateState::Sending;
    const size_t len = std::min<size_t>(48, job.padded.size() - job.offset);
    std::string req("\xF0Z", 2);
    for (int b = 0; b < 4; ++b) req += char(job.offset >> (8 * b));
    req += job.padded.substr(job.offset, len);
    AirSend(slot, now, req);
  } else {
    job.state = RadioUpdateState::Checking;
    AirSend(slot, now, std::string("\xF0[", 2) + radio::Signature(job.image->data));
  }
}

}  // namespace lh::usb
