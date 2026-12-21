// doorman-dongle-manager's link to the Doorman Dongles (6767:0727 "Doorman Dongle"): one worker
// thread per dongle polls its state and link statistics and runs the actions the UI queues.
// The UI only reads snapshots (Snapshot()), so it never waits on USB.
//
// The dongle (doorman/dongle-fw/src) answers 64-byte HID OUT reports [cmd][seq][args] with
// IN reports [cmd][seq][status][61 bytes]; the radio stream comes as [0x80/0x81][slot][n][...]
// reports on interface 0 (even slots) and 1 (odd slots). The driver may have the dongle open
// at the same time: HID input reports reach every open handle, and replies are matched by seq.
#pragma once
#include <cstring>
#include "common/doorman_boards.hpp"
#include "lh/session.hpp"
#include <array>
#include <atomic>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace openhouse::dongle {

constexpr int kSlots = 10;   // the most a dongle has; DongleState::slotCount is what this one has
constexpr int kHops = 16;
constexpr int kInterfaces = 5;  // interface 0: commands; slot s streams on interface s % 5 (s % 4 before fw 0x002B)
constexpr int kHistory = 120;  // samples kept for the graphs (one a second: two minutes)

enum class DiagMode { Passive = 0, Hybrid = 1, RfOnly = 2 };

struct ChannelDiagState {
  bool active = false;
  bool hasReport = false;
  DiagMode mode = DiagMode::Hybrid;
  double startedAt = 0;
  double elapsedSec = 0;
  int lossTicks = 0;
  int rfPasses = 0;
  std::array<float, kHops> lossAvg{};
  std::array<uint8_t, kHops> lossPeak{};
  std::array<uint16_t, kHops> lossCount{};
  std::array<uint16_t, kHops> autoDropCount{};
  std::array<uint16_t, kHops> autoDropSec{};
  std::vector<uint8_t> rfPeak;
  std::vector<uint8_t> rfAvg;
  std::vector<uint8_t> rfBusyPct;
};

// Timing modes (cmd 0x2D) and repeater dongles (cmds 0x3C-0x3F) are in firmware that answers cmd 0x3F; the
// worker asks each dongle (DongleState::extras). The dongle starts in timing mode 3 after every reset.
constexpr int kMaxRepeaters = 2;
constexpr int kDefaultTimingMode = 3;
constexpr int kJoinWindowUs = 700;   // the cycle's join window (protocol.md: period = n * slot_us + 700 us)
// The modes the app offers: 3 (the default) and 1 (upstream's behaviour, for troubleshooting). Another mode
// (0, set by another tool) shows as Custom and isn't offered; a pin on it is ignored.
inline bool TimingModeOffered(int mode) { return mode == 1 || mode == kDefaultTimingMode; }
// A dongle's serial, short: the 8 hex digits after "OHDG-".
inline std::string ShortSerial(const std::string& s) { return s.rfind("OHDG-", 0) == 0 ? s.substr(5, 8) : s.substr(0, 8); }

// Wireless repeaters report their board ID, but not their SoftDevice layout.
inline std::string BoardName(int id, bool softdevice = false) {
  if (const auto* b = lh::doorman_boards::Find(id, softdevice)) return b->display;
  return id < 0 ? "Unknown board" : "Unknown board (#" + std::to_string(id) + ")";
}

// What a device on a slot is, as far as anyone knows.
struct Identity {
  std::string serial;  // "LHR-0AC3E7C8"
  std::string model;   // "Knuckles Left", "Vive Tracker", ...
  std::string source;  // "firmware" ('H'), "driver", "config", "remembered"
};

// One device on the dongle's pairing list (firmware 0x003B+): up to 64 paired, 10 of them with a slot.
struct PairedDevice {
  int index = 0;        // its place on the list (cmd 0x46/0x48/0x49)
  int slot = -1;        // the slot it keeps (-1: none, a spare: it takes one when it's turned on)
  bool on = false;
  std::string pairId;   // the radio's 8-byte id, hex (as SlotState::pairId)
  std::string name;     // the name kept on the dongle
  uint32_t radio = 0;   // its radio firmware as last seen, 0 unknown
};

struct SlotState {
  bool used = false, active = false;
  std::string pairId;  // the radio's 8-byte id, hex
  Identity id;
  std::string nickname;  // the user's own name for it (on the dongle, 0x0025+; else settings)
  bool nameRead = false;  // the dongle's name for this slot has been read (firmware with names)
  int rssiDongle = 0, rssiDevice = 0;  // dBm, last
  int rssiMin = 0, rssiMax = 0;        // dBm, over the last poll
  uint32_t msSinceResponse = 0;
  // Its link key with this dongle (firmware with link keys): 0 not said (older radio), 1 none, 2 exchanging,
  // 3 ok, 4 another dongle's (pair it again), 5 checking
  int key = 0;
  // Rates over the last second (-1 unknown)
  double pollsPerSec = 0, lossPercent = -1, crcPerSec = 0, timeoutsPerSec = 0, dupPerSec = 0;
  double framesPerSec = 0, kBytesPerSec = 0, airKBytesPerSec = 0, dropsPerSec = 0, resendsPerSec = 0;
  double imuHz = 0, lightPerSec = 0, inputPerSec = 0;  // stream contents
  int deviceMissed = 0, deviceCrc = 0;                 // the device's own counters, last poll
  int saturationPercent = -1;                          // answers that left data queued, last 2 s (firmware 0x0028+)
  double deviceDropsPerSec = 0, deviceReplyDropsPerSec = 0;  // dropped in the device's radio (radio fw that reports it)
  uint64_t frames = 0, drops = 0;                      // totals since the dongle started
  uint32_t radio = 0;        // its radio firmware while it's on ('X'), 0 unknown
  uint32_t storedRadio = 0;  // what the dongle remembers for it, off too (cmd 0x38, firmware 0x002C+), 0 unknown
  std::deque<float> lossHistory, rssiHistory, kbpsHistory;
  // Antenna diversity (boards with an antenna switch, the Doorman Dongle: cmd 0x71, DongleState::haveAntenna).
  // The antenna the dongle prefers for this device (0 A, 1 B, -1 not known), and per antenna (0 A, 1 B): the
  // dongle's smoothed signal and loss, and its share of the polls over the last second.
  int antPref = -1;
  struct AntennaSide { int rssi = 0; double lossPercent = -1, pollsPerSec = 0; };
  std::array<AntennaSide, 2> ant{};
  int antSwitches = 0;          // preference changes since the dongle started
  double antRetryPercent = -1;  // a miss retried on the other antenna: how many of those it answered
};

struct DongleState {
  std::string serial, path;
  bool open = false;
  std::string error;
  // CMD_INFO
  int firmware = 0;          // 0x0004
  bool softdeviceVariant = false, watchdog = false;
  int board = -1;  // CMD_INFO byte 57, unknown until the first successful read
  int bank = 0;   // 1 A, 2 B: the bank running (0: older firmware, updates through its bootloader)
  int slotCount = 8;  // slots it has (it says so from firmware 0x002A; older ones have 8)
  // Behind a NekoVR receiver's hub: the hub (its instance id) and the radio's port on it, its number ("Radio 3").
  std::string hub;
  int hubPort = 0;
  int syncMode = -1, syncRank = 0, syncPeers = 0;   // in step: -1 unknown, 0 on its own, 1 leading, 2 following (cmd 0x44)
  bool ReceiverRadio() const { return hubPort > 0 && SingleImageRadio(); }   // one of a NekoVR receiver's radios
  void ReadBoardInfo(const std::array<uint8_t, 61>& info) {
    softdeviceVariant = info[6] != 0;
    board = info[57];
    bank = info[59];
  }
  const lh::doorman_boards::Board* FirmwareBoard() const {
    return lh::doorman_boards::FindExact(board, softdeviceVariant);
  }
  bool NordicDfu() const {   // updates through Nordic's open DFU bootloader (doorman/boards)
    const auto* b = lh::doorman_boards::Find(board, softdeviceVariant);
    return b && std::strcmp(b->bootloader, "nordic_dfu") == 0;
  }
  bool Banked() const { return bank != 0; }   // runs the two-bank layout: updates itself
  bool SingleImageRadio() const {   // Index or NekoVR radio build: installed through Valve's bootloader
    const auto* b = lh::doorman_boards::Find(board, softdeviceVariant);
    return b && (b->indexRadio || b->nekoRadio);
  }
  bool NekoRadio() const {
    const auto* b = lh::doorman_boards::Find(board, softdeviceVariant);
    return b && b->nekoRadio;
  }
  bool NekoSync() const {   // a synced NekoVR receiver's build
    const auto* b = lh::doorman_boards::Find(board, softdeviceVariant);
    return b && b->nekoSync;
  }
  bool Tundra() const {   // a Tundra receiver's build
    const auto* b = lh::doorman_boards::Find(board, softdeviceVariant);
    return b && b->tundra;
  }
  // An Index or NekoVR radio from before their bank build: it moves onto the banks once through Valve's bootloader
  // (openhouse-updater or openhouse-installer), then updates itself like every dongle.
  bool ValveSingleImage() const { return SingleImageRadio() && !Banked(); }
  uint32_t uptimeMs = 0, resetReason = 0;
  uint32_t crashCount = 0, crashType = 0, crashPc = 0;
  bool linkOn = true;
  bool names = false;    // keeps the devices' names (firmware 0x0025+, cmd 0x34/0x35)
  // the pairing list (firmware 0x003B+): every device paired, spares too
  bool pairList = false;
  int pairMax = 0;
  std::vector<PairedDevice> pairedList;
  // pairing
  bool pairing = false;
  int pairTarget = -1;   // slot the pairing goes to (-1: first free)
  double pairUntil = 0;  // host time the pairing window closes (estimate)
  // channels
  uint16_t channelMask = 0;
  uint16_t homeMask = 0xFFFF;
  bool haveHome = false;
  // firmware adaptive-hopping tuning (cmd 0x30, fw 0x0034+)
  // low latency (cmd 0x4A, fw 0x0051+): off as ever, on drops late frames instead of queueing them;
  // per slot, what its radio says it runs (0xFF: not known, an older radio)
  bool haveLatency = false;
  bool lowLatency = false;
  std::array<uint8_t, kSlots> latencyRadio{};
  // testing switches (cmd 0x4B, fw 0x0052+, RAM only): DML_TST_* bits; per slot, what its radio runs (0xFF: not known)
  bool haveTesting = false;
  uint8_t testFlags = 0;
  std::array<uint8_t, kSlots> testRadio{};
  // (fw 0x0058+) per slot, the switches its radio takes (0xFF: not known yet); with them the DC/DC switch (0x10)
  bool haveDcdc = false;
  std::array<uint8_t, kSlots> testMask{};
  // (fw 0x0058+, cmd 0x4C) per slot, its own converter setting: 0 the switch, 1 off, 2 on
  std::array<uint8_t, kSlots> testDcdc{};
  bool haveHopTuning = false;
  lh::DoormanChannelPolicy::HopTuning hopTuning;
  std::array<uint8_t, kHops> hopChannel{}, hopLoss{};
  // Rolling ~60 s per-channel loss statistics (only counted while active & channel on).
  std::array<float, kHops> hopLossAvg{};
  std::array<uint8_t, kHops> hopLossPeak{};
  std::array<uint16_t, kHops> hopLossCount{};
  int hopLossSamples = 0;
  // Firmware adaptive-hopping auto-drop tracking (in-home channels paused by dongle).
  std::array<uint16_t, kHops> hopAutoDropCount{};
  std::array<uint16_t, kHops> hopAutoDropSec{};
  int hopAutoDropTotalEvents = 0;
  int hopAutoDropNow = 0;
  // Continuous channel diagnostic (debug mode) session & summary.
  ChannelDiagState diag;
  uint8_t currentChannel = 0;
  uint32_t joinsHeard = 0;
  // link timing (cmd 0x2D)
  bool haveTiming = false;
  uint32_t cycleUs = 0, slotUs = 0;
  int answerBytes = 0;         // the answer limit now
  int normalAnswerBytes = 0;   // the limit for this many devices (0x0028+; 0 unknown)
  int saturationPercent = -1;  // worst device (0x0028+)
  bool largeAnswers = false;   // saturated: large answers on (0x0028+)
  // derived
  int joined = 0, paired = 0;
  double kBytesPerSec = 0;
  std::array<SlotState, kSlots> slots;
  // last band scan: -dBm per 1 MHz channel from 2400 + scanFirst (255: none)
  std::vector<uint8_t> scan;         // peak -dBm across passes (smallest magnitude = strongest RF)
  std::vector<uint8_t> scanAvg;      // average -dBm across passes
  std::vector<uint8_t> scanBusyPct;  // % of passes stronger than -75 dBm (0..100)
  int scanFirst = 0;
  double scanTime = 0;
  bool scanPeakHold = false;
  int scanPasses = 0;
  int scanProgress = 0;              // non-zero while a multi-pass RF scan is running
  int scanTotal = 0;
  // Antenna diversity (cmds 0x70/0x71; a board with an antenna switch: the Doorman Dongle). RAM only on the dongle:
  // auto again after every restart. antMode 0 auto, 1 A only, 2 B only; antNow the antenna selected now (0 A, 1 B).
  bool haveAntenna = false;
  int antMode = 0, antNow = -1;
  // With a switch the scan covers each antenna (scanAnt[0] A, [1] B, as scan / scanAvg / scanBusyPct); scan
  // itself is then the worse of the two per channel, for the channel grades and the auto-pick.
  struct AntennaScan { std::vector<uint8_t> peak, avg, busyPct; };
  std::array<AntennaScan, 2> scanAnt{};
  // firmware with timing modes and repeaters (it answers 0x3F), asked again after a reset
  bool extras = false;
  // timing mode (0x2D, read with the link timing above)
  int modeRequested = -1, modeNow = -1;   // byte 20, byte 44 (in effect: changes at a cycle's start)
  uint32_t exAvgUs = 0, exMaxUs = 0;
  double timingTime = 0;                  // host time of the last 0x2D read
  int modeTarget = -1;                    // a mode this app set, not yet confirmed in effect (-1: none)
  // what the app did by itself (restored the pinned mode), for a toast: the count goes up per note
  int timingNotes = 0;
  std::string timingNote;
  bool timingNoteError = false;
  // repeater (read every second; nothing in these reads resets anything)
  uint32_t netBase = 0;                // its own network base (0x27 bytes 38-41)
  bool haveRole = false;
  int role = 0, roleRunning = 0;       // 0 main, 1 repeater (stored / running)
  int satId = 0;                       // repeater: its id
  uint32_t mainBase = 0;               // repeater: the main's network base
  uint8_t satMask = 0;                 // main: the repeater ids it asks
  int reserveUs = 0;                   // main: cycle time kept for the repeaters now
  // main: per repeater id, rates over the last second
  struct RelaySat { double asksPerSec = 0, srepsPerSec = 0, acceptedPerSec = 0; uint32_t msSinceSrep = 0xFFFFFFFF; };
  std::array<RelaySat, kMaxRepeaters> relaySats{};
  // main (firmware 0x0032+): relaying now (only while devices lose answers), and the repeaters that joined on
  // their own over the air, with what they said of themselves
  bool relaying = false;
  int uselessFor = 0;                  // s before a repeater that took back too little is asked again (0: none)
  uint8_t autoMask = 0;
  uint8_t autoSeen = 0;                // ids a repeater joined on its own since this app started (not one set by hand)
  struct AutoRep { std::string serial; int board = -1, firmware = 0, state = -1, hearsMainRssi = 0, heardRssi = 0; };
  std::array<AutoRep, kMaxRepeaters> autoReps{};
  bool autoRepeater = false;           // a repeater on its own (it heard a main with devices); stored role 0
  bool repeaterEnabled = true;         // repeater mode (0x31): off, it's never a repeater, on its own or by hand
  bool ledAlwaysOn = false;            // keep LED always on (0x4D, fw 0x0059+): disables 60 s auto-dim
  // Compatibility mode and the USB fail-safe (0x4E, fw 0x005A+). usbMode: -1 not known, 0 all interfaces, 1
  // compatibility mode, 2 the fail-safe (the USB controller or hub couldn't keep it; until it restarts).
  bool compat = false;
  int usbMode = -1, slotsLive = 0, failsafeWhy = 0;
  int satState = -1;                   // repeater: its LED state, 0 looking, 1 standby, 2 relaying, 3 weak
  // main: per slot, over the last second: answers relayed by a repeater, and taken in order
  std::array<double, kSlots> relayRelayedPerSec{}, relayAcceptedPerSec{};
  std::array<int, kSlots> relaySatRssi{};   // dBm at the repeater (its last SREP), 0 none
  // repeater (on USB): its own status
  bool satSynced = false;
  int satChannel = 0, satMainRssi = 0;
  double satCyclesPerSec = 0, satNeedsPerSec = 0, satSrepsPerSec = 0;
  std::array<double, kSlots> satHeardPerSec{};
  std::array<int, kSlots> satHeardRssi{};
};

class Dongle {
 public:
  Dongle(std::array<std::string, kInterfaces> paths, std::string serial);
  explicit Dongle(DongleState fake);   // (testing) shows this state, opens nothing, runs nothing
  ~Dongle();
  const std::string& Serial() const { return serial_; }
  const std::string& Path() const { return paths_[0]; }
  bool Alive() const { return alive_; }  // false once unplugged (the manager drops it)
  DongleState Snapshot() const;

  // Actions (queued; the result comes back through the callback, on the worker thread).
  using Done = std::function<void(bool ok, const std::string& message)>;
  // replace (firmware 0x003C+): with every slot's device on, the device being paired replaces the one connected last
  // (the dongle turns it off once the new one is there) instead of being paired as a spare.
  void Pair(int seconds, int slot, Done done, bool replace = false);  // slot -1: the first free one
  void StopPairing(Done done);
  void Forget(int slot, Done done);             // -1: every slot
  void PowerOff(int slot, Done done);           // host command 0x9f "off!" through the radio
  void PowerOffAll(Done done);                  // every device on now
  void Identify(int slot, Done done);           // read its config over the radio for its name
  // Read unnamed devices' configs by itself (off while the driver runs: it names them).
  void SetAutoIdentify(bool on) { autoIdentify_ = on; }
  void SetHub(const std::string& hub, int port);   // where it sits on a NekoVR receiver (DongleManager's scan)
  // RSSI over 2400..2480 MHz (pauses the link ~0.2 s per pass; multi-pass inserts safe gaps when devices are active).
  void Scan(Done done, int passes = 1);
  // Continuous channel diagnostics (debug mode): collects unbounded loss/auto-drop and optional RF sweeps.
  void StartChannelDiag(DiagMode mode);
  void StopChannelDiag();
  void ClearChannelDiag();
  // Allowed hop channel mask (cmd 0x36, fw 0x002F+; at least 4 channels on fw 0x003A+, 5 before, 8 before 0x0030).
  void SetHome(uint16_t mask, Done done);
  // Firmware adaptive-hopping thresholds (cmd 0x30, fw 0x0034+, RAM only).
  void SetHopTuning(const lh::DoormanChannelPolicy::HopTuning& tuning, Done done);
  void ResetChannelStats();
  void Reset(Done done);
  void EnterBootloader(Done done);              // UF2 drive (firmware update)
  // Writes `image` (built for the bank not running) and restarts into it (lh/dongle_bank.hpp).
  // progress gets 0..1 while it writes; done ends it.
  void BankUpdate(std::vector<uint8_t> image, std::function<void(float)> progress, Done done);
  void ClearCrash(Done done);
  // Updates a slot's device radio over the air (radio-fw air_update): sends `image`, has the radio check
  // it and restart into it. done(true, "restarting"): it rejoins on the new radio; done(true, "turnOn"):
  // its radio has no restart, so the device was turned off and installs when turned on.
  void UpdateRadio(int slot, std::string image, uint32_t version, std::function<void(float)> progress, Done done);
  void SetNickname(int slot, const std::string& name);
  // Stores the name on the dongle (firmware with names): it goes wherever the dongle goes.
  void SetName(int slot, std::string name, Done done);
  // The pairing list (firmware 0x003B+): read every 15 s, every 2 s while the page showing it calls WantPairedList
  // each frame. Forgetting one frees its slot; a name set here follows the device to whatever slot it takes.
  void WantPairedList() { wantList_ = true; }
  void ForgetPaired(int index, Done done);
  void RenamePaired(int index, std::string name, Done done);
  // Names learned elsewhere (the driver's telemetry, the remembered list), by pairing id.
  void SetKnown(const std::string& pairId, const Identity& id);
  // Timing mode (0x2D): sets it; the mode in effect is confirmed from byte 30 at the next reads.
  void SetTimingMode(int mode, Done done);
  // The mode kept for this dongle (-1: none): re-applied when it connects or comes back from a reset,
  // if its firmware has it. The worker waits for the first call before deciding at connect.
  void SetKeepMode(int mode) { keepMode_ = mode; }
  // The Timing page is showing this dongle: call every frame. 0x2D is read only while it does.
  // Repeater (0x3F/0x3C): this dongle's role (1: a repeater of the main whose network base is given, as
  // repeater id satId; 0: back to a normal dongle), and on a main the repeater ids it asks.
  void SetRole(int role, int satId, uint32_t mainBase, Done done);
  // save: also into the dongle's flash now (a page erase halts its radio ~85 ms: set-up only). Without it
  // the mask is in RAM at once and saved by the dongle once nothing is connected.
  void SetRepeaters(uint8_t mask, bool save, Done done);
  // Repeater mode on or off (0x31, kept on the dongle). Off: never a repeater, and one now goes back to normal.
  void SetRepeaterMode(bool on, Done done);
  // Keep dongle LED always on (0x4D, fw 0x0059+, kept on the dongle): disables 60 s auto-dim.
  void SetLedAlwaysOn(bool on, Done done);
  // Compatibility mode (0x4E, fw 0x005A+, kept on the dongle): 4 slots and 2 USB interfaces. The dongle restarts.
  void SetCompat(bool on, Done done);
  // Antenna diversity mode (0x70, until the dongle restarts): 0 auto, 1 A only, 2 B only.
  void SetAntennaMode(int mode, Done done);
  // Low latency (0x4A, kept on the dongle): on, the radios drop frames rather than deliver them late.
  void SetLowLatency(bool on, Done done);
  // Testing switches (0x4B, until the dongle restarts): DML_TST_* bits.
  void SetTestFlags(uint8_t flags, Done done);
  // A repeater of this main, over the air (cmd 0x43, firmware 0x0035+ on both): its board and running bank, then
  // the firmware for its other bank, and it restarts into it. image(board, softdevice, bank) gives that firmware.
  void RepeaterBankUpdate(int satId, std::function<std::vector<uint8_t>(int board, bool softdevice, int bank)> image,
                          std::function<void(float)> progress, Done done);

 private:
  struct Reply { int status = -1; std::array<uint8_t, 61> data{}; };
  bool fake_ = false;                  // (testing) a stand-in: settings change its state only
  void Run();
  bool OpenControl();
  void OpenNextStream();
  void Close();
  bool Command(uint8_t cmd, const uint8_t* args, size_t n, Reply* reply, int timeoutMs = 300);
  bool RunOneScanSweep(std::vector<uint8_t>* sweep, uint8_t antenna = 0);   // antenna: 0 default, 1 A, 2 B (0x22 byte 1)
  void PollAntenna(double now);
  void ReadPending(int timeoutMs);
  void OnReport(const uint8_t* r, int n);
  void OnFrame(int slot, const uint8_t* f, int n);
  void Poll(double now);
  void PollDiag(double now);
  void FinishDiag(double now);
  void PollStats(int slot, double now);
  bool FeatureRead(int slot, uint8_t* data, size_t size);
  void Queue(std::function<void()> action);
  void Ident(int slot);
  void PollTiming(double now);
  void PollRepeater(double now);
  bool ReadTiming(uint8_t mode, double now);   // 0x2D [mode]; 0xFF: keep (read)
  void TakeTiming(const uint8_t* d, double now);
  void Note(const std::string& text, bool error);

  const std::array<std::string, kInterfaces> paths_;
  const std::string serial_;
  int nextStreamToOpen_ = 1;               // sibling interfaces 1..4 opened incrementally after dev0_ is live
  void* dev0_ = nullptr;                   // hid_device*: devs_[0]
  void* devs_[kInterfaces] = {};
  uint8_t seq_ = 0;
  std::thread thread_;
  std::atomic<bool> stop_{false}, alive_{true};

 public:
  void RequestStop() { stop_ = true; }   // its thread ends after the request it's in

 private:

  mutable std::mutex mutex_;  // state_, actions_, known_
  DongleState state_;
  std::deque<std::function<void()>> actions_;
  std::vector<std::pair<std::string, Identity>> known_;

  // worker-thread only
  struct Counters {
    bool have = false;
    double t = 0;
    uint32_t v[15]{};
    uint32_t air = 0, decoded = 0;
    uint16_t devDrops = 0, devReplyDrops = 0;
    uint64_t imu = 0, light = 0, input = 0;
    uint64_t imu0 = 0, light0 = 0, input0 = 0;
  };
  std::array<Counters, kSlots> counters_{};
  std::array<double, kSlots> rssiAvgD_{}, rssiAvgT_{};   // -dBm averages over channels (0: none yet)
  std::array<std::vector<uint8_t>, kSlots> frag_;
  std::array<int, kSlots> packSeq_{};   // packed reports: the next seq expected (-1: wait for an item start)
  std::array<int, kSlots> identTried_{};  // ident attempts made
  std::atomic<bool> autoIdentify_{false};
  std::array<int, kSlots> configTried_{};  // config reads made for a name
  std::array<double, kSlots> configNext_{};
  // a feature read waiting for the device's 'P' answer
  int waitSlot_ = -1;
  std::vector<uint8_t> waitReply_;
  bool waitDone_ = false;
  // an air updater reply being waited for (AirRequest): slot, its op letter, and a check of it
  int airSlot_ = -1;
  char airSub_ = 0;
  std::function<bool(const std::vector<uint8_t>&)> airWant_;
  std::vector<uint8_t> airReply_;
  bool airDone_ = false;
  // One command relayed to repeater satId; its USB-style reply ([cmd][seq][status][data]) or empty after timeout.
  std::vector<uint8_t> RepeaterCommand(int satId, const std::vector<uint8_t>& inner, double timeout);
  // `sends`: how often the request went out (an answer to a resend can't tell which one it answers).
  std::vector<uint8_t> AirRequest(int slot, char sub, const std::string& payload,
                                  std::function<bool(const std::vector<uint8_t>&)> want = nullptr, int tries = 4,
                                  int* sends = nullptr);
  std::array<double, kSlots> radioAskT_{};
  std::array<int, kSlots> radioTries_{};
  double nextLive_ = 0, nextSlow_ = 0, nextStats_ = 0, nextList_ = 0;
  std::atomic<bool> wantList_{false};
  void PollPairedList(double now);
  // timing mode
  std::atomic<int> keepMode_{-2};             // -2: the UI hasn't said yet
  double nextTiming_ = 0, confirmUntil_ = 0;
  bool applyPending_ = true;                  // connected (or reset): re-apply the kept mode once
  bool wasRepeater_ = false;                  // was in the repeater role: re-apply when back to normal
  int applyTries_ = 0;
  uint32_t lastUptime_ = 0;
  bool probed_ = false;                       // extras asked (again after a reset)
  void ProbeFeatures();
  // repeater counters (0x3D / 0x3E totals), for the rates
  struct RepCounters { bool have = false; int running = 0; double t = 0; uint32_t sat[kMaxRepeaters][3]{}; uint32_t slot[kSlots][2]{}; uint32_t me[3]{}; uint32_t heard[kSlots]{}; };
  RepCounters rep_;
  // antenna counters (0x71 polls A @6, polls B @14), for the per-antenna poll rates
  int antProbe_ = -1;                         // 0x70 answered as a switch: -1 not asked yet, 0 no, 1 yes
  int antMisses_ = 0;                         // 0x70 asks without an answer in a row
  struct AntCounters { bool have = false; double t = 0; uint32_t polls[2]{}; };
  std::array<AntCounters, kSlots> antCounters_{};
  double nextRepeater_ = 0;
  struct ChannelSample { uint16_t mask = 0; std::array<uint8_t, kHops> loss{}; };
  std::deque<ChannelSample> chHistory_;
  uint16_t prevChannelMask_ = 0xFFFF;
  uint16_t prevHomeMask_ = 0xFFFF;
  bool havePrevChannelMask_ = false;
  // Continuous channel diagnostic accumulators (worker-thread only, O(1) memory).
  static constexpr size_t kScanBins = 81;  // 2400..2480 MHz
  bool diagActive_ = false;
  std::atomic<bool> diagStopReq_{false};
  DiagMode diagMode_ = DiagMode::Hybrid;
  double diagStart_ = 0, nextDiagRf_ = 0, nextDiagClock_ = 0;
  int diagLossTicks_ = 0, diagRfPasses_ = 0;
  std::array<uint64_t, kHops> diagLossSum_{};
  std::array<uint16_t, kHops> diagLossCount_{};
  std::array<uint8_t, kHops> diagLossPeak_{};
  std::array<uint16_t, kHops> diagAutoDropCount_{};
  std::array<uint16_t, kHops> diagAutoDropSec_{};
  std::vector<uint8_t> diagRfPeak_;
  std::array<uint32_t, kScanBins> diagRfSum_{};
  std::array<uint32_t, kScanBins> diagRfCnt_{};
  std::array<uint32_t, kScanBins> diagRfBusy_{};
};

// Every Doorman Dongle plugged in, found again every two seconds.
class DongleManager {
 public:
  DongleManager();
  ~DongleManager();
  void Poll(double now);
  const std::vector<std::shared_ptr<Dongle>>& Dongles() const { return dongles_; }

 private:
  struct Found { std::array<std::string, kInterfaces> paths; std::string serial, hub; int hubPort = 0; };
  void Scan();  // background thread: uses zero-I/O ListHid on Windows via ScanDoormanDongles()

  std::vector<std::shared_ptr<Dongle>> dongles_;
  std::mutex foundMutex_;
  std::vector<Found> found_;
  bool foundFresh_ = false;
  std::atomic<bool> stop_{false};
  std::thread scanner_;
};

double Now();  // seconds, steady clock

}  // namespace openhouse::dongle
