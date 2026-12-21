// Doorman dongle boards, made by doorman/tools/boards.py from doorman/boards/*.json. Don't edit:
// change the board files and run `python3 doorman/tools/boards.py cpp src/common/doorman_boards.hpp`.
#pragma once
#include <algorithm>
#include <cctype>
#include <cstring>
#include <string>

namespace lh::doorman_boards {

struct Board {
  const char* name;        // build name: firmwares/dongle/<name>.zip
  int id;                  // cmd 0x01 byte 57
  bool softdevice;         // its bootloader keeps a SoftDevice (cmd 0x01 byte 6)
  const char* display;
  const char* note;
  const char* soc;         // "nrf52840" or "nrf52833"
  const char* bootloader;  // "uf2", "nordic_dfu" or "valve_serial"
  bool indexRadio;
  bool nekoRadio;            // a NekoVR receiver's radio build (same flash as the Index, its own product string)
  bool nekoSync;             // ... for a synced receiver (its stock firmware: the Valve VR Radio sync build)
  bool tundra;               // ... for a Tundra receiver (its stock firmware: Valve VR Radio)
  bool dfuByPads;
  const char* slimevrBoard;  // optional CONFIG_BOARD name from SlimeVR nRF Receiver `info`
};

// Ids up to this are openhouse's own dongles (the installer's tiles); the others are listed under Other Dongles.
inline constexpr int kLastOwnId = 4;
inline bool Other(const Board& b) { return b.id > kLastOwnId; }

inline constexpr Board kBoards[] = {
  {"nosd", 0, false, "ProMicro nRF52840", "Adafruit bootloader. Soldering an antenna to the board is highly recommended", "nrf52840", "uf2", false, false, false, false, false, "promicro_uf2"},
  {"sd", 0, true, "ProMicro nRF52840", "Adafruit bootloader. Soldering an antenna to the board is highly recommended", "nrf52840", "uf2", false, false, false, false, false, "promicro_uf2"},
  {"holyiot", 1, false, "Holyiot 21017", "Nordic bootloader", "nrf52840", "nordic_dfu", false, false, false, false, false, "holyiot_21017"},
  {"pca10059", 2, false, "Nordic PCA10059 Dongle", "Nordic bootloader", "nrf52840", "nordic_dfu", false, false, false, false, false, "nrf52840dongle"},
  {"kuroshin", 3, false, "Kuroshin", "It needs to be put into DFU mode by opening the dongle and shorting two pins", "nrf52840", "nordic_dfu", false, false, false, false, true, ""},
  {"idx", 4, true, "Valve Index", "The headset's own radio. Index only", "nrf52840", "valve_serial", true, false, false, false, false, ""},
  {"generic840", 5, false, "Generic nRF52840", "Adafruit bootloader", "nrf52840", "uf2", false, false, false, false, false, ""},
  {"generic840_sd", 5, true, "Generic nRF52840", "Adafruit bootloader", "nrf52840", "uf2", false, false, false, false, false, ""},
  {"generic833", 6, false, "Generic nRF52833", "Adafruit bootloader", "nrf52833", "uf2", false, false, false, false, false, ""},
  {"generic833_sd", 6, true, "Generic nRF52833", "Adafruit bootloader", "nrf52833", "uf2", false, false, false, false, false, ""},
  {"generic840_dfu", 7, false, "Generic nRF52840", "Nordic bootloader", "nrf52840", "nordic_dfu", false, false, false, false, false, ""},
  {"generic833_dfu", 8, false, "Generic nRF52833", "Nordic bootloader", "nrf52833", "nordic_dfu", false, false, false, false, false, ""},
  {"sk_cheesecake_recv33", 9, false, "SK Cheesecake Receiver 33", "SlimeVR receiver (UF2)", "nrf52833", "uf2", false, false, false, false, false, "sk_cheesecake_recv33"},
  {"foxdongle33", 10, false, "FoxDongle33", "SlimeVR receiver (UF2)", "nrf52833", "uf2", false, false, false, false, false, "foxdongle33_uf2"},
  {"nekonya", 11, false, "NekoNya Receiver", "SlimeVR receiver (UF2)", "nrf52833", "uf2", false, false, false, false, false, "nekonya_uf2"},
  {"dawnrx_2", 12, false, "Dawn Tracker Receiver 2", "SlimeVR receiver (UF2)", "nrf52833", "uf2", false, false, false, false, false, "dawnrx_2_uf2"},
  {"butterfly_p2", 13, false, "SlimeVR Butterfly P2", "SlimeVR receiver (UF2)", "nrf52833", "uf2", false, false, false, false, false, "butterfly_p2_uf2"},
  {"butterfly_p5", 14, false, "SlimeVR Butterfly P5", "SlimeVR receiver (UF2)", "nrf52833", "uf2", false, false, false, false, false, "butterfly_p5_uf2"},
  {"butterfly_dg1", 15, false, "SlimeVR Butterfly DG1", "SlimeVR receiver (UF2)", "nrf52833", "uf2", false, false, false, false, false, "butterfly_dg1_uf2"},
  {"aerorx_r1", 16, false, "AeroRX R1", "SlimeVR receiver (UF2)", "nrf52840", "uf2", false, false, false, false, false, "aerorx_r1_uf2"},
  {"estenova_r1", 17, false, "Estenova R1", "SlimeVR receiver (UF2)", "nrf52840", "uf2", false, false, false, false, false, "estenova_r1_uf2"},
  {"styria_r1", 18, false, "Styria R1", "SlimeVR receiver (UF2)", "nrf52840", "uf2", false, false, false, false, false, "styria_r1_uf2"},
  {"foxdongle", 19, false, "FoxDongle", "SlimeVR receiver (UF2)", "nrf52840", "uf2", false, false, false, false, false, "foxdongle_uf2"},
  {"foxdongleneo", 20, false, "FoxDongleNEO", "SlimeVR receiver (UF2)", "nrf52840", "uf2", false, false, false, false, false, "foxdongleneo_uf2"},
  {"foxpromicro_rfek", 21, false, "FoxProMicro RFEK", "SlimeVR receiver (UF2)", "nrf52840", "uf2", false, false, false, false, false, "foxpromicro_rfek_uf2"},
  {"etee_dongle", 22, false, "etee Dongle", "SlimeVR receiver (UF2)", "nrf52840", "uf2", false, false, false, false, false, "etee_dongle_uf2"},
  {"nekovr", 23, true, "NekoVR Receiver (Index HMD)", "An Index HMD NekoVR receiver's radio", "nrf52840", "valve_serial", false, true, false, false, false, ""},
  {"nekovr_sync", 24, true, "NekoVR Receiver (Valve VR Radio)", "A synced NekoVR receiver's radio", "nrf52840", "valve_serial", false, true, true, false, false, ""},
  {"tundra", 25, true, "Tundra Receiver", "A Tundra Labs SW receiver's radio", "nrf52840", "valve_serial", false, true, false, true, false, ""},
  {"doormandongle", 100, false, "Doorman Dongle", "Openhouse antenna-diversity receiver (UF2)", "nrf52840", "uf2", false, false, false, false, false, ""},
};

// The board a dongle runs: by its id, and for boards sharing one, whether its bootloader keeps a SoftDevice.
inline const Board* Find(int id, bool softdevice) {
  const Board* any = nullptr;
  for (const auto& b : kBoards)
    if (b.id == id) {
      if (b.softdevice == softdevice) return &b;
      if (!any) any = &b;
    }
  return any;
}

// Strict lookup: returns nullptr when the exact (id, softdevice) variant is not packaged.
inline const Board* FindExact(int id, bool softdevice) {
  for (const auto& b : kBoards)
    if (b.id == id && b.softdevice == softdevice) return &b;
  return nullptr;
}

inline const Board* Named(const std::string& name) {
  for (const auto& b : kBoards)
    if (name == b.name) return &b;
  return nullptr;
}

// Exact identifier match against SlimeVR `info` Board (or Target's board token before '/').
// Never substring-matches so unknown board revisions (e.g. foxdongle_uf2_rev2) are rejected.
inline const Board* BySlimeVrBoard(const std::string& board, const std::string& target) {
  auto normalize = [](std::string s) {
    size_t a = 0;
    while (a < s.size() && std::isspace(static_cast<unsigned char>(s[a]))) ++a;
    size_t z = s.size();
    while (z > a && std::isspace(static_cast<unsigned char>(s[z - 1]))) --z;
    s = s.substr(a, z - a);
    std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return char(std::tolower(c)); });
    return s;
  };
  const std::string b = normalize(board);
  std::string t = normalize(target);
  const size_t slash = t.find('/');
  if (slash != std::string::npos) t = t.substr(0, slash);
  if (b.empty() && t.empty()) return nullptr;
  for (const auto& entry : kBoards) {
    if (!entry.slimevrBoard || !entry.slimevrBoard[0]) continue;
    const std::string id = normalize(entry.slimevrBoard);
    const std::string idSoc = id + "_" + normalize(entry.soc);
    if ((!b.empty() && (b == id || b == idSoc)) || (!t.empty() && (t == id || t == idSoc))) return &entry;
  }
  return nullptr;
}

inline std::string SlimeVrUnsupportedReason(const std::string& board, const std::string& target) {
  auto lower = [](std::string s) {
    std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return char(std::tolower(c)); });
    return s;
  };
  const std::string b = lower(board), t = lower(target);
  if (b == "butterfly_p3" || b == "kounolab_dongle_uf2" || t.find("/nrf52820") != std::string::npos || t == "nrf52820")
    return "nRF52820 (32 KB RAM) cannot run Doorman firmware (requires >= 128 KB RAM)";
  if (b == "butterfly_p1_uf2" || b == "butterfly_p1" || t.find("nrf21540") != std::string::npos)
    return "nRF21540 4-pin FEM is not yet supported";
  if (b == "xiao_ble" || b == "xiao_ble_nrf52840" || t.rfind("xiao_ble/", 0) == 0)
    return "Seeed XIAO BLE (0x27000 SoftDevice layout) is not yet supported";
  return {};
}

// Its zip in a package (firmwares/dongle/<name>.zip) and the files in it.
inline std::string ZipName(const Board& b) { return std::string(b.name) + ".zip"; }
inline const char* InstallEntry(const Board& b) {
  return std::strcmp(b.bootloader, "uf2") == 0 ? "install.uf2" : std::strcmp(b.bootloader, "valve_serial") == 0 ? "image.bin" : "install.hex";
}
// The bank image to send for a self-update: the bank that isn't running (runningBank: 1 A, 2 B).
inline const char* BankEntry(int runningBank) { return runningBank == 1 ? "bank-b.bin" : "bank-a.bin"; }

}  // namespace lh::doorman_boards
