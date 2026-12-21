#include "platform/platform.hpp"
#include "common/i18n.hpp"
#include "common/ui_language.hpp"
#include "common/ui_fonts.hpp"
#include "ui.hpp"

#include <imgui.h>
#include <nlohmann/json.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <thread>

#include "common/dongle_bank.hpp"
#include "common/dongle_firmware.hpp"
#include "common/doorman_channel_settings.hpp"
#include "common/nordic_dfu.hpp"
#include "common/ui_scale.hpp"
#include "common/ui_theme.hpp"
#include "doorman_homes.hpp"
#include "lh/telemetry.hpp"
#include "lh/version.hpp"
#include "update_check.hpp"

#ifndef _WIN32
#include <fcntl.h>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>
extern char** environ;
#endif

#ifdef _WIN32
#include <numbers>
#include <windows.h>
#endif

namespace openhouse::dongle {
namespace {
using json = nlohmann::json;
namespace fs = std::filesystem;


// openhouse-overlay's colours
const ImVec4 kGood{0.36f, 0.80f, 0.45f, 1}, kWarn{1.00f, 0.78f, 0.30f, 1}, kBad{1.00f, 0.42f, 0.40f, 1},
    kInfo{0.45f, 0.70f, 1.00f, 1}, kOff{0.55f, 0.58f, 0.62f, 1}, kAccent{1.00f, 0.86f, 0.55f, 1};

// The device's link key with this dongle (ai/doorman/link-keys.md): a word and its color.
static const char* KeyWord(int key, ImVec4* color) {
  switch (key) {
    case 1: *color = kWarn; return TR("none");
    case 2: *color = kWarn; return TR("exchanging");
    case 3: *color = kGood; return TR("ok");
    case 4: *color = kBad; return TR("other dongle");
    case 5: *color = kOff; return TR("checking");
    default: *color = kOff; return TR("not supported");
  }
}
static void KeyLine(int key) {   // a slot card's line
  ImVec4 c;
  const char* w = KeyWord(key, &c);
  if (key == 4) ImGui::TextColored(c, "%s", TR("Key: other dongle, pair again"));
  else ImGui::TextColored(c, "%s", lh::i18n::Fmt(TR("Key: %s"), w).c_str());
}
static void KeyCell(const SlotState& s) {   // a table's cell
  if (!s.active) { ImGui::TextDisabled("-"); return; }
  ImVec4 c;
  const char* w = KeyWord(s.key, &c);
  ImGui::TextColored(c, "%s", w);
}


fs::path SettingsPath() { return lh::platform::FsPath(lh::platform::ConfigDirectory()) / "dongle.json"; }

// Timing modes (0x2D): one word each; any mode the app doesn't offer is "Custom".
const char* ModeWord(int m) { return m == 1 ? TR("Classic") : m == 3 ? TR("Adaptive") : m >= 0 ? TR("Custom") : "?"; }
const char* ModeLabel(int m) { return m == 1 ? TR("1 Classic") : m == 3 ? TR("3 Adaptive") : ModeWord(m); }

ImU32 U32(const ImVec4& c, float alpha = 1) { return ImGui::ColorConvertFloat4ToU32(ImVec4(c.x, c.y, c.z, c.w * alpha)); }

const char* ModeTag(int m) { return m == kDefaultTimingMode ? TR("DEFAULT") : nullptr; }   // a mode's badge

// A small pill at p (top left): the text in a colour on a dim fill of that colour. Returns its size.
ImVec2 BadgeSize(const char* text) {
  const float fs = ImGui::GetFontSize();
  const ImVec2 t = ImGui::CalcTextSize(text);
  return ImVec2(t.x + fs * 0.8f, t.y + fs * 0.2f);
}
ImVec2 Badge(ImDrawList* dl, ImVec2 p, const char* text, const ImVec4& c, float alpha = 1) {
  const float fs = ImGui::GetFontSize();
  const ImVec2 s = BadgeSize(text);
  dl->AddRectFilled(p, ImVec2(p.x + s.x, p.y + s.y), U32(c, 0.2f * alpha), fs * 0.3f);
  dl->AddText(ImVec2(p.x + fs * 0.4f, p.y + fs * 0.1f), U32(c, alpha), text);
  return s;
}

// A status dot; `frame`: centred on a frame-height row (after AlignTextToFramePadding).
void Dot(const ImVec4& color, float radius = 5, bool frame = false) {
  const ImVec2 p = ImGui::GetCursorScreenPos();
  const float h = frame ? ImGui::GetFrameHeight() : ImGui::GetTextLineHeight();
  ImGui::GetWindowDrawList()->AddCircleFilled(ImVec2(p.x + radius, p.y + h / 2), radius, U32(color));
  ImGui::Dummy(ImVec2(radius * 2 + 4, frame ? ImGui::GetTextLineHeight() : h));
  ImGui::SameLine();
}

// A page's title: large, with its icon before it.
void Title(const char* text, lh::ui::Icon icon) {
  ImGui::PushFont(nullptr, lh::ui::kTitleSize);
  const float s = ImGui::GetTextLineHeight();
  const ImVec2 p = ImGui::GetCursorScreenPos();
  lh::ui::DrawIcon(ImGui::GetWindowDrawList(), icon, ImVec2(p.x + s / 2, p.y + s / 2), s * 0.85f, lh::ui::kAccent);
  ImGui::Dummy(ImVec2(s, s));
  ImGui::SameLine(0, s * 0.45f);
  ImGui::TextUnformatted(text);
  ImGui::PopFont();
  ImGui::Dummy(ImVec2(0, ImGui::GetStyle().ItemSpacing.y));
}

void Title(const char* text) { Title(text, lh::ui::Icon::Dongle); }


// At least width, and wide enough for its label in any language.
float FitWidth(float width, std::initializer_list<const char*> labels) {
  for (const char* l : labels) width = std::max(width, ImGui::CalcTextSize(l).x + ImGui::GetStyle().FramePadding.x * 2);
  return width;
}
bool BigButton(const char* label, float width = 0) { return ImGui::Button(label, ImVec2(width, ImGui::GetFrameHeight() * 1.25f)); }

// A button tinted with a colour: the main action, or a dangerous one.
void PushTint(const ImVec4& c) {   // three colours: pop 3
  ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(c.x * 0.45f, c.y * 0.45f, c.z * 0.45f, 1));
  ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(c.x * 0.6f, c.y * 0.6f, c.z * 0.6f, 1));
  ImGui::PushStyleColor(ImGuiCol_ButtonActive, ImVec4(c.x * 0.75f, c.y * 0.75f, c.z * 0.75f, 1));
}
bool TintButton(const char* label, const ImVec4& c, float width = 0) {
  PushTint(c);
  const bool r = BigButton(label, width);
  ImGui::PopStyleColor(3);
  return r;
}

// A confirmation. body (optional) draws above the buttons instead of text; yes names the action.
bool Confirm(const char* id, const char* text, const char* yes_label = TR("Yes"), const std::function<void()>& body = {},
             bool can = true) {
  bool yes = false;
  if (ImGui::BeginPopupModal(id, nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
    ImGui::PushTextWrapPos(ImGui::GetFontSize() * 28);
    if (body) body();
    else ImGui::TextWrapped("%s", text);
    ImGui::PopTextWrapPos();
    ImGui::Spacing();
    const float w = ImGui::GetFontSize() * 7, h = ImGui::GetFrameHeight() * 1.5f;
    ImGui::BeginDisabled(!can);
    if (ImGui::Button(yes_label, ImVec2(w, h))) { yes = true; ImGui::CloseCurrentPopup(); }
    ImGui::EndDisabled();
    ImGui::SameLine();
    if (ImGui::Button(TR("Cancel"), ImVec2(w, h))) ImGui::CloseCurrentPopup();
    ImGui::EndPopup();
  }
  return yes;
}

// A summary tile: a big value and what it is.
void Tile(const char* id, const char* value, const char* label, const ImVec4& color, float width) {
  const ImGuiStyle& st = ImGui::GetStyle();
  ImGui::PushFont(nullptr, lh::ui::kLargeSize);
  const float big = ImGui::GetTextLineHeight();
  ImGui::PopFont();
  const float h = big + ImGui::GetTextLineHeight() + st.ItemSpacing.y + st.WindowPadding.y * 2 + 2;
  ImGui::BeginChild(id, ImVec2(width, h), ImGuiChildFlags_Borders, ImGuiWindowFlags_NoScrollbar);
  ImGui::PushFont(nullptr, lh::ui::kLargeSize);
  ImGui::TextColored(color, "%s", value);
  ImGui::PopFont();
  ImGui::TextDisabled("%s", label);
  ImGui::EndChild();
}

ImVec4 LossColor(double loss) {
  if (loss < 0) return kOff;
  return loss < 3 ? kGood : loss < 10 ? kWarn : kBad;
}

ImVec4 RssiColor(int rssi) {
  if (!rssi) return kOff;
  return rssi > -65 ? kGood : rssi > -78 ? kWarn : kBad;
}

const char* SignalWord(int rssi) {
  if (!rssi) return "-";
  return rssi > -55 ? TR("excellent") : rssi > -65 ? TR("good") : rssi > -78 ? TR("fair") : TR("weak");
}

int Bars(int rssi) { return !rssi ? 0 : rssi > -55 ? 4 : rssi > -65 ? 3 : rssi > -78 ? 2 : 1; }

// Four signal bars at p (top left), h high, coloured by strength. Returns the width with the gap after.
float DrawBars(ImDrawList* dl, ImVec2 p, float h, int rssi) {
  const float w = h * 0.22f, gap = h * 0.12f;
  const int bars = Bars(rssi);
  for (int i = 0; i < 4; ++i) {
    const float bh = h * (0.35f + 0.65f * float(i + 1) / 4);
    const ImVec2 a(p.x + float(i) * (w + gap), p.y + h - bh), b(a.x + w, p.y + h);
    dl->AddRectFilled(a, b, i < bars ? U32(RssiColor(rssi)) : U32(kOff, 0.3f), 1);
  }
  return 4 * (w + gap);
}
void SignalBars(int rssi) {
  ImVec2 p = ImGui::GetCursorScreenPos();
  const float h = ImGui::GetTextLineHeight();
  p.y += h * 0.3f;    // sit on the text's baseline, not the line's top
  ImGui::Dummy(ImVec2(DrawBars(ImGui::GetWindowDrawList(), p, h, rssi), h));
}

// Antenna diversity (a dongle with an antenna switch, the Doorman Dongle): antenna A (J2) and B (J3), each its colour.
const ImVec4 kAntA = kInfo, kAntB{0.78f, 0.58f, 1.00f, 1};
const ImVec4& AntennaColor(int a) { return a == 0 ? kAntA : a == 1 ? kAntB : kOff; }
const char* AntennaName(int a) { return a == 0 ? TR("Antenna A") : a == 1 ? TR("Antenna B") : TR("Antenna"); }
// The antenna a device is on: the one the dongle is held to, else the one it prefers for this device (-1: not known).
int AntennaInUse(const DongleState& d, const SlotState& s) {
  if (!d.haveAntenna || !s.active) return -1;
  return d.antMode == 1 ? 0 : d.antMode == 2 ? 1 : s.antPref;
}
// One antenna's numbers for a device: "-49 dBm, 1.2 % loss".
std::string AntennaLine(const SlotState::AntennaSide& a) {
  if (!a.rssi) return TR("not heard yet");
  if (a.lossPercent < 0) return lh::i18n::Fmt(TR("%d dBm"), a.rssi);
  return lh::i18n::Fmt(TR("%d dBm, %.1f %% loss"), a.rssi, a.lossPercent);
}
void AntennaTooltip(const DongleState& d, const SlotState& s) {
  if (!ImGui::IsItemHovered(ImGuiHoveredFlags_ForTooltip)) return;
  ImGui::BeginTooltip();
  for (int a = 0; a < 2; ++a) {
    ImGui::TextColored(AntennaColor(a), "%s", AntennaName(a));
    ImGui::SameLine();
    ImGui::TextUnformatted(AntennaLine(s.ant[size_t(a)]).c_str());
  }
  if (d.antMode) ImGui::TextDisabled("%s", d.antMode == 1 ? TR("Held to antenna A") : TR("Held to antenna B"));
  else ImGui::TextDisabled(TR("Switched antennas %d times"), s.antSwitches);
  ImGui::EndTooltip();
}
// A table cell: the letter of the antenna in use, coloured, its numbers in the tooltip.
void AntennaCell(const DongleState& d, const SlotState& s) {
  const int a = AntennaInUse(d, s);
  if (a < 0) { ImGui::TextDisabled("-"); return; }
  ImGui::BeginGroup();
  ImGui::TextColored(AntennaColor(a), "%s", a == 0 ? NOTR("A") : NOTR("B"));
  if (d.antMode) { ImGui::SameLine(0, 4); ImGui::TextDisabled(TR("only")); }
  ImGui::EndGroup();
  AntennaTooltip(d, s);
}

// A small graph with its current value written on it.
void Graph(const char* id, const std::deque<float>& h, float lo, float hi, const ImVec4& color, const char* overlay,
           float width, float height) {
  std::vector<float> v(h.begin(), h.end());
  if (v.empty()) v.push_back(lo);
  ImGui::PushStyleColor(ImGuiCol_PlotLines, color);
  ImGui::PushStyleColor(ImGuiCol_FrameBg, ImVec4(0.06f, 0.07f, 0.09f, 1));
  ImGui::PlotLines(id, v.data(), int(v.size()), 0, overlay, lo, hi, ImVec2(width, height));
  ImGui::PopStyleColor(2);
}

std::string Uptime(uint32_t ms) {
  const uint32_t s = ms / 1000;
  if (s >= 3600) return lh::i18n::Fmt(TR("%u h %02u min"), s / 3600, s / 60 % 60);
  return lh::i18n::Fmt(TR("%u min %02u s"), s / 60, s % 60);
}

// Folders of mounted UF2 drives (the dongle's update mode shows up as one).
std::vector<fs::path> Uf2Drives() {
  std::vector<fs::path> out;
  std::error_code ec;
#ifdef _WIN32
  const DWORD mask = GetLogicalDrives();
  for (int i = 0; i < 26; ++i)
    if (mask & (1u << i)) {
      const fs::path root = std::string(1, char('A' + i)) + ":\\";
      if (fs::exists(root / "INFO_UF2.TXT", ec)) out.push_back(root);
    }
#else
  const char* user = std::getenv("USER");
  std::vector<fs::path> bases = {"/media", "/mnt"};
  if (user) { bases.push_back(fs::path("/run/media") / user); bases.push_back(fs::path("/media") / user); }
  for (const auto& base : bases) {
    if (!fs::is_directory(base, ec)) continue;
    for (const auto& e : fs::directory_iterator(base, ec))
      if (fs::exists(e.path() / "INFO_UF2.TXT", ec)) out.push_back(e.path());
  }
#endif
  return out;
}
}  // namespace

// ---------------------------------------------------------------------------------------------
Ui::Ui() : driver_(lh::telemetry::kDefaultPort) {
  std::ifstream in(SettingsPath());
  const json j = json::parse(in, nullptr, false);
  // Kept in a variable: items() refers to the object it came from.
  const json devices = j.is_object() ? j.value("devices", json::object()) : json::object();
  if (devices.is_object())
    for (const auto& [id, v] : devices.items())
      known_[id] = {v.value("serial", ""), v.value("model", ""), v.value("nickname", "")};
  // timing mode pinned per dongle: {"OHDG-...": 1}
  const json modes = j.is_object() ? j.value("timing_modes", json::object()) : json::object();
  if (modes.is_object())
    for (const auto& [serial, v] : modes.items())
      if (v.is_number_integer() && TimingModeOffered(v.get<int>())) keepModes_[serial] = v.get<int>();
  if (const char* page = std::getenv("OPENHOUSE_DONGLE_PAGE")) {   // testing, with the snapshot
    const std::string p = page;
    page_ = p == "slots" ? Page::Slots : p == "paired" ? Page::Paired : p == "radio" ? Page::Radio : p == "channels" ? Page::Channels
          : p == "timing" ? Page::Timing : p == "repeater" ? Page::Repeater : p == "firmware" ? Page::Firmware
          : p == "testing" ? Page::Testing : p == "about" ? Page::About : Page::Overview;
  }
  channelPolicy_ = lh::doorman_channels::LoadPolicyFromSettings();
}

Ui::~Ui() {
  if (updater_.joinable()) updater_.join();
}

void Ui::SaveSettings() {
  json devices = json::object();
  for (const auto& [id, k] : known_) devices[id] = {{"serial", k.serial}, {"model", k.model}, {"nickname", k.nickname}};
  std::error_code ec;
  fs::create_directories(SettingsPath().parent_path(), ec);
  json modes = json::object();
  for (const auto& [serial, m] : keepModes_) modes[serial] = m;
  std::ofstream(SettingsPath()) << json{{"devices", devices}, {"timing_modes", modes}}.dump(2) << "\n";
  knownDirty_ = false;
}

void Ui::SetUpImGui(float k) {
  ImGuiIO& io = ImGui::GetIO();
  io.IniFilename = nullptr;
  ImGui::GetStyle() = ImGuiStyle();
  ImGui::StyleColorsDark();
  ImGuiStyle& style = ImGui::GetStyle();
  style.WindowRounding = 0;
  style.FramePadding = ImVec2(8, 6);
  style.ItemSpacing = ImVec2(10, 8);
  style.WindowPadding = ImVec2(12, 12);
  style.ScaleAllSizes(k);
  style.FontScaleMain = k;
  lh::ui::ApplyTheme(k);
  style.Colors[ImGuiCol_ChildBg] = lh::ui::CardColor();   // bordered panels are cards over the snow
}

namespace {
constexpr const char* kReceiver = "receiver:";   // dongle_ for a NekoVR receiver as a whole: this + its hub
}

std::string Ui::SelectedReceiver() const {
  return dongle_.rfind(kReceiver, 0) == 0 ? dongle_.substr(std::strlen(kReceiver)) : std::string();
}

// A receiver's radios that are plugged in, by radio number.
std::vector<Ui::RadioView> Ui::ReceiverRadios(const std::string& hub) {
  std::vector<RadioView> out;
  if (hub.empty()) return out;
  for (const auto& d : manager_.Dongles()) {
    DongleState st = d->Snapshot();
    if (st.ReceiverRadio() && st.hub == hub) out.push_back({d, std::move(st), 0});
  }
  std::sort(out.begin(), out.end(), [](const RadioView& a, const RadioView& b) { return a.state.hubPort < b.state.hubPort; });
  for (auto& r : out) r.radio = r.state.hubPort;
  return out;
}

std::shared_ptr<Dongle> Ui::Current() {
  const auto& all = manager_.Dongles();
  if (const std::string hub = SelectedReceiver(); !hub.empty()) {   // the receiver: its first radio
    const auto radios = ReceiverRadios(hub);
    if (!radios.empty()) return radios.front().dongle;
  }
  for (const auto& d : all)
    if (d->Serial() == dongle_) return d;
  if (all.empty()) return nullptr;
  // Nothing (or something gone) picked: the first dongle, or a receiver's radio's whole receiver.
  const DongleState first = all.front()->Snapshot();
  dongle_ = first.ReceiverRadio() ? kReceiver + first.hub : all.front()->Serial();
  if (first.ReceiverRadio()) return ReceiverRadios(first.hub).front().dongle;
  return all.front();
}

void Ui::Toast(const std::string& text, bool error, double seconds) {
  toast_ = text;
  toastError_ = error;
  toastUntil_ = now_ + seconds;
}

void Ui::Post(const std::string& text, bool ok, double seconds) {
  std::lock_guard lock(resultsMutex_);
  results_.push_back({text, ok, seconds});
}

Dongle::Done Ui::Report(const std::string& what) {
  return [this, what](bool ok, const std::string& message) {
    std::lock_guard lock(resultsMutex_);
    results_.push_back({ok ? message : what + " failed: " + message, ok, 6});
  };
}

std::string Ui::DeviceLabel(const SlotState& s) const {
  if (!s.nickname.empty()) return s.nickname;
  if (!s.id.model.empty() && !s.id.serial.empty()) return s.id.model + "  " + s.id.serial;
  if (!s.id.serial.empty()) return s.id.serial;
  return s.used ? TR("Unknown device") : TR("Empty");
}

// What we learn about a slot's device is remembered by its pairing id, and given back to
// every dongle (a device keeps its id when paired elsewhere).
void Ui::Remember(const DongleState& d) {
  for (const auto& s : d.slots) {
    if (s.pairId.empty() || s.id.serial.empty()) continue;
    auto& k = known_[s.pairId];
    if (k.serial != s.id.serial || (!s.id.model.empty() && k.model != s.id.model)) {
      k.serial = s.id.serial;
      if (!s.id.model.empty()) k.model = s.id.model;
      knownDirty_ = true;
    }
  }
}

void Ui::Poll(double now) {
  now_ = now;
  manager_.Poll(Now());
  driver_.Poll(now);
  {
    std::lock_guard lock(resultsMutex_);
    for (const auto& r : results_) Toast(r.text, !r.ok, r.seconds);
    results_.clear();
  }
  // Names: the driver's (it knows which device is on which slot), then what we remember.
  std::map<std::string, std::string> driverModel;
  if (driver_.Connected())
    for (const auto& dev : driver_.Current().devices) driverModel[dev.serial] = dev.model;
  std::vector<DongleState> snapshots;
  for (const auto& d : manager_.Dongles()) {
    d->SetAutoIdentify(!driver_.Connected());
    const auto keep = keepModes_.find(d->Serial());
    d->SetKeepMode(keep != keepModes_.end() && TimingModeOffered(keep->second) ? keep->second : -1);   // other pins: ignored
    const DongleState st = d->Snapshot();
    snapshots.push_back(st);
    int& seen = notesSeen_[st.serial];
    if (st.timingNotes > seen) Toast(st.timingNote, st.timingNoteError);   // what it did by itself
    seen = st.timingNotes;   // back to 0 when it's plugged in again
    Remember(st);
    for (int i = 0; i < st.slotCount; ++i) {
      const auto& s = st.slots[i];
      if (s.pairId.empty()) continue;
      Identity id;
      if (driver_.Connected())
        for (const auto& r : driver_.Current().receivers)
          if (r.serial == st.serial + "/" + std::to_string(i) && !r.connected.empty()) {
            id = {r.connected, driverModel.count(r.connected) ? driverModel[r.connected] : "", "driver"};
          }
      const auto k = known_.find(s.pairId);
      if (id.serial.empty() && k != known_.end() && !k->second.serial.empty())
        id = {k->second.serial, k->second.model, "remembered"};
      if (!id.serial.empty() && id.serial != s.id.serial) d->SetKnown(s.pairId, id);
      if (!st.names) {   // older firmware: the name lives in our settings only
        if (k != known_.end() && k->second.nickname != s.nickname) d->SetNickname(i, k->second.nickname);
      } else if (s.nameRead && s.nickname.empty() && k != known_.end() && !k->second.nickname.empty() &&
                 movedNames_.insert(st.serial + "/" + s.pairId).second) {
        d->SetName(i, k->second.nickname, nullptr);   // a name from before the dongle kept them: moved onto it
      }
    }
  }
  PollRepeaters(snapshots, now);
  if (knownDirty_ && now - lastSave_ > 2.0) {  // a file write: not every frame
    SaveSettings();
    lastSave_ = now;
  }
}

// ---- layout ----

void Ui::Draw(float width, float height) {
  ImGui::SetNextWindowPos(ImVec2(0, 0));
  ImGui::SetNextWindowSize(ImVec2(width, height));
  ImGui::Begin(TR("Doorman Dongle"), nullptr, ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove |
                                                ImGuiWindowFlags_NoBringToFrontOnFocus | ImGuiWindowFlags_NoScrollbar);
  lh::ui::Snow(ImGui::GetWindowDrawList(), ImVec2(0, 0), ImVec2(width, height));
  const float statusHeight = ImGui::GetFrameHeightWithSpacing() + 4 * lh::ui::Scale();
  const float body = ImGui::GetContentRegionAvail().y - statusHeight;
  Sidebar(body);
  ImGui::SameLine();
  ImGui::PushStyleColor(ImGuiCol_ChildBg, ImVec4(0, 0, 0, 0));
  ImGui::BeginChild("page", ImVec2(0, body), ImGuiChildFlags_None);
  ImGui::PopStyleColor();
  if (!focus_.empty()) {   // started for this dongle: picked once it's listed
    for (const auto& d : manager_.Dongles()) {
      if (d->Serial() != focus_) continue;
      const DongleState st = d->Snapshot();
      dongle_ = st.ReceiverRadio() ? kReceiver + st.hub : focus_;
      focus_.clear();
      break;
    }
  }
  const auto dongle = Current();
  const std::string receiver = SelectedReceiver();
  if (page_ == Page::About) About();
  else if (!dongle) NoDongle();
  else if (!receiver.empty()) {
    const auto radios = ReceiverRadios(receiver);
    switch (page_) {
      case Page::Paired: ReceiverPaired(radios); break;
      case Page::Firmware: ReceiverFirmware(radios); break;
      default: page_ = Page::Overview; ReceiverOverview(radios); break;
    }
  } else {
    const DongleState d = dongle->Snapshot();
    if (!d.open && !d.error.empty()) {
      Title(d.serial.c_str());
      ImGui::TextColored(kBad, TR("Can't use this dongle: %s"), d.error.c_str());
    } else {
      switch (page_) {
        case Page::Overview: Overview(d); break;
        case Page::Slots: Slots(d); break;
        case Page::Paired: Paired(d); break;
        case Page::Radio: Radio(d); break;
        case Page::Channels: Channels(d); break;
        case Page::Timing: Timing(d); break;
        case Page::Repeater: Repeater(d); break;
        case Page::Firmware: Firmware(d); break;
        case Page::Testing: Testing(d); break;
        case Page::About: break;
      }
    }
  }
  static const bool scrollDown = std::getenv("OPENHOUSE_DONGLE_SCROLL_END") != nullptr;   // testing, with the snapshot
  if (scrollDown) ImGui::SetScrollY(ImGui::GetScrollMaxY());
  ImGui::EndChild();
  StatusBar();
  FailsafePopup();
  ImGui::End();
}

namespace {
// What a plugged-in dongle is: the sidebar's list and the Repeater page's strip tell them apart by it.
// Roles have fixed colours, apart from the health colours: dongles blue (with devices or not), repeaters warm.
enum class Role { Main, Repeater, Spare };
Role RoleOf(const DongleState& s) {
  if (s.haveRole && s.role == 1) return Role::Repeater;
  return s.paired > 0 || s.satMask ? Role::Main : Role::Spare;
}
ImVec4 RoleColor(const DongleState& s) {
  const Role r = RoleOf(s);
  return r == Role::Repeater ? kAccent : kInfo;
}
const char* RoleWord(Role r) { return r == Role::Main ? TR("MAIN") : r == Role::Repeater ? TR("REPEATER") : TR("SPARE"); }

// A main's repeater socket. The main only asks a repeater for what it missed, so on a clean link nothing
// is asked and nothing answered: that's Standby (fine), not a fault.
enum class Sock { Empty, Off, Live, Standby, Weak, Lost };
Sock SocketState(const DongleState::RelaySat& r, bool on, bool seen) {
  if (!on) return seen ? Sock::Off : Sock::Empty;
  if (r.msSinceSrep < 3000) return Sock::Live;
  if (r.asksPerSec < 0.5) return Sock::Standby;
  if (r.msSinceSrep <= 5000) return Sock::Weak;
  return Sock::Lost;
}
// A socket with what a repeater that joined on its own says of itself: weak signal (either way at -80 dBm or
// worse, or it says so), live while the main relays and it answers, else standby. A gone one isn't in the mask
// any more: the socket empties.
Sock SockFor(const DongleState& d, int k, uint8_t mask, uint8_t known) {
  const Sock st = SocketState(d.relaySats[k], mask & (1u << k), known & (1u << k));
  if (!(d.autoMask >> k & 1) || st == Sock::Lost || st == Sock::Off || st == Sock::Empty) return st;
  const auto& x = d.autoReps[k];
  const int w = std::min(x.hearsMainRssi ? x.hearsMainRssi : 0, x.heardRssi ? x.heardRssi : 0);
  const auto& r = d.relaySats[k];
  const bool fewAnswers = d.relaying && r.asksPerSec >= 5 && r.srepsPerSec < 0.75 * r.asksPerSec;   // (at -70 dBm: 55-65 %)
  if (x.state == 3 || (w && w <= -75) || d.uselessFor || fewAnswers) return Sock::Weak;   // (useless: it hears too little of the devices)
  if (d.relaying && d.relaySats[k].msSinceSrep < 3000) return Sock::Live;
  return Sock::Standby;
}
ImVec4 SockColor(Sock s) {
  switch (s) {
    case Sock::Live:
    case Sock::Standby: return kAccent;
    case Sock::Weak:
    case Sock::Lost: return kBad;
    default: return kOff;
  }
}
const char* SockWord(Sock s) {
  switch (s) {
    case Sock::Live: return TR("RELAYING");
    case Sock::Standby: return TR("STANDBY");
    case Sock::Weak: return TR("WEAK SIGNAL");
    case Sock::Lost: return TR("NO ANSWER");
    case Sock::Off: return TR("OFF");
    default: return TR("Empty");
  }
}
std::string RName(int id) { return "R" + std::to_string(id + 1); }   // ids 0 and 1 are shown as R1 and R2
}  // namespace

void Ui::Sidebar(float height) {
  ImGui::PushFont(nullptr, lh::ui::kTitleSize);
  const float name = ImGui::CalcTextSize(NOTR("openhouse")).x;
  ImGui::PopFont();
  const float logoSide = ImGui::GetFontSize() * 2.6f;
  const float w = std::max(ImGui::GetFontSize() * 11, logoSide + name + ImGui::GetStyle().ItemSpacing.x + ImGui::GetStyle().WindowPadding.x * 2 + 4);
  ImGui::BeginChild("sidebar", ImVec2(w, height), ImGuiChildFlags_Borders, ImGuiWindowFlags_NoScrollbar);
  if (logo_) {
    ImGui::Image(static_cast<ImTextureID>(logo_), ImVec2(logoSide, logoSide));
    ImGui::SameLine();
  }
  ImGui::BeginGroup();
  ImGui::PushFont(nullptr, lh::ui::kTitleSize);
  ImGui::TextUnformatted(NOTR("openhouse"));
  ImGui::PopFont();
  ImGui::TextDisabled(TR("Dongle manager"));
  ImGui::EndGroup();
  ImGui::Spacing();
  // which dongle (more than one can be plugged in)
  const auto& all = manager_.Dongles();
  const auto cur = Current();
  const DongleState s = cur ? cur->Snapshot() : DongleState{};
  const std::string receiver = SelectedReceiver();
  if (cur) ImGui::TextWrapped("%s", BoardName(s.board, s.softdeviceVariant).c_str());
  if (cur && receiver.empty() && s.ReceiverRadio()) ImGui::TextDisabled("%s", lh::i18n::Fmt(TR("Radio %d"), s.hubPort).c_str());
  if (all.size() > 1) {
    // The closed selector shows the serial so two dongles of the same model can be told apart; a receiver's radio
    // its number, a receiver as a whole how many radios it has.
    const float r = ImGui::GetFontSize() * 0.26f;
    const std::string preview = "  " + (!receiver.empty() ? lh::i18n::Fmt(TRN("%d radio", "%d radios", int(ReceiverRadios(receiver).size())),
                                                                          int(ReceiverRadios(receiver).size()))
                                        : cur && s.ReceiverRadio() ? lh::i18n::Fmt(TR("Radio %d"), s.hubPort) + "  " + ShortSerial(dongle_)
                                                                   : ShortSerial(dongle_));
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImVec2 at = ImGui::GetCursorScreenPos();
    ImGui::SetNextItemWidth(-1);
    const bool open = ImGui::BeginCombo("##dongle", preview.c_str());
    dl->AddCircleFilled(ImVec2(at.x + ImGui::GetStyle().FramePadding.x + r, at.y + ImGui::GetFrameHeight() / 2), r, U32(cur ? RoleColor(s) : kOff));
    if (open) {
      std::set<std::string> listed;   // receivers already listed with their radios
      for (const auto& d : all) {
        const auto entry = d->Snapshot();
        if (entry.ReceiverRadio()) {
          if (!listed.insert(entry.hub).second) continue;
          // the receiver, then each of its radios under it
          const auto radios = ReceiverRadios(entry.hub);
          const std::string key = kReceiver + entry.hub;
          const std::string label = "  " + BoardName(entry.board, entry.softdeviceVariant) + "  (" +
                                    lh::i18n::Fmt(TRN("%d radio", "%d radios", int(radios.size())), int(radios.size())) + ")";
          if (ImGui::Selectable((label + "##" + key).c_str(), dongle_ == key)) dongle_ = key;
          for (const auto& rv : radios) {
            const ImVec2 p = ImGui::GetCursorScreenPos();
            const std::string item = "      " + lh::i18n::Fmt(TR("Radio %d"), rv.radio) + "  " + ShortSerial(rv.state.serial);
            if (ImGui::Selectable((item + "##" + rv.state.serial).c_str(), rv.state.serial == dongle_)) dongle_ = rv.state.serial;
            ImGui::GetWindowDrawList()->AddCircleFilled(ImVec2(p.x + r * 4, p.y + ImGui::GetTextLineHeight() / 2), r, U32(RoleColor(rv.state)));
          }
          continue;
        }
        const std::string label = "  " + ShortSerial(entry.serial) + "  " + BoardName(entry.board, entry.softdeviceVariant);
        const ImVec2 p = ImGui::GetCursorScreenPos();
        if (ImGui::Selectable((label + "##" + entry.serial).c_str(), entry.serial == dongle_)) dongle_ = entry.serial;
        ImGui::GetWindowDrawList()->AddCircleFilled(ImVec2(p.x + r, p.y + ImGui::GetTextLineHeight() / 2), r, U32(RoleColor(entry)));
      }
      ImGui::EndCombo();
    }
  } else if (all.size() == 1) {
    ImGui::TextDisabled("%s", all.front()->Serial().c_str());
  }
  ImGui::Separator();
  ImGui::Spacing();
  using lh::ui::Icon;
  struct Item { Page page; const char* label; Icon icon; };
  const Item items[] = {{Page::Overview, TR("Overview"), Icon::Overview}, {Page::Slots, TR("Slots"), Icon::Slots},
                               {Page::Paired, TR("Paired devices"), Icon::Tracker},
                               {Page::Radio, TR("Radio"), Icon::Wireless},       {Page::Channels, TR("Channels"), Icon::Channels},
                               {Page::Timing, TR("Timing"), Icon::Timing},       {Page::Repeater, TR("Repeater"), Icon::Repeater},
                               {Page::Firmware, TR("Firmware"), Icon::Chip},     {Page::Testing, TR("Testing"), Icon::Wrench},
                               {Page::About, TR("About"), Icon::About}};
  const float rowHeight = ImGui::GetFrameHeight() * 1.3f;
  // Timing, Repeater: only for firmware that has them (asked from the dongle, DongleState)
  const bool extras = s.extras;
  ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(ImGui::GetStyle().ItemSpacing.x, 4 * lh::ui::Scale()));
  // the Repeater item's dot: red when a repeater of this main doesn't answer, blue while a set-up is pending
  ImVec4 repeaterDot{0, 0, 0, 0};
  if (cur) {
    if (s.haveRole && s.role == 0)
      for (int k = 0; k < kMaxRepeaters; ++k)
        if (SocketState(s.relaySats[k], s.satMask & (1u << k), true) == Sock::Lost) repeaterDot = kBad;
    std::lock_guard lock(resultsMutex_);
    if (repeaterDot.w == 0 && !repeaterMade_.empty()) repeaterDot = kInfo;
  }
  for (const auto& item : items) {
    if (!receiver.empty() && item.page != Page::Overview && item.page != Page::Paired && item.page != Page::Firmware && item.page != Page::About)
      continue;   // the rest is each radio's own (picked above)
    if ((item.page == Page::Timing || item.page == Page::Repeater) && !extras && page_ != item.page) continue;
    if (item.page == Page::Paired && !(cur && s.pairList) && page_ != item.page) continue;   // firmware 0x003B+
    if (item.page == Page::Testing && !(cur && s.haveDcdc) && page_ != item.page) continue;   // firmware 0x0058+
    if (lh::ui::NavItem(item.label, item.icon, page_ == item.page, rowHeight)) page_ = item.page;
    if (item.page == Page::Repeater && repeaterDot.w > 0) {
      const ImVec2 a = ImGui::GetItemRectMin(), b = ImGui::GetItemRectMax();
      ImGui::GetWindowDrawList()->AddCircleFilled(ImVec2(b.x - ImGui::GetFontSize() * 0.9f, (a.y + b.y) / 2), ImGui::GetFontSize() * 0.3f,
                                                  U32(repeaterDot));
    }
  }
  ImGui::PopStyleVar();
  // the dongle and the driver, at the bottom
  const float line = ImGui::GetTextLineHeightWithSpacing();
  ImGui::SetCursorPosY(std::max(ImGui::GetCursorPosY(), ImGui::GetWindowHeight() - line * 3.4f));
  ImGui::Separator();
  Dot(s.open ? kGood : kBad);
  ImGui::TextUnformatted(s.open ? TR("Dongle connected") : TR("No dongle"));
  Dot(driver_.Connected() ? kGood : kOff);
  ImGui::TextUnformatted(driver_.Connected() ? TR("Driver running") : TR("Driver not running"));
  ImGui::EndChild();
}

void Ui::StatusBar() {
  ImGui::Separator();
  ImGui::AlignTextToFramePadding();
  if (!toast_.empty() && now_ < toastUntil_) ImGui::TextColored(toastError_ ? kBad : kGood, "%s", toast_.c_str());
  else ImGui::TextDisabled(TR("openhouse %s"), lh::kVersion);

  static const fs::path installer = []() -> fs::path {
#ifdef _WIN32
    constexpr const char* kInstaller = "openhouse-installer.exe";
#else
    constexpr const char* kInstaller = "openhouse-installer";
#endif
    const fs::path here = []() -> fs::path {
#ifdef _WIN32
      wchar_t buf[MAX_PATH * 2]{};
      const DWORD n = GetModuleFileNameW(nullptr, buf, DWORD(std::size(buf)));
      return n ? fs::path(buf).parent_path() : fs::path{};
#else
      std::error_code ec;
      const fs::path exe = fs::read_symlink("/proc/self/exe", ec);
      return ec ? fs::path{} : exe.parent_path();
#endif
    }();
    std::error_code ec;
    for (const fs::path& p : {here / "package" / kInstaller, here / kInstaller, here.parent_path() / kInstaller})
      if (fs::exists(p, ec)) return p;
    return {};
  }();

  {
    const float gap = ImGui::GetStyle().ItemSpacing.x;
    const char* instLabel = TR("Open openhouse installer");
    const float instW = installer.empty() ? 0 : (ImGui::CalcTextSize(instLabel).x + ImGui::GetStyle().FramePadding.x * 2 + gap);
    const float w = instW + lh::ui::LanguageComboWidth() + (drawScale_ ? gap + lh::ui::ScaleComboWidth() : 0);
    ImGui::SameLine(std::max(ImGui::GetCursorPosX(), ImGui::GetWindowWidth() - ImGui::GetStyle().WindowPadding.x - w));
    if (!installer.empty()) {
      ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.18f, 0.36f, 0.62f, 1));
      ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.24f, 0.44f, 0.74f, 1));
      const bool open = ImGui::Button(instLabel);
      ImGui::PopStyleColor(2);
      if (open) {
#ifdef _WIN32
        const fs::path exe = installer;
        std::thread([exe] {
          std::wstring cmd = L"\"" + exe.wstring() + L"\"";
          const std::wstring dir = exe.parent_path().wstring();
          STARTUPINFOW si{sizeof si};
          PROCESS_INFORMATION pi{};
          if (CreateProcessW(exe.c_str(), cmd.data(), nullptr, nullptr, FALSE, CREATE_NEW_PROCESS_GROUP, nullptr,
                             dir.empty() ? nullptr : dir.c_str(), &si, &pi)) {
            CloseHandle(pi.hThread);
            CloseHandle(pi.hProcess);
          }
        }).detach();
#else
        std::string path = installer.string();
        char* argv[] = {path.data(), nullptr};
        posix_spawn_file_actions_t files;
        posix_spawn_file_actions_init(&files);
        for (int fd : {0, 1, 2}) posix_spawn_file_actions_addopen(&files, fd, "/dev/null", fd ? O_WRONLY : O_RDONLY, 0);
        posix_spawnattr_t attr;
        posix_spawnattr_init(&attr);
        posix_spawnattr_setflags(&attr, POSIX_SPAWN_SETSID);
        pid_t pid = 0;
        if (posix_spawn(&pid, path.c_str(), &files, &attr, argv, environ) == 0)
          std::thread([pid] { int status = 0; waitpid(pid, &status, 0); }).detach();
        posix_spawnattr_destroy(&attr);
        posix_spawn_file_actions_destroy(&files);
#endif
      }
      ImGui::SameLine(0, gap);
    }
    lh::ui::LanguageCombo();
    if (drawScale_) {
      ImGui::SameLine(0, gap);
      drawScale_();
    }
  }
}

void Ui::NoDongle() {
  Title(TR("No Doorman Dongle"));
  ImGui::TextWrapped(TR("Plug in a Doorman Dongle"));
#ifndef _WIN32
  ImGui::Spacing();
  ImGui::TextDisabled(TR("Needs the openhouse udev rule (see the README)"));
#endif
}

// The pairing banner: a countdown while the dongle is pairing, else the button.
void Ui::PairBar(const std::shared_ptr<Dongle>& dongle, const DongleState& d, int radio) {
  if (!d.pairing && pairSpareFor_ == d.serial) pairSpareFor_.clear();
  if (d.pairing) {
    const double left = d.pairUntil > 0 ? std::max(0.0, d.pairUntil - Now()) : -1;
    char text[160];
    std::snprintf(text, sizeof text, "%s%s%s", radio ? (lh::i18n::Fmt(TR("Radio %d"), radio) + ": ").c_str() : "",
                  pairSpareFor_ == d.serial ? TR("Pairing as a spare")
                  : d.pairTarget >= 0 ? lh::i18n::Fmt(TR("Pairing into slot %d"), d.pairTarget).c_str() : TR("Pairing into the first free slot"),
                  left >= 0 ? ("  -  " + lh::i18n::Fmt(TR("%d s left"), int(left))).c_str() : "");
    ImGui::PushStyleColor(ImGuiCol_ChildBg, ImVec4(0.12f, 0.18f, 0.28f, 1));
    // One row: the title and the button, centred on each other; the height fits it at any scale.
    ImGui::PushFont(nullptr, lh::ui::kTitleSize);
    const float titleH = ImGui::GetTextLineHeight();
    ImGui::PopFont();
    const float rowH = std::max(titleH, ImGui::GetFrameHeight());
    const float padY = ImGui::GetStyle().WindowPadding.y;
    ImGui::BeginChild("pairing", ImVec2(0, rowH + 2 * padY), ImGuiChildFlags_Borders,
                      ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
    const float y0 = ImGui::GetCursorPosY();
    ImGui::SetCursorPosY(y0 + (rowH - titleH) * 0.5f);
    ImGui::PushFont(nullptr, lh::ui::kTitleSize);   // first: the dot centres on the title's line
    Dot(kInfo, 6);
    ImGui::TextColored(kInfo, "%s", text);
    ImGui::PopFont();
    const float bw = ImGui::GetFontSize() * 9;
    ImGui::SameLine(ImGui::GetContentRegionMax().x - bw);
    ImGui::SetCursorPosY(y0 + (rowH - ImGui::GetFrameHeight()) * 0.5f);
    if (ImGui::Button(TR("Stop pairing"), ImVec2(bw, 0))) dongle->StopPairing(Report(TR("Stop pairing")));
    ImGui::EndChild();
    ImGui::PopStyleColor();
    return;
  }
  if (d.firmware >= 0x003B) {
    // The pairing list (0x003B+): pairing is always there (read or not yet). A free slot, or one whose device is off, takes the
    // device; with every slot's device on, it's asked how.
    bool room = false;
    for (int i = 0; i < d.slotCount; ++i) room |= !d.slots[i].used || !d.slots[i].active;
    const bool full = d.pairList && d.pairMax > 0 && int(d.pairedList.size()) >= d.pairMax;
    ImGui::BeginDisabled(full);
    if (TintButton(full ? TR("Pairing list full") : TR("Pair a device"), kInfo, ImGui::GetFontSize() * 12)) {
      if (room) dongle->Pair(60, -1, Report(TR("Pairing")));
      else ImGui::OpenPopup(TR("How do you want to pair your device?"));
    }
    ImGui::EndDisabled();
    ImGui::SetNextWindowPos(ImGui::GetMainViewport()->GetCenter(), ImGuiCond_Appearing, ImVec2(0.5f, 0.5f));
    if (ImGui::BeginPopupModal(TR("How do you want to pair your device?"), nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
      const float w = ImGui::GetFontSize() * 11;
      if (ImGui::Button(TR("Replace a slot"), ImVec2(w, 0))) {
        // the device connected last gives its slot up, once a new device is there to take it: the dongle turns it
        // off then (it stays paired as a spare)
        dongle->Pair(60, -1, Report(TR("Pairing")), true);
        ImGui::CloseCurrentPopup();
      }
      ImGui::SameLine();
      if (ImGui::Button(TR("Pair as a spare"), ImVec2(w, 0))) {
        pairSpareFor_ = d.serial;
        dongle->Pair(60, -1, Report(TR("Pairing")));   // no slot free: the dongle pairs it as a spare and it turns off
        ImGui::CloseCurrentPopup();
      }
      if (ImGui::Button(TR("Cancel"), ImVec2(w * 2 + ImGui::GetStyle().ItemSpacing.x, 0))) ImGui::CloseCurrentPopup();
      ImGui::EndPopup();
    }
    return;
  }
  int firstFree = -1;
  for (int i = 0; i < d.slotCount && firstFree < 0; ++i)
    if (!d.slots[i].used) firstFree = i;
  if (firstFree >= 0) {
    if (TintButton(TR("Pair a device"), kInfo, ImGui::GetFontSize() * 12)) dongle->Pair(60, -1, Report(TR("Pairing")));
  } else {
    ImGui::BeginDisabled();
    BigButton(TR("All slots paired"), ImGui::GetFontSize() * 12);
    ImGui::EndDisabled();
  }
}

// ---- pages ----

void Ui::Overview(const DongleState& d) {
  Title(TR("Overview"), lh::ui::Icon::Overview);
  PairBar(Current(), d);
  ImGui::Spacing();
  const float gap = ImGui::GetStyle().ItemSpacing.x;
  const float tw = (ImGui::GetContentRegionAvail().x - gap * 3) / 4;
  double loss = 0, corrupted = 0, unanswered = 0;
  int n = 0, worstRssi = 0;
  for (const auto& s : d.slots)
    if (s.active) {
      if (s.lossPercent >= 0) { loss += s.lossPercent; n++; }
      if (s.rssiDongle && (!worstRssi || s.rssiDongle < worstRssi)) worstRssi = s.rssiDongle;
      corrupted += s.crcPerSec; unanswered += s.timeoutsPerSec;
    }
  char v[256];
  std::snprintf(v, sizeof v, "%d / %d", d.joined, d.slotCount);
  Tile("t1", v, TR("Devices connected"), d.joined ? kGood : kOff, tw);
  ImGui::SameLine();
  std::snprintf(v, sizeof v, "%d", d.paired);
  Tile("t2", v, TR("Slots paired"), kInfo, tw);
  ImGui::SameLine();
  std::snprintf(v, sizeof v, TR("%.1f kB/s"), d.kBytesPerSec);
  Tile("t3", v, TR("data from devices"), kAccent, tw);
  ImGui::SameLine();
  if (n) std::snprintf(v, sizeof v, "%.1f %%", loss / n); else std::snprintf(v, sizeof v, "-");
  Tile("t4", v, TR("radio loss (resent)"), n ? LossColor(loss / n) : kOff, tw);
  if (d.joined && !d.pairing) {
    ImGui::Spacing();
    const char* off = TR("Turn off all devices");
    if (TintButton(off, kWarn, FitWidth(ImGui::GetFontSize() * 12, {off}))) Current()->PowerOffAll(Report(off));
  }
  // The link full rather than the radio bad: a lot of data, loss everywhere, and answers missing rather
  // than corrupted. The channels can't fix that; fewer devices on this dongle can.
  if (d.haveTiming) {
    ImGui::Spacing();
    auto line = lh::i18n::Fmt(TR("Answers %d B"), d.answerBytes);
    if (d.largeAnswers && d.normalAnswerBytes) line += lh::i18n::Fmt(TR(" (large, normally %d)"), d.normalAnswerBytes);
    line += lh::i18n::Fmt(TR("  |  cycle %.1f ms"), d.cycleUs / 1000.0);
    if (d.saturationPercent >= 0) line += lh::i18n::Fmt(TR("  |  saturation %d %%"), d.saturationPercent);
    ImGui::PushTextWrapPos(0);
    ImGui::TextDisabled("%s", line.c_str());
    ImGui::PopTextWrapPos();
  }
  // Saturated even with large answers (or a dongle that can't tell), loss everywhere, answers missing rather
  // than corrupted: the link is full. The channels can't fix that; fewer devices on this dongle can.
  const bool full = d.saturationPercent >= 0 ? d.largeAnswers && d.saturationPercent >= 50
                                             : d.kBytesPerSec >= 110;
  if (n && full && loss / n >= 20 && corrupted < 0.1 * unanswered) {
    ImGui::Spacing();
    ImGui::TextColored(kWarn, TR("Link full: move some devices to a second dongle"));
  }

  ImGui::Spacing();
  ImGui::SeparatorText(TR("Slots"));
  if (ImGui::BeginTable("slots", d.haveAntenna ? 8 : 7, ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerH | ImGuiTableFlags_SizingStretchProp)) {
    ImGui::TableSetupColumn(TR("Slot"), ImGuiTableColumnFlags_WidthFixed, ImGui::GetFontSize() * 4);
    ImGui::TableSetupColumn(TR("Device"));
    ImGui::TableSetupColumn(TR("Status"), ImGuiTableColumnFlags_WidthFixed, ImGui::GetFontSize() * 7);
    ImGui::TableSetupColumn(TR("Signal"), ImGuiTableColumnFlags_WidthFixed, ImGui::GetFontSize() * 8);
    if (d.haveAntenna) {
      const char* antenna = TR("Antenna");
      ImGui::TableSetupColumn(antenna, ImGuiTableColumnFlags_WidthFixed, std::max(ImGui::GetFontSize() * 5, ImGui::CalcTextSize(antenna).x));
    }
    ImGui::TableSetupColumn(TR("Loss"), ImGuiTableColumnFlags_WidthFixed, ImGui::GetFontSize() * 5);
    ImGui::TableSetupColumn(TR("Data"), ImGuiTableColumnFlags_WidthFixed, ImGui::GetFontSize() * 6);
    ImGui::TableSetupColumn(TR("Key"), ImGuiTableColumnFlags_WidthFixed, ImGui::GetFontSize() * 7);
    ImGui::TableHeadersRow();
    for (int i = 0; i < d.slotCount; ++i) {
      const auto& s = d.slots[i];
      ImGui::TableNextRow(ImGuiTableRowFlags_None, ImGui::GetFrameHeight());
      ImGui::TableNextColumn();
      ImGui::AlignTextToFramePadding();
      ImGui::Text("%d", i);
      ImGui::TableNextColumn();
      ImGui::AlignTextToFramePadding();
      if (s.used) ImGui::TextUnformatted(DeviceLabel(s).c_str()); else ImGui::TextDisabled(TR("Empty"));
      ImGui::TableNextColumn();
      ImGui::AlignTextToFramePadding();
      if (!s.used) ImGui::TextDisabled("-");
      else { Dot(s.active ? kGood : kOff, 5, true); ImGui::TextColored(s.active ? kGood : kOff, s.active ? TR("Connected") : TR("Off")); }
      ImGui::TableNextColumn();
      ImGui::AlignTextToFramePadding();
      if (s.active) { SignalBars(s.rssiDongle); ImGui::SameLine(); ImGui::TextColored(RssiColor(s.rssiDongle), TR("%d dBm"), s.rssiDongle); }
      else ImGui::TextDisabled("-");
      if (d.haveAntenna) {
        ImGui::TableNextColumn();
        ImGui::AlignTextToFramePadding();
        AntennaCell(d, s);
      }
      ImGui::TableNextColumn();
      ImGui::AlignTextToFramePadding();
      if (s.active && s.lossPercent >= 0) ImGui::TextColored(LossColor(s.lossPercent), "%.1f %%", s.lossPercent); else ImGui::TextDisabled("-");
      ImGui::TableNextColumn();
      ImGui::AlignTextToFramePadding();
      if (s.active) ImGui::Text(TR("%.1f kB/s"), s.kBytesPerSec); else ImGui::TextDisabled("-");
      ImGui::TableNextColumn();
      ImGui::AlignTextToFramePadding();
      KeyCell(s);
    }
    ImGui::EndTable();
  }
  ImGui::Spacing();
  int on = 0;
  for (int k = 0; k < kHops; ++k) on += (d.channelMask >> k) & 1;
  ImGui::TextDisabled(TR("Radio on %d of %d channels, now at %d MHz  |  firmware %d  |  up %s"), on, kHops, 2400 + d.currentChannel,
                      d.firmware, Uptime(d.uptimeMs).c_str());
  if (d.haveAntenna) {   // "Antennas: automatic  |  4 devices on B, 1 on A"
    int onA = 0, onB = 0;
    for (int i = 0; i < d.slotCount; ++i) {
      const int a = AntennaInUse(d, d.slots[size_t(i)]);
      onA += a == 0;
      onB += a == 1;
    }
    std::string line = d.antMode == 1 ? TR("Antennas: A only") : d.antMode == 2 ? TR("Antennas: B only") : TR("Antennas: automatic");
    if (onA + onB) line += lh::i18n::Fmt(TR("  |  devices on A %d, on B %d"), onA, onB);
    ImGui::TextDisabled("%s", line.c_str());
  }
  if (d.extras && d.haveTiming) {   // "Timing mode 3  Adaptive  [DEFAULT]"
    if (TimingModeOffered(d.modeNow)) ImGui::TextDisabled(TR("Timing mode %d"), d.modeNow);
    else ImGui::TextDisabled(TR("Timing"));
    ImGui::SameLine();
    ImGui::TextUnformatted(ModeWord(d.modeNow));
    if (const char* tag = ModeTag(d.modeNow)) {
      ImGui::SameLine();
      const ImVec2 at = ImGui::GetCursorScreenPos();
      const ImVec2 bs = Badge(ImGui::GetWindowDrawList(), ImVec2(at.x, at.y - ImGui::GetFontSize() * 0.1f), tag, kGood);
      ImGui::Dummy(ImVec2(bs.x, ImGui::GetTextLineHeight()));
    }
  }
}

void Ui::SlotCard(const std::shared_ptr<Dongle>& dongle, const DongleState& d, int i, float width, int radio) {
  const auto& s = d.slots[i];
  const bool compatOff = d.compat && d.slotsLive > 0 && i >= d.slotsLive;   // compatibility mode: the slot is off
  const ImVec4 edge = compatOff || !s.used ? kOff : s.active ? kGood : kWarn;
  ImGui::PushID(i);
  ImGui::PushStyleColor(ImGuiCol_Border, ImVec4(edge.x, edge.y, edge.z, s.used ? 0.7f : 0.25f));
  // header (title font) + separator + four lines + the buttons
  ImGui::PushFont(nullptr, lh::ui::kTitleSize);
  const float titleH = ImGui::GetTextLineHeight();
  ImGui::PopFont();
  const ImGuiStyle& st = ImGui::GetStyle();
  const std::string radioId = s.used && (s.nickname.empty() || s.id.serial.empty())
                              ? lh::i18n::Fmt(TR("radio id %s%s"), s.pairId.c_str(), "") : std::string();
  const float lineHeight = ImGui::GetTextLineHeight();
  const float wrapWidth = std::max(1.f, width - st.WindowPadding.x * 2 - st.ChildBorderSize * 2);
  const float radioHeight = ImGui::CalcTextSize(radioId.c_str(), nullptr, false, wrapWidth).y;
  const float extraHeight = std::max(0.f, radioHeight - lineHeight);
  const int lines = d.haveAntenna ? 7 : 6;   // a dongle with an antenna switch: a line for the antenna
  const float cardH = st.WindowPadding.y * 2 + titleH + st.ItemSpacing.y * float(lines + 3) + ImGui::GetTextLineHeight() * float(lines) +
                      extraHeight + ImGui::GetFrameHeight() * 1.25f + 2;
  ImGui::BeginChild("card", ImVec2(width, cardH), ImGuiChildFlags_Borders, ImGuiWindowFlags_NoScrollbar);
  ImGui::PopStyleColor();
  // header: slot number and state
  ImGui::PushFont(nullptr, lh::ui::kTitleSize);
  ImGui::Text(TR("Slot %d"), i);
  ImGui::PopFont();
  if (radio) {   // on a receiver: which radio it's on
    ImGui::SameLine();
    ImGui::TextDisabled("%s", lh::i18n::Fmt(TR("Radio %d"), radio).c_str());
  }
  ImGui::SameLine();
  const char* stateWord = compatOff ? TR("Disabled") : !s.used ? TR("Empty") : s.active ? TR("Connected") : TR("Off");
  ImGui::SetCursorPosX(std::max(ImGui::GetCursorPosX(), ImGui::GetContentRegionMax().x - std::max(ImGui::GetFontSize() * 7,
                                                                                               ImGui::CalcTextSize(stateWord).x + ImGui::GetFontSize() * 1.5f)));
  Dot(edge);
  ImGui::TextColored(edge, "%s", stateWord);
  ImGui::Separator();
  if (compatOff) {
    ImGui::TextDisabled("%s", TR("Off in Compatibility Mode"));
    if (s.used) ImGui::TextDisabled("%s", TR("Its device stays paired"));
    ImGui::EndChild();
    ImGui::PopID();
    return;
  }
  if (!s.used) {
    ImGui::TextDisabled(TR("Nothing paired"));
    ImGui::Spacing();
    ImGui::BeginDisabled(d.pairing);
    if (TintButton(TR("Pair to this slot"), kInfo, -1)) dongle->Pair(60, i, Report(TR("Pairing")));
    ImGui::EndDisabled();
    ImGui::EndChild();
    ImGui::PopID();
    return;
  }
  ImGui::TextUnformatted(DeviceLabel(s).c_str());
  if (!s.nickname.empty() && !s.id.serial.empty()) ImGui::TextDisabled("%s %s", s.id.model.c_str(), s.id.serial.c_str());
  else {
    ImGui::PushTextWrapPos(0);
    ImGui::TextDisabled("%s", radioId.c_str());
    ImGui::PopTextWrapPos();
    if (!s.id.source.empty()) {
      const char* source = s.id.source == NOTR("remembered") ? TR("remembered")
                         : s.id.source == NOTR("driver") ? TR("from driver")
                         : s.id.source == NOTR("firmware") ? TR("from firmware")
                         : s.id.source == NOTR("config") ? TR("from config") : s.id.source.c_str();
      ImGui::TextDisabled("(%s)", source);
    }
  }
  if (s.active) {
    SignalBars(s.rssiDongle);
    ImGui::SameLine();
    ImGui::TextColored(RssiColor(s.rssiDongle), TR("%d dBm %s"), s.rssiDongle, SignalWord(s.rssiDongle));
    ImGui::SameLine();
    ImGui::TextDisabled("|");
    ImGui::SameLine();
    ImGui::TextColored(LossColor(s.lossPercent), TR("%.1f %% loss"), std::max(0.0, s.lossPercent));
    ImGui::Text(TR("%.1f kB/s   IMU %.0f Hz   light %.0f/s"), s.kBytesPerSec, s.imuHz, s.lightPerSec);
    if (d.haveAntenna) {   // "Antenna B   A -56 dBm   B -49 dBm"
      const int a = AntennaInUse(d, s);
      ImGui::BeginGroup();
      if (a < 0) ImGui::TextDisabled(TR("Antenna not known yet"));
      else {
        ImGui::TextColored(AntennaColor(a), "%s", AntennaName(a));
        if (d.antMode) { ImGui::SameLine(0, 4); ImGui::TextDisabled(TR("only")); }
        for (int k = 0; k < 2; ++k)
          if (s.ant[size_t(k)].rssi) {
            ImGui::SameLine();
            ImGui::TextDisabled("  %s %d dBm", k == 0 ? NOTR("A") : NOTR("B"), s.ant[size_t(k)].rssi);
          }
      }
      ImGui::EndGroup();
      AntennaTooltip(d, s);
    }
    KeyLine(s.key);
  } else {
    ImGui::TextDisabled(TR("Turned off or out of range"));
    ImGui::TextDisabled(" ");
    ImGui::TextDisabled(" ");
  }
  // actions
  ImGui::SetCursorPosY(ImGui::GetWindowHeight() - ImGui::GetFrameHeight() * 1.25f - ImGui::GetStyle().WindowPadding.y);
  const float bw = (ImGui::GetContentRegionAvail().x - ImGui::GetStyle().ItemSpacing.x * 2) / 3;
  ImGui::BeginDisabled(d.pairing);
  if (BigButton(TR("Replace"), bw)) { pendingSlot_ = i; ImGui::OpenPopup(TR("Replace?")); }
  ImGui::EndDisabled();
  ImGui::SameLine();
  if (TintButton(TR("Unpair"), kBad, bw)) { pendingSlot_ = i; ImGui::OpenPopup(TR("Unpair?")); }
  
  ImGui::SameLine();
  if (BigButton(TR("More..."), bw)) {
    pendingSlot_ = i;
    std::snprintf(rename_, sizeof rename_, "%s", s.nickname.c_str());
    ImGui::OpenPopup(NOTR("slot menu"));
  }
  if (ImGui::BeginPopup("slot menu")) {
    ImGui::BeginDisabled(!s.active);
    if (ImGui::MenuItem(TR("Turn off"))) dongle->PowerOff(i, Report(TR("Turn off")));
    if (ImGui::MenuItem(TR("Identify (read its name)"))) dongle->Identify(i, Report(TR("Identify")));
    ImGui::EndDisabled();
    ImGui::Separator();
    ImGui::TextDisabled(TR("Name"));
    ImGui::SetNextItemWidth(ImGui::GetFontSize() * 14);
    if (ImGui::InputText("##name", rename_, sizeof rename_, ImGuiInputTextFlags_EnterReturnsTrue)) {
      known_[s.pairId].nickname = rename_;
      knownDirty_ = true;
      if (dongle->Snapshot().names) dongle->SetName(i, rename_, Report(TR("Rename")));
      else dongle->SetNickname(i, rename_);
      ImGui::CloseCurrentPopup();
    }
    ImGui::TextDisabled(TR("Enter to save"));
    ImGui::EndPopup();
  }
  const auto replaceText = d.pairList
      ? lh::i18n::Fmt(TR("Pair a new device into slot %d? %s stays paired as a spare."), i, DeviceLabel(s).c_str())
      : lh::i18n::Fmt(TR("Pair a new device into slot %d? %s will be forgotten."), i, DeviceLabel(s).c_str());
  if (Confirm(TR("Replace?"), replaceText.c_str()) && pendingSlot_ == i) dongle->Pair(60, i, Report(TR("Pairing")));
  const auto unpairText = lh::i18n::Fmt(TR("Unpair %s from slot %d? It can't connect until it's paired again."), DeviceLabel(s).c_str(), i);
  if (Confirm(TR("Unpair?"), unpairText.c_str()) && pendingSlot_ == i) dongle->Forget(i, Report(TR("Unpair")));
  ImGui::EndChild();
  ImGui::PopID();
}

void Ui::Slots(const DongleState& d) {
  Title(TR("Slots"), lh::ui::Icon::Slots);
  PairBar(Current(), d);
  if (!d.pairing) {
    const char* label = TR("Unpair all");
    const char* off = TR("Turn off all");
    const float width = FitWidth(ImGui::GetFontSize() * 10, {label, off});
    const float both = width * 2 + ImGui::GetStyle().ItemSpacing.x;
    if (ImGui::GetContentRegionMax().x - (ImGui::GetItemRectMax().x - ImGui::GetWindowPos().x) >=
        both + ImGui::GetStyle().ItemSpacing.x) {
      ImGui::SameLine();
      ImGui::SetCursorPosX(ImGui::GetContentRegionMax().x - both);
    }
    ImGui::BeginDisabled(d.joined == 0);
    if (TintButton(off, kWarn, width)) Current()->PowerOffAll(Report(off));
    ImGui::EndDisabled();
    ImGui::SameLine();
    ImGui::BeginDisabled(d.paired == 0);
    if (TintButton(label, kBad, width)) ImGui::OpenPopup(TR("Unpair all?"));
    ImGui::EndDisabled();
  }
  if (Confirm(TR("Unpair all?"), TR("Every device will need to be paired again")))
    Current()->Forget(-1, Report(TR("Unpair all")));
  ImGui::Spacing();
  const auto& style = ImGui::GetStyle();
  const float gap = style.ItemSpacing.x;
  const float available = ImGui::GetContentRegionAvail().x;
  const float widestAction = std::max({ImGui::CalcTextSize(TR("Replace")).x,
                                      ImGui::CalcTextSize(TR("Unpair")).x,
                                      ImGui::CalcTextSize(TR("More...")).x});
  const float minCardWidth = 3 * (widestAction + 2 * style.FramePadding.x) + 2 * (style.WindowPadding.x + gap);
  const int preferred = available > ImGui::GetFontSize() * 60 ? 3 : 2;
  const int columns = std::clamp(int((available + gap) / (minCardWidth + gap)), 1, preferred);
  // Only the cards scroll: the title and the pairing bar stay. (The scrollbar takes its width from the cards.)
  ImGui::BeginChild("##cards", ImVec2(0, 0), ImGuiChildFlags_None);
  const float inner = ImGui::GetContentRegionAvail().x;
  const float w = (inner - gap * (columns - 1)) / columns;
  for (int i = 0; i < d.slotCount; ++i) {
    if (i % columns) ImGui::SameLine();
    SlotCard(Current(), d, i, w);
  }
  ImGui::EndChild();
}

// Every device paired to the dongle (firmware 0x003B+): the ones with a slot, and spares that take a slot when
// they're turned on (the slot of whichever device has been off the longest).
void Ui::Paired(const DongleState& d) {
  Title(TR("Paired devices"), lh::ui::Icon::Tracker);
  auto dongle = Current();
  if (!dongle) return;
  dongle->WantPairedList();
  PairBar(Current(), d);
  if (!d.pairing) {
    const char* label = TR("Unpair all");
    const float width = FitWidth(ImGui::GetFontSize() * 10, {label});
    ImGui::SameLine();
    ImGui::SetCursorPosX(ImGui::GetContentRegionMax().x - width);
    ImGui::BeginDisabled(d.pairedList.empty());
    if (TintButton(label, kBad, width)) ImGui::OpenPopup(TR("Unpair all?"));
    ImGui::EndDisabled();
  }
  if (Confirm(TR("Unpair all?"), TR("Every device will need to be paired again"))) dongle->Forget(-1, Report(TR("Unpair all")));
  if (!d.pairList) { ImGui::TextDisabled(TR("Reading...")); return; }
  ImGui::TextDisabled(TR("%d of %d paired"), int(d.pairedList.size()), d.pairMax);
  ImGui::Spacing();
  PairedTable({{dongle, d, 0}});
}

// The paired-device rows of one dongle, or of a receiver's radios (each row acts on the radio it's on).
void Ui::PairedTable(const std::vector<RadioView>& radios) {
  const bool receiver = radios.size() > 1 || (!radios.empty() && radios.front().radio);
  ImGui::BeginChild("##paired", ImVec2(0, 0), ImGuiChildFlags_None);
  if (ImGui::BeginTable("paired", receiver ? 6 : 5, ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerH | ImGuiTableFlags_SizingStretchProp)) {
    const float fs = ImGui::GetFontSize();
    ImGui::TableSetupColumn(TR("Device"));
    if (receiver) {
      const char* on = TR("On");
      ImGui::TableSetupColumn(on, ImGuiTableColumnFlags_WidthFixed, std::max(fs * 5, ImGui::CalcTextSize(on).x));
    }
    const char* slot = TR("Slot");
    ImGui::TableSetupColumn(slot, ImGuiTableColumnFlags_WidthFixed, std::max(fs * 3, ImGui::CalcTextSize(slot).x));
    const char* state = TR("State");
    ImGui::TableSetupColumn(state, ImGuiTableColumnFlags_WidthFixed, std::max(fs * 5, ImGui::CalcTextSize(state).x));
    const char* radio = TR("Radio");
    ImGui::TableSetupColumn(radio, ImGuiTableColumnFlags_WidthFixed, std::max(fs * 7, ImGui::CalcTextSize(radio).x));
    const float bw = std::max(ImGui::CalcTextSize(TR("Rename")).x, ImGui::CalcTextSize(TR("Unpair")).x) + ImGui::GetStyle().FramePadding.x * 2;
    ImGui::TableSetupColumn("##actions", ImGuiTableColumnFlags_WidthFixed, bw * 2 + ImGui::GetStyle().ItemSpacing.x);
    ImGui::TableHeadersRow();
    for (size_t k = 0; k < radios.size(); ++k) {
      const auto& dongle = radios[k].dongle;
      const DongleState& d = radios[k].state;
      ImGui::PushID(int(k));
      for (const auto& p : d.pairedList) {
        ImGui::PushID(p.index);
        ImGui::TableNextRow();
        ImGui::TableNextColumn();
        std::string label = p.name;
        if (const auto kn = known_.find(p.pairId); kn != known_.end()) {
          if (label.empty()) label = !kn->second.nickname.empty() ? kn->second.nickname : kn->second.model;
          if (!kn->second.serial.empty()) label += (label.empty() ? "" : "  ") + kn->second.serial;
        }
        if (label.empty()) label = std::string(TR("Unknown device")) + "  " + p.pairId.substr(0, 8);
        ImGui::TextColored(p.on ? ImGui::GetStyleColorVec4(ImGuiCol_Text) : kOff, "%s", label.c_str());
        if (receiver) {
          ImGui::TableNextColumn();
          ImGui::TextUnformatted(lh::i18n::Fmt(TR("Radio %d"), radios[k].radio).c_str());
        }
        ImGui::TableNextColumn();
        if (p.slot >= 0) ImGui::Text("%d", p.slot); else ImGui::TextDisabled("-");
        ImGui::TableNextColumn();
        if (p.on) ImGui::TextColored(kGood, TR("Connected"));
        else if (p.slot >= 0) ImGui::TextDisabled(TR("Off"));
        else ImGui::TextDisabled(TR("Spare"));
        ImGui::TableNextColumn();
        if (p.radio) ImGui::Text("0x%08X", unsigned(p.radio)); else ImGui::TextDisabled("-");
        ImGui::TableNextColumn();
        if (ImGui::SmallButton(TR("Rename"))) {
          pendingEntry_ = p.index;
          std::snprintf(rename_, sizeof rename_, "%s", p.name.c_str());
          ImGui::OpenPopup(NOTR("rename entry"));
        }
        ImGui::SameLine();
        if (ImGui::SmallButton(TR("Unpair"))) { pendingEntry_ = p.index; ImGui::OpenPopup(TR("Unpair?")); }
        if (ImGui::BeginPopup(NOTR("rename entry"))) {
          ImGui::TextDisabled(TR("Name"));
          ImGui::SetNextItemWidth(fs * 14);
          if (ImGui::IsWindowAppearing()) ImGui::SetKeyboardFocusHere();
          if (ImGui::InputText("##name", rename_, sizeof rename_, ImGuiInputTextFlags_EnterReturnsTrue)) {
            if (pendingEntry_ == p.index) {
              known_[p.pairId].nickname = rename_;
              knownDirty_ = true;
              dongle->RenamePaired(p.index, rename_, Report(TR("Rename")));
            }
            ImGui::CloseCurrentPopup();
          }
          ImGui::TextDisabled(TR("Enter to save"));
          ImGui::EndPopup();
        }
        const auto text = lh::i18n::Fmt(TR("Unpair %s? It can't connect until it's paired again."), label.c_str());
        if (Confirm(TR("Unpair?"), text.c_str()) && pendingEntry_ == p.index) dongle->ForgetPaired(p.index, Report(TR("Unpair")));
        ImGui::PopID();
      }
      ImGui::PopID();
    }
    ImGui::EndTable();
  }
  bool any = false;
  for (const auto& r : radios) any |= !r.state.pairedList.empty();
  if (!any) ImGui::TextDisabled(TR("Nothing paired"));
  ImGui::EndChild();
}

// ---- a NekoVR receiver as one ----

// Pairing: on the radio with the fewest devices (that has room), or the bar of the one pairing now.
void Ui::ReceiverPairBar(const std::vector<RadioView>& radios) {
  for (const auto& r : radios)
    if (r.state.pairing) { PairBar(r.dongle, r.state, r.radio); return; }
  const RadioView* pick = nullptr;
  const auto room = [](const DongleState& d) {
    for (int i = 0; i < d.slotCount; ++i)
      if (!d.slots[i].used || (d.firmware >= 0x003B && !d.slots[i].active)) return true;
    return false;
  };
  for (const auto& r : radios) {
    if (!r.state.open || r.state.firmware == 0) continue;
    const auto better = [&](const RadioView& a, const RadioView& b) {   // a over b
      if (room(a.state) != room(b.state)) return room(a.state);
      return a.state.paired < b.state.paired;   // (ties: the lower radio number, listed first)
    };
    if (!pick || better(r, *pick)) pick = &r;
  }
  if (!pick) {
    ImGui::BeginDisabled();
    BigButton(TR("Pair a device"), ImGui::GetFontSize() * 12);
    ImGui::EndDisabled();
    return;
  }
  PairBar(pick->dongle, pick->state, pick->radio);
}

// The receiver's own page: how it's doing, its radios (each opens on its own), every device on it.
void Ui::ReceiverOverview(const std::vector<RadioView>& radios) {
  // The synced build's name if any radio runs it (a radio that lost its label may still be on the Index HMD one).
  const auto synced = std::find_if(radios.begin(), radios.end(), [](const RadioView& rv) { return rv.state.NekoSync(); });
  const auto* board = radios.empty() ? nullptr : (synced != radios.end() ? *synced : radios.front()).state.FirmwareBoard();
  Title(board ? board->display : TR("NekoVR Receiver"), lh::ui::Icon::Overview);
  ReceiverPairBar(radios);
  int joined = 0, paired = 0, n = 0, inStep = 0;
  double kbps = 0, loss = 0;
  bool pairing = false;
  for (const auto& rv : radios) {
    const DongleState& d = rv.state;
    joined += d.joined; paired += d.paired; kbps += d.kBytesPerSec;
    pairing |= d.pairing;
    inStep += d.syncMode == 1 || d.syncMode == 2;
    for (int i = 0; i < d.slotCount; ++i)
      if (d.slots[i].active && d.slots[i].lossPercent >= 0) { loss += d.slots[i].lossPercent; ++n; }
  }
  if (!pairing) {
    const char* label = TR("Unpair all");
    const char* off = TR("Turn off all");
    const float width = FitWidth(ImGui::GetFontSize() * 10, {label, off});
    ImGui::SameLine();
    ImGui::SetCursorPosX(ImGui::GetContentRegionMax().x - width * 2 - ImGui::GetStyle().ItemSpacing.x);
    ImGui::BeginDisabled(joined == 0);
    if (TintButton(off, kWarn, width))
      for (const auto& rv : radios)
        if (rv.state.joined) rv.dongle->PowerOffAll(Report(off));
    ImGui::EndDisabled();
    ImGui::SameLine();
    ImGui::BeginDisabled(paired == 0);
    if (TintButton(label, kBad, width)) ImGui::OpenPopup(TR("Unpair all?"));
    ImGui::EndDisabled();
  }
  if (Confirm(TR("Unpair all?"), TR("Every device will need to be paired again")))
    for (const auto& rv : radios)
      if (rv.state.paired) rv.dongle->Forget(-1, Report(TR("Unpair all")));
  ImGui::Spacing();
  const float gap = ImGui::GetStyle().ItemSpacing.x;
  const float tw = (ImGui::GetContentRegionAvail().x - gap * 3) / 4;
  char v[64];
  std::snprintf(v, sizeof v, "%d / %d", joined, paired);
  Tile("r1", v, TR("Devices connected"), joined ? kGood : kOff, tw);
  ImGui::SameLine();
  std::snprintf(v, sizeof v, "%d / %d", inStep, int(radios.size()));
  Tile("r2", v, TR("Radios in step"), radios.size() < 2 ? kOff : inStep == int(radios.size()) ? kGood : kWarn, tw);
  ImGui::SameLine();
  std::snprintf(v, sizeof v, TR("%.1f kB/s"), kbps);
  Tile("r3", v, TR("data from devices"), kAccent, tw);
  ImGui::SameLine();
  if (n) std::snprintf(v, sizeof v, "%.1f %%", loss / n); else std::snprintf(v, sizeof v, "-");
  Tile("r4", v, TR("radio loss (resent)"), n ? LossColor(loss / n) : kOff, tw);
  ImGui::Spacing();

  ImGui::BeginChild("##receiver", ImVec2(0, 0), ImGuiChildFlags_None);   // scrolls below the tiles
  ImGui::SeparatorText(TR("Radios"));
  // One small card per radio: its number, devices on it, in step or not. Picking one opens its own pages.
  const float fs = ImGui::GetFontSize();
  const float avail = ImGui::GetContentRegionAvail().x;
  const int columns = std::clamp(int((avail + gap) / (fs * 11 + gap)), 1, 7);
  const float cw = (avail - gap * (columns - 1)) / columns;
  const float ch = ImGui::GetTextLineHeightWithSpacing() * 3 + ImGui::GetStyle().WindowPadding.y * 2;
  for (size_t k = 0; k < radios.size(); ++k) {
    const DongleState& d = radios[k].state;
    if (k % size_t(columns)) ImGui::SameLine();
    ImGui::PushID(int(k));
    const ImVec4 edge = !d.open ? kBad : d.joined ? kGood : d.paired ? kWarn : kOff;
    ImGui::PushStyleColor(ImGuiCol_Border, ImVec4(edge.x, edge.y, edge.z, 0.6f));
    ImGui::BeginChild("radio", ImVec2(cw, ch), ImGuiChildFlags_Borders, ImGuiWindowFlags_NoScrollbar);
    ImGui::PopStyleColor();
    Dot(edge);
    ImGui::TextUnformatted(lh::i18n::Fmt(TR("Radio %d"), radios[k].radio).c_str());
    ImGui::TextDisabled("%s", lh::i18n::Fmt(TR("%d of %d on"), d.joined, d.paired).c_str());
    const std::string step = d.syncMode == 1 ? std::string(TR("Leading")) : d.syncMode == 2 ? lh::i18n::Fmt(TR("In step, %d"), d.syncRank)
                           : d.syncMode == 0 ? std::string(TR("On its own")) : std::string("-");
    ImGui::TextColored(d.syncMode == 1 || d.syncMode == 2 ? kInfo : kOff, "%s", step.c_str());
    ImGui::EndChild();
    if (ImGui::IsItemClicked()) dongle_ = d.serial;   // its own pages
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", lh::i18n::Fmt(TR("Open Radio %d"), radios[k].radio).c_str());
    ImGui::PopID();
  }

  ImGui::Spacing();
  ImGui::SeparatorText(TR("Devices"));
  if (!paired) ImGui::TextDisabled(TR("Nothing paired"));
  else if (ImGui::BeginTable("devices", 8, ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerH | ImGuiTableFlags_SizingStretchProp)) {
    const auto fit = [&](const char* head, float least) { return std::max(ImGui::CalcTextSize(head).x, fs * least); };
    ImGui::TableSetupColumn(TR("Device"));
    ImGui::TableSetupColumn(TR("Radio"), ImGuiTableColumnFlags_WidthFixed, fit(TR("Radio"), 4));
    ImGui::TableSetupColumn(TR("Status"), ImGuiTableColumnFlags_WidthFixed, fit(TR("Connected"), 6) + fs);
    ImGui::TableSetupColumn(TR("Signal"), ImGuiTableColumnFlags_WidthFixed, fs * 8);
    ImGui::TableSetupColumn(TR("Loss"), ImGuiTableColumnFlags_WidthFixed, fs * 5);
    ImGui::TableSetupColumn(TR("Data"), ImGuiTableColumnFlags_WidthFixed, fs * 6);
    ImGui::TableSetupColumn(TR("Key"), ImGuiTableColumnFlags_WidthFixed, fs * 7);
    ImGui::TableSetupColumn("##unpair", ImGuiTableColumnFlags_WidthFixed, ImGui::CalcTextSize(TR("Unpair")).x + ImGui::GetStyle().FramePadding.x * 2);
    ImGui::TableHeadersRow();
    for (size_t k = 0; k < radios.size(); ++k) {
      const DongleState& d = radios[k].state;
      ImGui::PushID(int(k));
      for (int i = 0; i < d.slotCount; ++i) {
        const auto& sl = d.slots[i];
        if (!sl.used) continue;
        ImGui::PushID(i);
        ImGui::TableNextRow(ImGuiTableRowFlags_None, ImGui::GetFrameHeight());
        ImGui::TableNextColumn(); ImGui::AlignTextToFramePadding();
        ImGui::TextUnformatted(DeviceLabel(sl).c_str());
        ImGui::TableNextColumn(); ImGui::AlignTextToFramePadding();
        ImGui::TextDisabled("%d", radios[k].radio);
        ImGui::TableNextColumn(); ImGui::AlignTextToFramePadding();
        Dot(sl.active ? kGood : kOff, 5, true);
        ImGui::TextColored(sl.active ? kGood : kOff, "%s", sl.active ? TR("Connected") : TR("Off"));
        ImGui::TableNextColumn(); ImGui::AlignTextToFramePadding();
        if (sl.active) { SignalBars(sl.rssiDongle); ImGui::SameLine(); ImGui::TextColored(RssiColor(sl.rssiDongle), TR("%d dBm"), sl.rssiDongle); }
        else ImGui::TextDisabled("-");
        ImGui::TableNextColumn(); ImGui::AlignTextToFramePadding();
        if (sl.active && sl.lossPercent >= 0) ImGui::TextColored(LossColor(sl.lossPercent), "%.1f %%", sl.lossPercent); else ImGui::TextDisabled("-");
        ImGui::TableNextColumn(); ImGui::AlignTextToFramePadding();
        if (sl.active) ImGui::Text(TR("%.1f kB/s"), sl.kBytesPerSec); else ImGui::TextDisabled("-");
        ImGui::TableNextColumn(); ImGui::AlignTextToFramePadding();
        KeyCell(sl);
        ImGui::TableNextColumn();
        if (ImGui::SmallButton(TR("Unpair"))) ImGui::OpenPopup(TR("Unpair?"));
        const auto text = lh::i18n::Fmt(TR("Unpair %s? It can't connect until it's paired again."), DeviceLabel(sl).c_str());
        if (Confirm(TR("Unpair?"), text.c_str())) radios[k].dongle->Forget(i, Report(TR("Unpair")));
        ImGui::PopID();
      }
      ImGui::PopID();
    }
    ImGui::EndTable();
  }
  ImGui::EndChild();
}

void Ui::ReceiverPaired(const std::vector<RadioView>& radios) {
  Title(TR("Paired devices"), lh::ui::Icon::Tracker);
  ReceiverPairBar(radios);
  bool any = false, read = !radios.empty(), pairing = false;
  int count = 0, most = 0;
  for (const auto& r : radios) {
    r.dongle->WantPairedList();
    any |= !r.state.pairedList.empty();
    read &= r.state.pairList;
    pairing |= r.state.pairing;
    count += int(r.state.pairedList.size());
    most += r.state.pairMax;
  }
  if (!pairing) {
    const char* label = TR("Unpair all");
    const float width = FitWidth(ImGui::GetFontSize() * 10, {label});
    ImGui::SameLine();
    ImGui::SetCursorPosX(ImGui::GetContentRegionMax().x - width);
    ImGui::BeginDisabled(!any);
    if (TintButton(label, kBad, width)) ImGui::OpenPopup(TR("Unpair all?"));
    ImGui::EndDisabled();
  }
  if (Confirm(TR("Unpair all?"), TR("Every device will need to be paired again")))
    for (const auto& r : radios)
      if (!r.state.pairedList.empty()) r.dongle->Forget(-1, Report(TR("Unpair all")));
  if (!read) { ImGui::TextDisabled(TR("Reading...")); return; }
  ImGui::TextDisabled(TR("%d of %d paired"), count, most);
  ImGui::Spacing();
  PairedTable(radios);
}

void Ui::ReceiverFirmware(const std::vector<RadioView>& radios) {
  Title(TR("Firmware"), lh::ui::Icon::Chip);
  const fs::path dir = PackagedDongleDir();
  const uint16_t packaged = dir.empty() ? 0 : lh::dongle_firmware::PackageVersion(dir);
  bool installer = false, have = !radios.empty(), behind = false;
  if (ImGui::BeginTable("fw", 3, ImGuiTableFlags_SizingStretchProp | ImGuiTableFlags_RowBg)) {
    for (const auto& r : radios) {
      const DongleState& d = r.state;
      const auto* board = d.FirmwareBoard();
      installer |= d.ValveSingleImage();
      have &= board && !dir.empty() && lh::dongle_firmware::Has(dir, *board);
      behind |= packaged && d.firmware && d.firmware != packaged;
      ImGui::TableNextRow();
      ImGui::TableNextColumn();
      ImGui::TextUnformatted(lh::i18n::Fmt(TR("Radio %d"), r.radio).c_str());
      ImGui::TableNextColumn();
      ImGui::TextUnformatted(lh::i18n::Fmt(TR("%d (%s%s%s)"), d.firmware, BoardName(d.board, d.softdeviceVariant).c_str(),
                                           d.bank == 1 ? TR(", bank A") : d.bank == 2 ? TR(", bank B") : "", d.watchdog ? TR(", watchdog") : "")
                                 .c_str());
      ImGui::TableNextColumn();
      ImGui::TextDisabled("%s", ShortSerial(d.serial).c_str());
    }
    ImGui::EndTable();
  }
  ImGui::Spacing();
  ImGui::SeparatorText(TR("Update"));
  if (installer) {
    ImGui::TextWrapped(TR("Update it from openhouse-installer: Update Devices"));
  } else {
    if (!have) ImGui::TextColored(kWarn, TR("Firmware not found next to the app"));
    else if (packaged) ImGui::TextDisabled("%s", lh::i18n::Fmt(TR("Packaged firmware %d"), packaged).c_str());
    ImGui::BeginDisabled(!have || updating_);
    if (TintButton(updating_ ? TR("Updating...") : TR("Update all radios"), behind ? kAccent : kInfo, ImGui::GetFontSize() * 12))
      ImGui::OpenPopup(TR("Update?"));
    ImGui::EndDisabled();
    if (have && Confirm(TR("Update?"), TR("Every device drops for a few seconds"))) StartReceiverUpdate(radios, dir);
  }
  {
    std::lock_guard lock(updateMutex_);
    if (!updateStatus_.empty()) ImGui::TextColored(updateError_ ? kBad : updating_ ? kInfo : kGood, "%s", updateStatus_.c_str());
  }
  std::vector<std::shared_ptr<Dongle>> dongles;
  std::vector<DongleState> states;
  for (const auto& r : radios) { dongles.push_back(r.dongle); states.push_back(r.state); }
  UsbSection(dongles, states, true);
}

// Each radio updates itself (its bank), one after another; it stops at the first that fails.
void Ui::StartReceiverUpdate(std::vector<RadioView> radios, const fs::path& dir) {
  if (updating_ || radios.empty()) return;
  if (updater_.joinable()) updater_.join();
  updating_ = true;
  auto set = [this](const std::string& s, bool error = false) {
    std::lock_guard lock(updateMutex_);
    updateStatus_ = s;
    updateError_ = error;
  };
  // Each step's done callback holds the chain (no cycle: it refers to itself weakly).
  using Step = std::function<void(size_t)>;
  auto next = std::make_shared<Step>();
  *next = [this, radios, dir, set, self = std::weak_ptr<Step>(next)](size_t k) {
    if (k >= radios.size()) { set(TR("Updated")); updating_ = false; return; }
    const auto& r = radios[k];
    const DongleState d = r.dongle->Snapshot();
    const std::string name = lh::i18n::Fmt(TR("Radio %d"), r.radio);
    const auto* board = d.FirmwareBoard();
    std::vector<uint8_t> image;
    if (!board || !d.Banked() || !lh::dongle_firmware::Read(dir, *board, lh::doorman_boards::BankEntry(d.bank), &image) || image.size() < 1024) {
      set(name + ": " + TR("Firmware not found next to the app"), true);
      updating_ = false;
      return;
    }
    r.dongle->BankUpdate(std::move(image),
                         [set, name](float f) { set(name + ": " + lh::i18n::Fmt(TR("Writing the firmware... %d%%"), int(f * 100))); },
                         [this, set, name, keep = self.lock(), k](bool ok, const std::string& message) {
                           if (!ok) { set(name + ": " + lh::i18n::Fmt(TR("Update failed: %s"), message.c_str()), true); updating_ = false; return; }
                           if (keep) (*keep)(k + 1);
                         });
  };
  set(TR("Writing the firmware..."));
  (*next)(0);
}

void Ui::Radio(const DongleState& d) {
  Title(TR("Radio"), lh::ui::Icon::Wireless);
  // every slot, one row each
  if (ImGui::BeginTable("radio", d.haveAntenna ? 10 : 9, ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerH | ImGuiTableFlags_SizingStretchProp)) {
    const float fs = ImGui::GetFontSize();
    const char* slot = TR("Slot");
    ImGui::TableSetupColumn(slot, ImGuiTableColumnFlags_WidthFixed, std::max(fs * 3, ImGui::CalcTextSize(slot).x));
    ImGui::TableSetupColumn(TR("Device"));
    for (const char* c : {TR("Polls/s"), TR("Loss"), TR("Resent/s"), TR("Frames/s"), TR("Data"), TR("On air")})
      ImGui::TableSetupColumn(c, ImGuiTableColumnFlags_WidthFixed, std::max(fs * 5.2f, ImGui::CalcTextSize(c).x));
    const char* signal = TR("Signal d / t");
    ImGui::TableSetupColumn(signal, ImGuiTableColumnFlags_WidthFixed, std::max(fs * 7.5f, ImGui::CalcTextSize(signal).x));
    if (d.haveAntenna) {
      const char* antenna = TR("Antenna");
      ImGui::TableSetupColumn(antenna, ImGuiTableColumnFlags_WidthFixed, std::max(fs * 4.5f, ImGui::CalcTextSize(antenna).x));
    }
    ImGui::TableHeadersRow();
    for (int i = 0; i < d.slotCount; ++i) {
      const auto& s = d.slots[i];
      ImGui::TableNextRow();
      ImGui::TableNextColumn();
      char label[8];
      std::snprintf(label, sizeof label, "%d", i);
      if (ImGui::Selectable(label, selectedSlot_ == i, ImGuiSelectableFlags_SpanAllColumns)) selectedSlot_ = i;
      ImGui::TableNextColumn();
      if (!s.used) { ImGui::TextDisabled(TR("Empty")); continue; }
      ImGui::TextColored(s.active ? ImGui::GetStyleColorVec4(ImGuiCol_Text) : kOff, "%s", DeviceLabel(s).c_str());
      if (!s.active) continue;
      ImGui::TableNextColumn(); ImGui::Text("%.0f", s.pollsPerSec);
      ImGui::TableNextColumn(); ImGui::TextColored(LossColor(s.lossPercent), "%.1f %%", std::max(0.0, s.lossPercent));
      ImGui::TableNextColumn(); ImGui::Text("%.0f", s.resendsPerSec + s.dupPerSec);
      ImGui::TableNextColumn(); ImGui::Text("%.0f", s.framesPerSec);
      ImGui::TableNextColumn(); ImGui::Text(TR("%.1f kB/s"), s.kBytesPerSec);
      ImGui::TableNextColumn();
      if (s.airKBytesPerSec > 0) ImGui::Text(TR("%.1f kB/s"), s.airKBytesPerSec); else ImGui::TextDisabled("-");
      ImGui::TableNextColumn();
      ImGui::TextColored(RssiColor(s.rssiDongle), "%d", s.rssiDongle);
      ImGui::SameLine(0, 4); ImGui::TextDisabled("/"); ImGui::SameLine(0, 4);
      ImGui::TextColored(RssiColor(s.rssiDevice), TR("%d dBm"), s.rssiDevice);
      if (d.haveAntenna) { ImGui::TableNextColumn(); AntennaCell(d, s); }
    }
    ImGui::EndTable();
  }
  if (d.haveAntenna) {   // the dongle's antenna switch: automatic, or held to one antenna (until the dongle restarts)
    ImGui::Spacing();
    ImGui::AlignTextToFramePadding();
    ImGui::TextUnformatted(TR("Antennas"));
    const char* modes[3] = {TR("Automatic"), TR("A only"), TR("B only")};
    for (int m = 0; m < 3; ++m) {
      ImGui::SameLine();
      if (ImGui::RadioButton(modes[m], d.antMode == m) && d.antMode != m) Current()->SetAntennaMode(m, Report(TR("Antennas")));
    }
    ImGui::SameLine();
    ImGui::TextDisabled("%s", d.antMode ? TR("Back to automatic when the dongle restarts") : TR("Each device uses whichever antenna hears it better"));
  }
  // the selected slot in detail: graphs over the last two minutes
  const auto& s = d.slots[selectedSlot_];
  ImGui::Spacing();
  char head[256];
  std::snprintf(head, sizeof head, TR("Slot %d: %s"), selectedSlot_, s.used ? DeviceLabel(s).c_str() : TR("Empty"));
  ImGui::SeparatorText(head);
  if (!s.active) { ImGui::TextDisabled(s.used ? TR("Not connected") : TR("Nothing paired")); return; }
  const float gap = ImGui::GetStyle().ItemSpacing.x;
  const float gw = (ImGui::GetContentRegionAvail().x - gap * 2) / 3, gh = ImGui::GetFontSize() * 6;
  char o[256];
  std::snprintf(o, sizeof o, TR("loss %.1f %%"), std::max(0.0, s.lossPercent));
  Graph("##loss", s.lossHistory, 0, 25, LossColor(s.lossPercent), o, gw, gh);
  ImGui::SameLine();
  std::snprintf(o, sizeof o, TR("signal %d dBm"), s.rssiDongle);
  Graph("##rssi", s.rssiHistory, -95, -35, RssiColor(s.rssiDongle), o, gw, gh);
  ImGui::SameLine();
  float peak = 4;
  for (float x : s.kbpsHistory) peak = std::max(peak, x * 1.2f);
  std::snprintf(o, sizeof o, TR("%.1f kB/s"), s.kBytesPerSec);
  Graph("##kbps", s.kbpsHistory, 0, peak, kInfo, o, gw, gh);
  ImGui::TextDisabled(TR("last two minutes"));
  ImGui::Spacing();
  if (ImGui::BeginTable("detail", 4, ImGuiTableFlags_SizingStretchProp)) {
    const auto row = [](const char* a, const std::string& b, const char* c, const std::string& e) {
      ImGui::TableNextRow();
      ImGui::TableNextColumn(); ImGui::TextDisabled("%s", a);
      ImGui::TableNextColumn(); ImGui::TextUnformatted(b.c_str());
      ImGui::TableNextColumn(); ImGui::TextDisabled("%s", c);
      ImGui::TableNextColumn(); ImGui::TextUnformatted(e.c_str());
    };
    char a[256], b[64];
    std::snprintf(a, sizeof a, TR("%.0f Hz"), s.imuHz); std::snprintf(b, sizeof b, "%.0f / s", s.lightPerSec);
    row(TR("IMU"), a, TR("Light frames"), b);
    std::snprintf(a, sizeof a, "%.1f / s", s.crcPerSec); std::snprintf(b, sizeof b, "%.1f / s", s.timeoutsPerSec);
    row(TR("Corrupted answers"), a, TR("No answer"), b);
    std::snprintf(a, sizeof a, "%d", s.deviceMissed); std::snprintf(b, sizeof b, "%d", s.deviceCrc);
    row(TR("Polls the device missed"), a, TR("Corrupted polls (device)"), b);
    std::snprintf(a, sizeof a, "%.0f / s", s.dropsPerSec);
    std::snprintf(b, sizeof b, TR("%d .. %d dBm"), s.rssiMin, s.rssiMax);
    row(TR("Dropped on the dongle"), a, TR("Signal range"), b);
    if (s.saturationPercent >= 0) {
      std::snprintf(a, sizeof a, "%d %%", s.saturationPercent);
      row(TR("Saturation"), a, "", "");
    }
    std::snprintf(a, sizeof a, "%.0f / s", s.deviceDropsPerSec); std::snprintf(b, sizeof b, "%.1f / s", s.deviceReplyDropsPerSec);
    row(TR("Dropped on the device"), a, TR("Replies dropped"), b);
    if (d.haveAntenna) {   // per antenna: signal, loss, polls a second; how often the preference moved
      for (int k = 0; k < 2; ++k) {
        const auto& side = s.ant[size_t(k)];
        const std::string polls = lh::i18n::Fmt(TR("%.0f polls/s"), side.pollsPerSec);
        row(AntennaName(k), AntennaLine(side), k == 0 ? TR("Polls on A") : TR("Polls on B"), polls);
      }
      const int inUse = AntennaInUse(d, s);
      const std::string retry = s.antRetryPercent >= 0 ? lh::i18n::Fmt(TR("%.0f %% answered"), s.antRetryPercent) : std::string("-");
      row(TR("Antenna in use"), inUse < 0 ? std::string("-") : std::string(AntennaName(inUse)), TR("Retries on the other antenna"), retry);
      row(TR("Antenna changes"), std::to_string(s.antSwitches), "", "");
    }
    if (s.airKBytesPerSec > 0 && s.kBytesPerSec > 0) {
      std::snprintf(a, sizeof a, TR("%.0f %% smaller"), 100.0 * (1 - s.airKBytesPerSec / s.kBytesPerSec));
      std::snprintf(b, sizeof b, "%llu", static_cast<unsigned long long>(s.frames));
      row(TR("Compression"), a, TR("Frames since start"), b);
    }
    ImGui::EndTable();
  }
}

uint16_t Ui::AllowedMaskFor(const std::string& serial) const {
  const auto it = channelPolicy_.dongles.find(serial);
  if (it != channelPolicy_.dongles.end()) {
    if (it->second.mode == lh::DoormanChannelPolicy::Mode::Whitelist) return it->second.mask;
    if (it->second.mode == lh::DoormanChannelPolicy::Mode::Blacklist) return uint16_t(0xFFFFu & ~it->second.mask);
  }
  return uint16_t(0xFFFFu & ~channelPolicy_.globalBlacklist);
}

void Ui::ApplyChannelPolicy(const std::string& note) {
  std::string err;
  if (!lh::doorman_channels::SavePolicyToSettings(channelPolicy_, &err)) {
    Toast(lh::i18n::Fmt(TR("Couldn't save settings.json: %s"), err.c_str()), true);
    return;
  }
  // Single owner: while SteamVR's openhouse driver is running, it reloads settings.json within
  // 1 s and applies cmd 0x36 / cmd 0x30 atomically without racing this app. Outside SteamVR, apply
  // directly to plugged-in main dongles so edits take effect immediately.
  const bool driverActive = driver_.Connected() || lh::platform::VrserverRunning();
  if (!driverActive) {
    std::vector<std::shared_ptr<Dongle>> dongles;
    for (const auto& dg : manager_.Dongles()) {
      const auto snap = dg->Snapshot();
      if (snap.roleRunning == 1 || snap.role == 1) continue;  // repeaters follow their main over the air
      dongles.push_back(dg);
    }
    std::sort(dongles.begin(), dongles.end(), [](const auto& a, const auto& b) { return a->Serial() < b->Serial(); });
    std::vector<std::string> serials;
    for (const auto& dg : dongles) serials.push_back(dg->Serial());
    lh::usb::DoormanHomePlanner planner;
    planner.SetPolicy(channelPolicy_);
    const std::vector<uint16_t> homes = planner.Homes(serials, now_);
    for (size_t i = 0; i < dongles.size(); ++i) {
      const auto snap = dongles[i]->Snapshot();
      // Same rule as DoormanDongle::TakesHome: a home below the firmware minimum falls back to all 16.
      if (snap.firmware >= 0x002F)
        dongles[i]->SetHome(lh::doorman_channels::Popcount16(homes[i]) >= lh::usb::DoormanMinHomeChannels(snap.firmware) ? homes[i] : uint16_t(0xFFFF), nullptr);
      if (snap.firmware >= 0x0034) dongles[i]->SetHopTuning(channelPolicy_.tuning, nullptr);
    }
  }
  Toast(note, false, 4);
}

void Ui::Channels(const DongleState& d) {
  Title(TR("Channels"), lh::ui::Icon::Channels);
  const int minCh = (d.firmware > 0 && d.firmware < 0x0030) ? 8 : lh::doorman_channels::kMinHomeChannels;
  const bool homeSupported = d.firmware == 0 || d.firmware >= 0x002F;
  const bool tuningSupported = d.firmware >= 0x0034;

  const auto ruleIt = channelPolicy_.dongles.find(d.serial);
  const lh::DoormanChannelPolicy::Mode mode =
      ruleIt != channelPolicy_.dongles.end() ? ruleIt->second.mode : lh::DoormanChannelPolicy::Mode::Auto;
  const uint16_t allowedMask = AllowedMaskFor(d.serial);
  const int allowedCount = lh::doorman_channels::Popcount16(allowedMask);

  // Per-hop RF congestion metrics computed strictly from the dongle's own cmd 0x22 scan.
  std::array<lh::doorman_channels::HopRfInfo, kHops> hopRf{};
  bool haveRf = false;
  int gradeCount[4] = {};
  for (int k = 0; k < kHops; ++k) {
    hopRf[size_t(k)] = lh::doorman_channels::EvaluateHopRf(k, d.scan, d.scanAvg, d.scanBusyPct);
    if (hopRf[size_t(k)].valid) {
      haveRf = true;
      gradeCount[std::clamp(hopRf[size_t(k)].grade, 0, 3)]++;
    }
  }
  auto gradeColor = [](int grade) -> ImVec4 {
    return grade == 0 ? kGood : grade == 1 ? kInfo : grade == 2 ? kWarn : kBad;
  };
  const auto gradeWord = [](int grade) {
    return grade == 0 ? TR("Clean") : grade == 1 ? TR("Fair")
         : grade == 2 ? TR("Busy") : TR("Crowded");
  };

  auto setAllowedMask = [&](uint16_t nextAllowed, const std::string& note) {
    if (lh::doorman_channels::Popcount16(nextAllowed) < minCh) {
      Toast(lh::i18n::Fmt(TR("At least %d channels must stay allowed"), minCh), true, 4);
      return;
    }
    if (mode == lh::DoormanChannelPolicy::Mode::Auto) {
      channelPolicy_.globalBlacklist = uint16_t(0xFFFFu & ~nextAllowed);
    } else if (mode == lh::DoormanChannelPolicy::Mode::Blacklist) {
      channelPolicy_.dongles[d.serial].mask = uint16_t(0xFFFFu & ~nextAllowed);
    } else {
      channelPolicy_.dongles[d.serial].mask = nextAllowed;
    }
    ApplyChannelPolicy(note);
  };

  ImGui::TextWrapped(TR("Click a channel to block or allow it (min %d)"), minCh);
  ImGui::Spacing();

  // Mode bar: Auto (global) vs Manual Blacklist / Whitelist
  {
    ImGui::BeginDisabled(!homeSupported);
    ImGui::AlignTextToFramePadding();
    ImGui::TextDisabled(TR("Mode:"));
    ImGui::SameLine();
    auto modeBtn = [&](const char* label, lh::DoormanChannelPolicy::Mode m) {
      const bool active = mode == m;
      if (active) PushTint(kInfo);
      if (ImGui::Button(label)) {
        if (m == lh::DoormanChannelPolicy::Mode::Auto) {
          channelPolicy_.dongles.erase(d.serial);
          ApplyChannelPolicy(TR("Using global channel policy"));
        } else if (m == lh::DoormanChannelPolicy::Mode::Blacklist) {
          channelPolicy_.dongles[d.serial] = {m, uint16_t(0xFFFFu & ~allowedMask)};
          ApplyChannelPolicy(TR("Manual blacklist enabled for this dongle"));
        } else {
          channelPolicy_.dongles[d.serial] = {m, allowedMask};
          ApplyChannelPolicy(TR("Manual whitelist enabled for this dongle"));
        }
      }
      if (active) ImGui::PopStyleColor(3);
    };
    modeBtn(TR("Auto (global)"), lh::DoormanChannelPolicy::Mode::Auto);
    ImGui::SameLine();
    modeBtn(TR("Manual Blacklist"), lh::DoormanChannelPolicy::Mode::Blacklist);
    ImGui::SameLine();
    modeBtn(TR("Manual Whitelist"), lh::DoormanChannelPolicy::Mode::Whitelist);
    ImGui::SameLine();
    if (ImGui::Button(TR("Allow all"))) setAllowedMask(0xFFFF, TR("Allowed all 16 channels"));
    if (!lh::doorman_channels::IsDefaultPolicy(channelPolicy_)) {
      ImGui::SameLine();
      if (ImGui::Button(TR("Reset all"))) {
        channelPolicy_ = {};
        ApplyChannelPolicy(TR("Reset channel policy and thresholds to defaults"));
      }
    }
    ImGui::EndDisabled();
    if (!homeSupported) {
      ImGui::TextColored(kWarn, TR("Firmware 0x%04X can't restrict channels: update it"), d.firmware);
    }
  }
  ImGui::Spacing();

  // Hop channels: interactive loss bars + 60 s peak markers + Doorman RF congestion strip + policy state
  {
    const float w = ImGui::GetContentRegionAvail().x, h = ImGui::GetFontSize() * 10.5f;
    const ImVec2 p = ImGui::GetCursorScreenPos();
    ImDrawList* dl = ImGui::GetWindowDrawList();
    dl->AddRectFilled(p, ImVec2(p.x + w, p.y + h), U32(ImVec4(0.06f, 0.07f, 0.09f, 1)), 4);
    const float bw = w / kHops, label = ImGui::GetTextLineHeight() * 2.3f, top = ImGui::GetTextLineHeight() * 1.1f;
    const float base = p.y + h - label;
    const float plotH = std::max(10.f, base - (p.y + top));
    for (int k = 0; k < kHops; ++k) {
      const int freq = d.hopChannel[k] ? 2400 + d.hopChannel[k] : lh::doorman_channels::HopFreqMHz(k);
      const bool allowed = (allowedMask >> k) & 1;
      const bool inHome = d.haveHome ? ((d.homeMask >> k) & 1) : true;
      const bool on = (d.channelMask >> k) & 1;
      const bool idle = d.joined == 0;
      const float loss = idle ? 0.f : d.hopLoss[k];
      const float frac = std::min(1.f, loss / 30.f);
      const float x0 = p.x + k * bw + bw * 0.16f, x1 = p.x + (k + 1) * bw - bw * 0.16f;
      const auto& rf = hopRf[size_t(k)];

      ImGui::SetCursorScreenPos(ImVec2(p.x + k * bw, p.y));
      char btnId[24];
      std::snprintf(btnId, sizeof btnId, "##hop_%d", k);
      const bool clicked = ImGui::InvisibleButton(btnId, ImVec2(bw, h)) && homeSupported;
      const bool hovered = ImGui::IsItemHovered();
      if (hovered) dl->AddRectFilled(ImVec2(p.x + k * bw + 1, p.y + 1), ImVec2(p.x + (k + 1) * bw - 1, p.y + h - 1),
                                     U32(kInfo, 0.10f), 3);

      // Top congestion bar directly from the dongle's own RF scanner
      if (rf.valid) dl->AddRectFilled(ImVec2(x0, p.y + 3), ImVec2(x1, p.y + 7), U32(gradeColor(rf.grade), 0.85f), 1);
      // Small amber marker when firmware adaptive hopping has auto-dropped this channel during this session
      if (d.hopAutoDropCount[size_t(k)] > 0 || d.hopAutoDropSec[size_t(k)] > 0)
        dl->AddCircleFilled(ImVec2(x1 - 3.f, p.y + top + 2.f), 2.8f, U32(kWarn, 0.9f));

      if (!allowed) {
        dl->AddRectFilled(ImVec2(x0, base - plotH * 0.35f), ImVec2(x1, base), U32(kBad, 0.16f), 2);
        dl->AddLine(ImVec2(x0 + 2, base - plotH * 0.32f), ImVec2(x1 - 2, base - 3), U32(kBad, 0.75f), 1.5f);
        dl->AddLine(ImVec2(x1 - 2, base - plotH * 0.32f), ImVec2(x0 + 2, base - 3), U32(kBad, 0.75f), 1.5f);
      } else {
        const ImVec4 c = !on || idle ? kOff : LossColor(loss);
        dl->AddRectFilled(ImVec2(x0, base - std::max(2.f, frac * plotH)), ImVec2(x1, base), U32(c, on ? 0.9f : 0.35f), 2);
        if (!idle && d.hopLossCount[k] > 0 && d.hopLossPeak[k] > 0) {
          const float pf = std::min(1.f, float(d.hopLossPeak[k]) / 30.f);
          const float py = base - std::max(2.f, pf * plotH);
          dl->AddLine(ImVec2(x0, py), ImVec2(x1, py), U32(LossColor(d.hopLossPeak[k]), 0.9f), 2.f);
        }
      }

      char t[16];
      std::snprintf(t, sizeof t, "%d", freq);
      const ImVec2 ts = ImGui::CalcTextSize(t);
      dl->AddText(ImVec2((x0 + x1 - ts.x) / 2, base + 2),
                  U32(!allowed ? kBad : on ? ImGui::GetStyleColorVec4(ImGuiCol_Text) : kOff), t);
      if (!allowed) std::snprintf(t, sizeof t, "%s", TR("blk"));
      else if (!inHome) std::snprintf(t, sizeof t, "%s", TR("out"));
      else if (idle) std::snprintf(t, sizeof t, "%s", on ? "-" : TR("off"));
      else if (!on) std::snprintf(t, sizeof t, "%s", TR("off"));
      else std::snprintf(t, sizeof t, "%d%%", int(loss));
      const ImVec2 ls = ImGui::CalcTextSize(t);
      dl->AddText(ImVec2((x0 + x1 - ls.x) / 2, base + 2 + ts.y), U32(!allowed ? kBad : kOff), t);
      if (d.hopChannel[k] == d.currentChannel && on)
        dl->AddRect(ImVec2(x0 - 2, p.y + top - 2), ImVec2(x1 + 2, base), U32(kInfo, 0.65f), 2);

      if (hovered) {
        std::string tip = std::to_string(freq) + " MHz (hop #" + std::to_string(k) + ")\n";
        tip += !allowed ? TR("Status: Blocked by user policy")
             : !inHome  ? TR("Status: Outside this dongle's home (multi-dongle split)")
             : on       ? TR("Status: Active")
                        : TR("Status: Paused by dongle adaptive hopping");
        if (!idle && on) tip += "\n" + lh::i18n::Fmt(TR("Current loss (2 s): %d%%"), int(loss));
        if (d.hopLossCount[k] > 0) {
          tip += lh::i18n::Fmt(TR("\nRolling ~%d s: avg %.1f%%, peak %d%%"), d.hopLossSamples,
                              d.hopLossAvg[k], int(d.hopLossPeak[k]));
        }
        if (d.hopAutoDropCount[size_t(k)] > 0 || d.hopAutoDropSec[size_t(k)] > 0) {
          char ab[256];
          std::snprintf(ab, sizeof ab, TR("\nFirmware auto-drops: %u (%u s paused)"),
                        unsigned(d.hopAutoDropCount[size_t(k)]), unsigned(d.hopAutoDropSec[size_t(k)]));
          tip += ab;
        }
        if (rf.valid) {
          tip += lh::i18n::Fmt(TR("\nDongle RF: %s (peak %d dBm, avg %d dBm, busy %d%%)"),
                               gradeWord(rf.grade), rf.peakDbm, rf.avgDbm, rf.busyPct);
        }
        if (homeSupported) tip += allowed ? TR("\nClick to block") : TR("\nClick to allow");
        ImGui::SetTooltip("%s", tip.c_str());
      }

      if (clicked) {
        const uint16_t next = allowed ? uint16_t(allowedMask & ~(1u << k)) : uint16_t(allowedMask | (1u << k));
        char note[256];
        std::snprintf(note, sizeof note, TR("%s %d MHz (%d/%d allowed)"), allowed ? TR("Blocked") : TR("Allowed"), freq,
                      lh::doorman_channels::Popcount16(next), kHops);
        setAllowedMask(next, note);
      }
    }
    ImGui::SetCursorScreenPos(ImVec2(p.x, p.y + h));
    ImGui::Dummy(ImVec2(w, 0));
  }

  int on = 0;
  for (int k = 0; k < kHops; ++k) on += (d.channelMask >> k) & 1;
  const int homeOn = d.haveHome ? lh::doorman_channels::Popcount16(d.homeMask) : kHops;
  if (d.joined == 0)
    ImGui::TextDisabled(TR("%d of %d home channels active (%d/%d allowed)  |  no device connected"), on, homeOn,
                        allowedCount, kHops);
  else if (d.hopLossSamples > 0)
    ImGui::TextDisabled(TR("%d of %d home channels active (%d/%d allowed)  |  bars = 2 s loss, ticks = %d s peak"), on, homeOn,
                        allowedCount, kHops, d.hopLossSamples);
  else
    ImGui::TextDisabled(TR("%d of %d home channels active (%d/%d allowed)  |  MHz, loss over the last 2 s"), on, homeOn,
                        allowedCount, kHops);
  if (d.hopLossSamples > 0) {
    ImGui::SameLine();
    if (ImGui::SmallButton(TR("Reset stats"))) Current()->ResetChannelStats();
    if (homeSupported) {
      ImGui::SameLine();
      if (ImGui::SmallButton(TR("Block high-loss"))) {
        const float cut = float(std::max<int>(4, channelPolicy_.tuning.badPct));
        const uint16_t next = lh::doorman_channels::BlockHighLossChannels(
            allowedMask, d.hopLossAvg, d.hopLossCount, cut, std::max(minCh, 6));
        if (next == allowedMask) {
          Toast(TR("No channel is over the loss cutoff"), false, 4);
        } else {
          const int dropped = lh::doorman_channels::Popcount16(allowedMask) - lh::doorman_channels::Popcount16(next);
          const auto note = lh::i18n::Fmt(
              TRN("Blocked %d high-loss channel (%d/%d allowed)", "Blocked %d high-loss channels (%d/%d allowed)", dropped),
              dropped, lh::doorman_channels::Popcount16(next), kHops);
          setAllowedMask(next, note);
        }
      }
    }
  }
  if (d.hopAutoDropNow > 0 || d.hopAutoDropTotalEvents > 0) {
    ImGui::TextColored(d.hopAutoDropNow > 0 ? kWarn : kOff,
                       TR("Paused by the dongle: %d now, %d this session"),
                       d.hopAutoDropNow, d.hopAutoDropTotalEvents);
  }

  // Warn if a whitelisted dongle overlaps another plugged-in main dongle's active home
  if (mode == lh::DoormanChannelPolicy::Mode::Whitelist) {
    for (const auto& other : manager_.Dongles()) {
      if (other->Serial() == d.serial) continue;
      const auto os = other->Snapshot();
      if (os.roleRunning == 1 || os.role == 1) continue;
      const uint16_t oh = os.haveHome ? os.homeMask : AllowedMaskFor(os.serial);
      if (oh & allowedMask) {
        ImGui::TextColored(kWarn, TR("Overlaps %s on %d channels"),
                           ShortSerial(os.serial).c_str(), lh::doorman_channels::Popcount16(uint16_t(oh & allowedMask)));
        break;
      }
    }
  }

  const bool scanning = d.scanTotal > 0;
  const bool diagRunning = d.diag.active;

  // Continuous channel diagnostics (debug mode): collects long-running real loss, firmware auto-drops,
  // and optional RF sweeps, then summarizes all 16 channels for manual or one-click blacklisting.
  ImGui::Spacing();
  ImGui::SeparatorText(TR("Channel diagnostics (debug mode)"));
  {
    ImGui::BeginDisabled(diagRunning);
    ImGui::AlignTextToFramePadding();
    ImGui::TextDisabled(TR("Debug mode:"));
    ImGui::SameLine();
    auto diagModeBtn = [&](const char* label, DiagMode m) {
      const bool active = (diagRunning ? d.diag.mode : diagMode_) == m;
      if (active) PushTint(kInfo);
      if (ImGui::Button(label)) diagMode_ = m;
      if (active) ImGui::PopStyleColor(3);
    };
    diagModeBtn(TR("Hybrid (RF + loss)"), DiagMode::Hybrid);
    ImGui::SameLine();
    diagModeBtn(TR("Tracking loss only"), DiagMode::Passive);
    ImGui::SameLine();
    diagModeBtn(TR("Continuous RF scan"), DiagMode::RfOnly);
    ImGui::EndDisabled();

    if (!diagRunning) {
      ImGui::BeginDisabled(scanning);
      const char* label = TR("Start debug scan");
      const float width = FitWidth(ImGui::GetFontSize() * 13.f, {label});
      if (TintButton(label, kInfo, width)) Current()->StartChannelDiag(diagMode_);
      ImGui::EndDisabled();
    } else {
      const char* label = TR("Stop & summarize");
      const float width = FitWidth(ImGui::GetFontSize() * 13.f, {label});
      if (TintButton(label, kWarn, width)) Current()->StopChannelDiag();
    }
    if (ImGui::GetContentRegionMax().x - (ImGui::GetItemRectMax().x - ImGui::GetWindowPos().x) >= ImGui::GetFontSize() * 25.f)
      ImGui::SameLine();
    ImGui::AlignTextToFramePadding();
    ImGui::PushTextWrapPos(0);
    if (diagRunning) {
      ImGui::TextColored(kInfo, TR("Debug scan running: %d s  |  %d RF passes, %d s tracking samples"),
                         int(d.diag.elapsedSec), d.diag.rfPasses, d.diag.lossTicks);
      if (d.diag.mode == DiagMode::Passive && d.joined == 0) {
        ImGui::TextColored(kWarn, TR("No devices connected: turn trackers on, or use an RF mode"));
      }
    } else if (!d.diag.hasReport) {
      ImGui::TextDisabled(TR("Start a scan, then see each channel's summary"));
    } else {
      ImGui::TextDisabled(TR("Last debug scan ready below."));
    }
    ImGui::PopTextWrapPos();

    if (!diagRunning && d.diag.hasReport) {
      std::array<lh::doorman_channels::HopRfInfo, kHops> diagRf{};
      std::array<lh::doorman_channels::ChannelDiagSummary, kHops> diagSum{};
      int sumGrades[4] = {};
      const int sessSec = std::max(1, int(std::lround(d.diag.elapsedSec)));
      for (int k = 0; k < kHops; ++k) {
        diagRf[size_t(k)] = lh::doorman_channels::EvaluateHopRf(k, d.diag.rfPeak, d.diag.rfAvg, d.diag.rfBusyPct);
        lh::doorman_channels::ChannelDiagInput in;
        in.rf = diagRf[size_t(k)];
        in.avgLossPct = d.diag.lossAvg[size_t(k)];
        in.peakLossPct = int(d.diag.lossPeak[size_t(k)]);
        in.lossSamples = int(d.diag.lossCount[size_t(k)]);
        in.autoDropEvents = int(d.diag.autoDropCount[size_t(k)]);
        in.autoDropSec = int(d.diag.autoDropSec[size_t(k)]);
        in.sessionSec = sessSec;
        diagSum[size_t(k)] = lh::doorman_channels::EvaluateChannelDiag(in);
        if (diagSum[size_t(k)].valid) sumGrades[std::clamp(diagSum[size_t(k)].grade, 0, 3)]++;
      }

      ImGui::Spacing();
      ImGui::PushTextWrapPos(0);
      ImGui::TextColored(kGood, TR("Diagnostic summary (%d s, %d RF passes, %d s tracking): %d Clean, %d Fair, %d Busy, %d Crowded"),
                         sessSec, d.diag.rfPasses, d.diag.lossTicks, sumGrades[0], sumGrades[1], sumGrades[2], sumGrades[3]);
      ImGui::PopTextWrapPos();
      const auto nextAction = [](float width) {
        const float right = ImGui::GetWindowPos().x + ImGui::GetContentRegionMax().x;
        if (right - ImGui::GetItemRectMax().x >= width + ImGui::GetStyle().ItemSpacing.x) ImGui::SameLine();
      };
      bool haveAction = false;
      if (homeSupported) {
        const char* label = TR("Auto-block recommended");
        if (TintButton(label, kBad, FitWidth(ImGui::GetFontSize() * 15.f, {label}))) {
          const uint16_t next =
              lh::doorman_channels::PickRecommendedMaskFromDiag(diagSum, allowedMask, std::max(minCh, 6));
          if (next == allowedMask) {
            Toast(TR("Already matches the recommendation"), false, 4);
          } else {
            const int nAllowed = lh::doorman_channels::Popcount16(next);
            setAllowedMask(next, lh::i18n::Fmt(TR("Applied diagnostic recommendation (%d/%d allowed, %d blocked)"),
                                              nAllowed, kHops, kHops - nAllowed));
          }
        }
        haveAction = true;
      }
      const char* copyLabel = TR("Copy summary");
      const float copyWidth = FitWidth(ImGui::GetFontSize() * 9.f, {copyLabel});
      if (haveAction) nextAction(copyWidth);
      if (BigButton(copyLabel, copyWidth)) {
        std::string report;
        char hdr[160];
        std::snprintf(hdr, sizeof hdr, "Doorman channel diagnostics (%s, %ds, %d RF passes, %ds tracking)\n",
                      ShortSerial(d.serial).c_str(), sessSec, d.diag.rfPasses, d.diag.lossTicks);
        report += hdr;
        for (int k = 0; k < kHops; ++k) {
          const int freq = d.hopChannel[k] ? 2400 + d.hopChannel[k] : lh::doorman_channels::HopFreqMHz(k);
          const auto& s = diagSum[size_t(k)];
          const auto& rf = diagRf[size_t(k)];
          char line[192];
          std::snprintf(line, sizeof line,
                        "%d MHz (%s): %s score=%d | RF %s | loss avg %.1f%% peak %d%% (%u) | auto-drop %ux (%us) | %s\n",
                        freq, lh::doorman_channels::WiFiChannelHint(k),
                        s.valid ? lh::doorman_channels::CongestionWord(s.grade) : "NoData", s.score,
                        rf.valid ? lh::doorman_channels::CongestionWord(rf.grade) : "-",
                        d.diag.lossAvg[size_t(k)], int(d.diag.lossPeak[size_t(k)]), unsigned(d.diag.lossCount[size_t(k)]),
                        unsigned(d.diag.autoDropCount[size_t(k)]), unsigned(d.diag.autoDropSec[size_t(k)]),
                        ((allowedMask >> k) & 1) ? "allowed" : "blocked");
          report += line;
        }
        ImGui::SetClipboardText(report.c_str());
        Toast(TR("Diagnostic summary copied to clipboard"), false, 3);
      }
      const char* sortLabel = diagSortWorst_ ? TR("Sort: Worst first") : TR("Sort: By MHz");
      const float sortWidth = FitWidth(ImGui::GetFontSize() * 10.f, {sortLabel});
      nextAction(sortWidth);
      if (BigButton(sortLabel, sortWidth)) {
        diagSortWorst_ = !diagSortWorst_;
      }
      const char* clearLabel = TR("Clear summary");
      const float clearWidth = FitWidth(ImGui::GetFontSize() * 9.f, {clearLabel});
      nextAction(clearWidth);
      if (BigButton(clearLabel, clearWidth)) Current()->ClearChannelDiag();

      std::array<int, kHops> order{};
      for (int k = 0; k < kHops; ++k) order[size_t(k)] = k;
      if (diagSortWorst_) {
        std::sort(order.begin(), order.end(), [&](int a, int b) {
          const auto& sa = diagSum[size_t(a)];
          const auto& sb = diagSum[size_t(b)];
          if (sa.valid != sb.valid) return sa.valid;
          if (sa.score != sb.score) return sa.score > sb.score;
          return a < b;
        });
      }

      const float fs = ImGui::GetFontSize();
      const auto& tableStyle = ImGui::GetStyle();
      float rfWidth = ImGui::CalcTextSize(TR("RF congestion")).x;
      float lossWidth = ImGui::CalcTextSize(TR("Real loss")).x;
      const float verdictWidth = std::max({fs * 10.5f, ImGui::CalcTextSize(TR("Verdict")).x,
                                           ImGui::CalcTextSize(TR("Clean (keep)")).x,
                                           ImGui::CalcTextSize(TR("Fair (keep)")).x,
                                           ImGui::CalcTextSize(TR("Busy (block)")).x,
                                           ImGui::CalcTextSize(TR("Crowded (block)")).x});
      const float actionColumnWidth = std::max({fs * 5.2f, ImGui::CalcTextSize(TR("Action")).x,
                                               ImGui::CalcTextSize(TR("Block")).x + tableStyle.FramePadding.x * 2,
                                               ImGui::CalcTextSize(TR("Allow")).x + tableStyle.FramePadding.x * 2});
      const float channelWidth = std::max(fs * 6.2f, ImGui::CalcTextSize(TR("Channel")).x);
      const float wifiWidth = std::max(fs * 4.8f, ImGui::CalcTextSize(TR("Wi-Fi")).x);
      float dropsWidth = std::max(fs * 8.5f, ImGui::CalcTextSize(TR("Auto-drops")).x);
      struct RowLabels { std::string rf, loss, drops; };
      std::array<RowLabels, kHops> rowLabels;
      for (size_t k = 0; k < rowLabels.size(); ++k) {
        auto& labels = rowLabels[k];
        const auto& rf = diagRf[k];
        if (rf.valid)
          labels.rf = lh::i18n::Fmt(TR("%s (%d/%d dBm, %d%%)"), gradeWord(rf.grade), rf.peakDbm, rf.avgDbm, rf.busyPct);
        if (d.diag.lossCount[k])
          labels.loss = lh::i18n::Fmt(TR("avg %.1f%%, peak %d%%"), d.diag.lossAvg[k], int(d.diag.lossPeak[k]));
        const unsigned count = d.diag.autoDropCount[k], seconds = d.diag.autoDropSec[k];
        if (count) labels.drops = lh::i18n::Fmt(TR("%ux (%u s)"), count, seconds);
        else if (seconds) labels.drops = lh::i18n::Fmt(TR("(%u s paused)"), seconds);
        rfWidth = std::max(rfWidth, ImGui::CalcTextSize(labels.rf.c_str()).x);
        lossWidth = std::max(lossWidth, ImGui::CalcTextSize(labels.loss.c_str()).x);
        dropsWidth = std::max(dropsWidth, ImGui::CalcTextSize(labels.drops.c_str()).x);
      }
      const float tableWidth = channelWidth + wifiWidth + rfWidth + lossWidth + dropsWidth + verdictWidth +
                               actionColumnWidth + tableStyle.CellPadding.x * 14;
      const float scrollbarHeight = tableWidth > ImGui::GetContentRegionAvail().x ? tableStyle.ScrollbarSize : 0;
      const float tableHeight = (ImGui::GetTextLineHeight() + tableStyle.CellPadding.y * 2) * (kHops + 1) + scrollbarHeight;
      if (ImGui::BeginTable("diag_summary", 7,
                            ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerH | ImGuiTableFlags_ScrollX,
                            ImVec2(0, tableHeight), tableWidth)) {
        ImGui::TableSetupColumn(TR("Channel"), ImGuiTableColumnFlags_WidthFixed, channelWidth);
        ImGui::TableSetupColumn(TR("Wi-Fi"), ImGuiTableColumnFlags_WidthFixed, wifiWidth);
        ImGui::TableSetupColumn(TR("RF congestion"), ImGuiTableColumnFlags_WidthFixed, rfWidth);
        ImGui::TableSetupColumn(TR("Real loss"), ImGuiTableColumnFlags_WidthFixed, lossWidth);
        ImGui::TableSetupColumn(TR("Auto-drops"), ImGuiTableColumnFlags_WidthFixed, dropsWidth);
        ImGui::TableSetupColumn(TR("Verdict"), ImGuiTableColumnFlags_WidthFixed, verdictWidth);
        ImGui::TableSetupColumn(TR("Action"), ImGuiTableColumnFlags_WidthFixed, actionColumnWidth);
        ImGui::TableHeadersRow();
        for (int k : order) {
          ImGui::PushID(k);
          const int freq = d.hopChannel[k] ? 2400 + d.hopChannel[k] : lh::doorman_channels::HopFreqMHz(k);
          const bool allowed = ((allowedMask >> k) & 1) != 0;
          const auto& s = diagSum[size_t(k)];
          const auto& rf = diagRf[size_t(k)];
          const auto& labels = rowLabels[size_t(k)];
          ImGui::TableNextRow();
          ImGui::TableNextColumn();
          ImGui::TextColored(allowed ? ImGui::GetStyleColorVec4(ImGuiCol_Text) : kBad, TR("%d MHz"), freq);
          ImGui::TableNextColumn();
          ImGui::TextDisabled("%s", lh::doorman_channels::WiFiChannelHint(k));
          ImGui::TableNextColumn();
          if (labels.rf.empty()) ImGui::TextDisabled("-");
          else ImGui::TextColored(gradeColor(rf.grade), "%s", labels.rf.c_str());
          ImGui::TableNextColumn();
          if (labels.loss.empty()) ImGui::TextDisabled("-");
          else ImGui::TextColored(LossColor(d.diag.lossAvg[size_t(k)]), "%s", labels.loss.c_str());
          ImGui::TableNextColumn();
          if (labels.drops.empty()) ImGui::TextDisabled("-");
          else ImGui::TextColored(kWarn, "%s", labels.drops.c_str());
          ImGui::TableNextColumn();
          if (!s.valid) {
            ImGui::TextDisabled(TR("No data"));
          } else {
            const char* verdict = s.grade == 0 ? TR("Clean (keep)")
                                : s.grade == 1 ? TR("Fair (keep)")
                                : s.grade == 2 ? TR("Busy (block)")
                                               : TR("Crowded (block)");
            ImGui::TextColored(gradeColor(s.grade), "%s", verdict);
          }
          ImGui::TableNextColumn();
          ImGui::BeginDisabled(!homeSupported);
          if (ImGui::SmallButton(allowed ? TR("Block") : TR("Allow"))) {
            const uint16_t next = allowed ? uint16_t(allowedMask & ~(1u << k)) : uint16_t(allowedMask | (1u << k));
            char note[256];
            std::snprintf(note, sizeof note, TR("%s %d MHz (%d/%d allowed)"), allowed ? TR("Blocked") : TR("Allowed"), freq,
                          lh::doorman_channels::Popcount16(next), kHops);
            setAllowedMask(next, note);
          }
          ImGui::EndDisabled();
          ImGui::PopID();
        }
        ImGui::EndTable();
      }
    }
  }

  // Four-way split (driver side, saved in settings.json): for receivers with 4+ radios side by side.
  ImGui::Spacing();
  ImGui::SeparatorText(TR("Several dongles side by side"));
  if (ImGui::Checkbox(TR("Split channels four ways (4 channels each instead of 3 shared blocks)"), &channelPolicy_.fourWaySplit))
    ApplyChannelPolicy(channelPolicy_.fourWaySplit ? TR("Four-way channel split on") : TR("Three-way channel split restored"));
  if (ImGui::IsItemHovered(ImGuiHoveredFlags_ForTooltip))
    ImGui::SetTooltip("%s", TR("For a receiver with 4 or more radios carrying devices (NekoVR and similar). Each radio gets 4 "
                               "channels of its own, but has no spare to drop when Wi-Fi hits one. Needs dongle firmware 0x003A; "
                               "older dongles keep all 16 channels until updated."));
  if (channelPolicy_.fourWaySplit && d.firmware > 0 && d.firmware < 0x003A)
    ImGui::TextColored(kOff, TR("Firmware 0x%04X can't take a 4-channel share: update it in the openhouse installer"), d.firmware);
  if (channelPolicy_.fourWaySplit) {
    bool blocked = channelPolicy_.globalBlacklist != 0;
    for (const auto& [serial, rule] : channelPolicy_.dongles)
      // Any whitelist pins that dongle to its own mask (even all 16), so it overlaps the others.
      blocked |= rule.mode == lh::DoormanChannelPolicy::Mode::Whitelist ||
                 (rule.mode == lh::DoormanChannelPolicy::Mode::Blacklist && rule.mask != 0);
    if (blocked) {
      ImGui::TextColored(kWarn, TR("Blocked channels make the radios share again"));
      ImGui::SameLine();
      // Clears every dongle's rule, including unplugged ones that have no page of their own.
      if (ImGui::Button(TR("Allow all channels on every dongle"))) {
        channelPolicy_.globalBlacklist = 0;
        channelPolicy_.dongles.clear();
        ApplyChannelPolicy(TR("Allowed all 16 channels on every dongle"));
      }
    }
  }

  // Firmware adaptive-hopping threshold tuning (cmd 0x30, fw 0x0034+, RAM-only, no reflashing needed after fw 0x0034)
  ImGui::Spacing();
  ImGui::SeparatorText(TR("Firmware adaptive-hopping thresholds"));
  if (!tuningSupported && d.firmware > 0) {
    ImGui::TextColored(kOff, TR("Firmware 0x%04X has fixed thresholds: update it to tune them"),
                       d.firmware);
  }
  {
    auto& tu = channelPolicy_.tuning;
    const bool locked = tu.lockManual;
    ImGui::BeginDisabled(!tuningSupported);
    if (ImGui::Checkbox(TR("Lock allowed channels (pause firmware auto-drop)"), &tu.lockManual)) {
      ApplyChannelPolicy(tu.lockManual ? TR("Locked allowed channels (auto-drop paused)") : TR("Firmware auto-drop resumed"));
    }

    ImGui::BeginDisabled(locked);
    if (ImGui::Checkbox(TR("Use clean-channel baseline (25th percentile instead of median)"), &tu.lowerQuartile)) {
      ApplyChannelPolicy(tu.lowerQuartile ? TR("Clean-channel 25th-pct baseline enabled") : TR("Median baseline restored"));
    }

    const float sliderW = std::min(ImGui::GetContentRegionAvail().x * 0.45f, ImGui::GetFontSize() * 18.f);
    ImGui::SetNextItemWidth(sliderW);
    int bad = int(tu.badPct);
    if (ImGui::SliderInt(TR("Drop threshold (+% above baseline)"), &bad, 2, 25, "+%d%%")) tu.badPct = uint8_t(bad);
    if (ImGui::IsItemDeactivatedAfterEdit()) {
      char note[256];
      std::snprintf(note, sizeof note, TR("Drop threshold set to +%d%%"), int(tu.badPct));
      ApplyChannelPolicy(note);
    }

    ImGui::SetNextItemWidth(sliderW);
    // Slider uses 2 -> 0 ("Default"), 3..16 -> explicit minimum active channels
    int sliderMin = tu.minOn == 0 ? 2 : int(tu.minOn);
    const char* minFmt = sliderMin <= 2 ? TR("Default (8 / 4)") : TR("%d channels");
    if (ImGui::SliderInt(TR("Minimum active channels"), &sliderMin, 2, kHops, minFmt))
      tu.minOn = sliderMin <= 2 ? 0 : uint8_t(sliderMin);
    if (ImGui::IsItemDeactivatedAfterEdit()) {
      ApplyChannelPolicy(tu.minOn == 0 ? std::string(TR("Min active channels reset to firmware default"))
                                      : lh::i18n::Fmt(TR("Min active channels set to %d"), int(tu.minOn)));
    }

    ImGui::SetNextItemWidth(sliderW);
    int ev = int(tu.everywherePct);
    if (ImGui::SliderInt(TR("All-band loss cutoff (occlusion guard)"), &ev, 10, 50, "%d%%")) tu.everywherePct = uint8_t(ev);
    if (ImGui::IsItemDeactivatedAfterEdit()) {
      ApplyChannelPolicy(lh::i18n::Fmt(TR("All-band cutoff set to %d%%"), int(tu.everywherePct)));
    }
    ImGui::EndDisabled();

    const bool showReset = tu != lh::DoormanChannelPolicy::HopTuning{};
    if (showReset) {
      if (ImGui::SmallButton(TR("Reset thresholds"))) {
        tu = {};
        ApplyChannelPolicy(TR("Reset firmware hop thresholds to defaults"));
      }
    }
    if (d.haveHopTuning) {
      if (showReset) ImGui::SameLine();
      char minActive[16];
      if (d.hopTuning.minOn == 0) std::snprintf(minActive, sizeof minActive, "auto");
      else std::snprintf(minActive, sizeof minActive, "%u", unsigned(d.hopTuning.minOn));
      ImGui::TextDisabled(TR("Active on dongle: +%u%%, min %s, cutoff %u%%%s%s"), unsigned(d.hopTuning.badPct),
                          minActive, unsigned(d.hopTuning.everywherePct),
                          d.hopTuning.lowerQuartile ? NOTR(", 25th-pct") : "", d.hopTuning.lockManual ? NOTR(", locked") : "");
    }
    ImGui::EndDisabled();
  }

  // Low latency (fw 0x0051+): on, with answers being lost the radios drop late frames
  // instead of resending a backlog, and never send big answers.
  if (d.haveLatency) {
    ImGui::Spacing();
    bool tolerate = d.lowLatency;
    if (ImGui::Checkbox(TR("Tolerate packet unreliability (low latency with potentially missed packets)"), &tolerate))
      if (const auto dongle = Current())
        dongle->SetLowLatency(tolerate, [this](bool ok, const std::string& msg) { Post(ok ? msg : lh::i18n::Fmt(TR("Failed: %s"), msg.c_str()), ok); });
    int old = 0;
    for (int k = 0; k < d.slotCount && k < kSlots; ++k)
      if (d.slots[k].active && d.latencyRadio[k] == 0xFF) ++old;
    if (old) ImGui::TextColored(kWarn, TR("%d device(s) need a radio update for this"), old);
  }

  // 2.4 GHz dongle RF congestion scanner & one-click clean channel selection
  ImGui::Spacing();
  ImGui::SeparatorText(TR("2.4 GHz RF congestion (dongle scanner)"));
  ImGui::BeginDisabled(scanning || diagRunning);
  const char* scanLabel = TR("Scan RF");
  const float scanWidth = FitWidth(ImGui::GetFontSize() * 8.f, {scanLabel});
  if (BigButton(scanLabel, scanWidth)) Current()->Scan(Report(TR("Scan")), 1);
  const char* deepScanLabel = TR("Deep RF scan (12x)");
  const float deepScanWidth = FitWidth(ImGui::GetFontSize() * 12.f, {deepScanLabel});
  if (ImGui::GetContentRegionMax().x - (ImGui::GetItemRectMax().x - ImGui::GetWindowPos().x) >=
      deepScanWidth + ImGui::GetStyle().ItemSpacing.x)
    ImGui::SameLine();
  if (BigButton(deepScanLabel, deepScanWidth)) Current()->Scan(Report(TR("Deep RF scan")), 12);
  ImGui::EndDisabled();
  if (haveRf && homeSupported) {
    const char* autoPickLabel = TR("Auto-pick cleanest");
    const float autoPickWidth = FitWidth(ImGui::GetFontSize() * 12.f, {autoPickLabel});
    if (ImGui::GetContentRegionMax().x - (ImGui::GetItemRectMax().x - ImGui::GetWindowPos().x) >=
        autoPickWidth + ImGui::GetStyle().ItemSpacing.x)
      ImGui::SameLine();
    ImGui::BeginDisabled(channelPolicy_.fourWaySplit);
    if (TintButton(autoPickLabel, kGood, autoPickWidth)) {
      const uint16_t picked = lh::doorman_channels::PickCleanChannelsFromRf(hopRf, std::max(minCh, 6));
      const int nPicked = lh::doorman_channels::Popcount16(picked);
      setAllowedMask(picked, lh::i18n::Fmt(TR("Picked %d cleanest channels from RF scan (%d blocked)"), nPicked, kHops - nPicked));
    }
    ImGui::EndDisabled();
    if (channelPolicy_.fourWaySplit && ImGui::IsItemHovered(ImGuiHoveredFlags_ForTooltip | ImGuiHoveredFlags_AllowWhenDisabled))
      ImGui::SetTooltip("%s", TR("Off while 'Split channels four ways' is on: blocking channels makes the radios share again"));
  }

  if (scanning) {
    ImGui::TextColored(kInfo, TR("Scanning 2.4 GHz: pass %d / %d..."), d.scanProgress, d.scanTotal);
  } else if (d.scan.empty()) {
    ImGui::TextDisabled(TR("Not scanned yet"));
  } else {
    const auto scanStatus = lh::i18n::Fmt(TR("Scanned %.0f s ago  |  Clean %d, Fair %d, Busy %d, Crowded %d"),
                                         Now() - d.scanTime, gradeCount[0], gradeCount[1], gradeCount[2], gradeCount[3]);
    ImGui::TextDisabled("%s", scanStatus.c_str());
  }

  // One band chart: peak (and average, after several passes) per 1 MHz, the Wi-Fi channels, Doorman's hop channels.
  // other: the second antenna's scan (a dongle with an antenna switch), for the tooltip.
  const auto bandChart = [&](const char* id, const std::vector<uint8_t>& peak, const std::vector<uint8_t>& avgs,
                             const std::vector<uint8_t>& busy, float w, const DongleState::AntennaScan* other, const char* otherName) {
    const float h = ImGui::GetFontSize() * 9.5f;
    const ImVec2 p = ImGui::GetCursorScreenPos();
    ImDrawList* dl = ImGui::GetWindowDrawList();
    dl->AddRectFilled(p, ImVec2(p.x + w, p.y + h), U32(ImVec4(0.06f, 0.07f, 0.09f, 1)), 4);
    const int n = int(peak.size());
    const float bw = w / n, label = ImGui::GetTextLineHeight() * 1.4f;
    const float base = p.y + h - label;
    const float plotH = std::max(10.f, base - (p.y + 4));
    const bool narrow = w < ImGui::GetFontSize() * 40;   // half width: the two antennas side by side

    // Standard Wi-Fi 1 / 6 / 11 reference regions (20 MHz around 2412 / 2437 / 2462 MHz)
    for (int wch : {12, 37, 62}) {
      const float x0 = p.x + (wch - 10) * bw, x1 = p.x + (wch + 10) * bw;
      dl->AddRectFilled(ImVec2(x0, p.y + 2), ImVec2(x1, base), U32(kAccent, 0.06f));
      char t[256];
      std::snprintf(t, sizeof t, TR("Wi-Fi %d"), wch == 12 ? 1 : wch == 37 ? 6 : 11);
      dl->AddText(ImVec2(x0 + 4, p.y + 4), U32(kAccent, 0.55f), t);
    }

    // Peak RSSI (translucent) + Average RSSI (solid foreground) per 1 MHz bin
    for (int i = 0; i < n; ++i) {
      if (peak[size_t(i)] == 0xFF) continue;
      const float peakDbm = -float(peak[size_t(i)]);
      const float peakFrac = std::clamp((peakDbm + 100.f) / 60.f, 0.f, 1.f);
      const ImVec4 pc = peakDbm > -60 ? kBad : peakDbm > -75 ? kWarn : kGood;
      const float x0 = p.x + i * bw + (narrow ? 0.5f : 1.f), x1 = p.x + (i + 1) * bw - (narrow ? 0.5f : 1.f);
      if (d.scanPeakHold && size_t(i) < avgs.size() && avgs[size_t(i)] != 0xFF) {
        dl->AddRectFilled(ImVec2(x0, base - std::max(2.f, peakFrac * plotH)), ImVec2(x1, base), U32(pc, 0.35f));
        const float avgDbm = -float(avgs[size_t(i)]);
        const float avgFrac = std::clamp((avgDbm + 100.f) / 60.f, 0.f, 1.f);
        const ImVec4 ac = avgDbm > -60 ? kBad : avgDbm > -75 ? kWarn : kGood;
        dl->AddRectFilled(ImVec2(x0, base - std::max(2.f, avgFrac * plotH)), ImVec2(x1, base), U32(ac, 0.90f));
      } else {
        dl->AddRectFilled(ImVec2(x0, base - std::max(2.f, peakFrac * plotH)), ImVec2(x1, base), U32(pc, 0.85f));
      }
    }

    // Bottom markers for Doorman's 16 hop channels
    for (int k = 0; k < kHops; ++k) {
      const int ch = d.hopChannel[k] ? int(d.hopChannel[k]) : (4 + 5 * k);
      if (ch >= n) continue;
      const bool allowed = (allowedMask >> k) & 1;
      const bool on = (d.channelMask >> k) & 1;
      const ImVec4 tc = !allowed ? kBad : on ? kInfo : kOff;
      const float x = p.x + (ch + 0.5f) * bw;
      dl->AddTriangleFilled(ImVec2(x, base + 2), ImVec2(x - 4, base + 9), ImVec2(x + 4, base + 9), U32(tc));
    }
    for (int mhz = 0; mhz <= 80; mhz += narrow ? 20 : 10) {
      char t[8];
      std::snprintf(t, sizeof t, "%d", 2400 + mhz);
      const float x = p.x + mhz * bw;
      if (x + ImGui::CalcTextSize(t).x > p.x + w) continue;   // past the chart's end (the one beside it starts there)
      dl->AddText(ImVec2(x, base + 10), U32(kOff), t);
    }

    ImGui::PushID(id);
    ImGui::Dummy(ImVec2(w, h + ImGui::GetTextLineHeight()));
    ImGui::PopID();
    if (ImGui::IsItemHovered()) {
      const float mx = ImGui::GetIO().MousePos.x - p.x;
      const int idx = std::clamp(int(mx / bw), 0, n - 1);
      std::string tip = std::to_string(2400 + idx) + " MHz";
      if (peak[size_t(idx)] != 0xFF) {
        char buf[256];
        if (d.scanPeakHold && size_t(idx) < avgs.size() && avgs[size_t(idx)] != 0xFF) {
          const int bp = size_t(idx) < busy.size() ? int(busy[size_t(idx)]) : 0;
          std::snprintf(buf, sizeof buf, TR("\nPeak: -%d dBm  |  Avg: -%d dBm  |  Busy: %d%%"),
                        int(peak[size_t(idx)]), int(avgs[size_t(idx)]), bp);
        } else {
          std::snprintf(buf, sizeof buf, TR("\nRF noise: -%d dBm"), int(peak[size_t(idx)]));
        }
        tip += buf;
      }
      if (other && size_t(idx) < other->peak.size() && other->peak[size_t(idx)] != 0xFF) {
        const bool useAvg = d.scanPeakHold && size_t(idx) < other->avg.size() && other->avg[size_t(idx)] != 0xFF;
        tip += lh::i18n::Fmt(useAvg ? TR("\n%s: -%d dBm average") : TR("\n%s: -%d dBm"), otherName,
                             int(useAvg ? other->avg[size_t(idx)] : other->peak[size_t(idx)]));
      }
      ImGui::SetTooltip("%s", tip.c_str());
    }
  };

  // A dongle with an antenna switch scans on both antennas: the two side by side (the grades above take the worse).
  const bool twoScans = d.haveAntenna && !d.scanAnt[0].peak.empty() && !d.scanAnt[1].peak.empty();
  if (twoScans) {
    const float gap = ImGui::GetStyle().ItemSpacing.x;
    const float half = (ImGui::GetContentRegionAvail().x - gap) / 2;
    for (int k = 0; k < 2; ++k) {
      if (k) ImGui::SameLine(0, gap);
      ImGui::BeginGroup();
      ImGui::TextColored(AntennaColor(k), "%s", AntennaName(k));
      const auto& sc = d.scanAnt[size_t(k)];
      bandChart(k ? "##bandB" : "##bandA", sc.peak, sc.avg, sc.busyPct, half, &d.scanAnt[size_t(1 - k)], AntennaName(1 - k));
      ImGui::EndGroup();
    }
  } else if (!d.scan.empty()) {
    bandChart("##band", d.scan, d.scanAvg, d.scanBusyPct, ImGui::GetContentRegionAvail().x, nullptr, nullptr);
  }
  if (!d.scan.empty())
    ImGui::TextDisabled("%s", d.scanPeakHold
                                  ? TR("Solid: average, faded: peak")
                                  : TR("Blue: on, grey: paused, red: blocked"));
  if (twoScans) ImGui::TextDisabled("%s", TR("Channel grades use the busier antenna"));
}

// ---- Repeater (firmware that answers cmd 0x3F) ----
// A repeater is a second dongle that listens to the main's devices from elsewhere in the room and hands
// the main the answers it missed. The page is one scene in every state: the dongle strip, the link map
// (the main, its two repeater sockets, the devices between them) and an action row. State is drawn as
// shape and colour; the numbers are in tooltips. Repeater ids 0 and 1 are shown as R1 and R2.

namespace {
using lh::ui::Icon;

constexpr double kLossScale = 30;   // loss bars: 0 to 30 %
const ImVec4 kText{0.92f, 0.94f, 0.97f, 1};
const ImVec4 kMuted{0.62f, 0.64f, 0.68f, 1};
const ImVec4 kTrack{0.06f, 0.07f, 0.09f, 1};

std::shared_ptr<Dongle> FindByNetBase(const std::vector<std::shared_ptr<Dongle>>& all, uint32_t base, const std::string& not_serial) {
  for (const auto& o : all)
    if (o->Serial() != not_serial && o->Snapshot().netBase == base && base) return o;
  return nullptr;
}
std::shared_ptr<Dongle> FindBySerial(const std::vector<std::shared_ptr<Dongle>>& all, const std::string& serial) {
  for (const auto& o : all)
    if (o->Serial() == serial) return o;
  return nullptr;
}
std::string Short4(const std::string& s) { return ShortSerial(s).substr(0, 4); }


// The repeater ids a main has: in its mask, a repeater of it plugged in here, or one that answered in the last
// 10 minutes.
uint8_t KnownIds(const std::vector<std::shared_ptr<Dongle>>& all, const DongleState& m) {
  uint8_t ids = m.satMask;
  for (int k = 0; k < kMaxRepeaters; ++k)
    if (m.relaySats[k].msSinceSrep < 600000 && !(m.autoSeen >> k & 1)) ids |= uint8_t(1u << k);   // (one that joined on its own just goes)
  for (const auto& o : all) {
    const auto s = o->Snapshot();
    if (o->Serial() != m.serial && s.haveRole && s.role == 1 && s.mainBase == m.netBase) ids |= uint8_t(1u << s.satId);
  }
  return ids;
}
// Most likely the spare and the main swapped: the dongle with the devices would become the repeater.
bool WrongWay(const DongleState& from, const DongleState& m) { return from.paired > 0 && m.paired == 0; }

// A repeater's own state, on USB (matches the dongle LED states in doorman/dongle-fw/src/main.c).
enum class Sat { Starting, Searching, Relaying, Standby, Weak, OffAtMain };
bool SatSynced(Sat s) { return s == Sat::Relaying || s == Sat::Standby || s == Sat::Weak; }
Sat SatState(const DongleState& d, const DongleState* main) {
  if (d.roleRunning != 1) return Sat::Starting;
  if (!d.satSynced || d.satState == 0) return Sat::Searching;
  if (main && !(main->satMask & (1u << d.satId))) return Sat::OffAtMain;
  if (d.satState == 3) return Sat::Weak;
  if (d.satState == 1) return Sat::Standby;
  return Sat::Relaying;
}
// LED status colors matching doorman/dongle-fw/src/main.c (RGB) and UI role colors (MAIN = blue, Repeater = yellow):
const ImVec4 kLedCyan   = ImVec4(0.18f, 0.88f, 0.92f, 1.f);   // main with no USB data (solid cyan)
const ImVec4 kLedPurple = ImVec4(0.75f, 0.45f, 1.00f, 1.f);   // searching (purple fade)

ImVec4 SatColor(Sat s) {
  switch (s) {
    case Sat::Relaying:
    case Sat::Standby: return kAccent;
    case Sat::Weak: return kBad;
    case Sat::Searching: return kLedPurple;
    case Sat::OffAtMain: return kInfo;
    case Sat::Starting: return kOff;
  }
  return kOff;
}
const char* SatWord(Sat s) {
  switch (s) {
    case Sat::Relaying: return TR("RELAYING");
    case Sat::Standby: return TR("STANDBY");
    case Sat::Weak: return TR("WEAK SIGNAL");
    case Sat::Searching: return TR("SEARCHING");
    case Sat::OffAtMain: return TR("OFF AT MAIN");
    case Sat::Starting: return TR("STARTING");
  }
  return TR("STARTING");
}

// ---- drawing primitives (sizes follow the font, like the rest of the app) ----

float Px() { return lh::ui::Scale(); }
float TitleHeight() {
  ImGui::PushFont(nullptr, lh::ui::kTitleSize);
  const float h = ImGui::GetTextLineHeight();
  ImGui::PopFont();
  return h;
}
ImVec2 TextSize(const char* t, float size = 0.f) {
  if (size) ImGui::PushFont(nullptr, size);
  const ImVec2 s = ImGui::CalcTextSize(t);
  if (size) ImGui::PopFont();
  return s;
}
void TextAt(ImDrawList* dl, ImVec2 p, const ImVec4& c, const char* t, float size = 0.f, float alpha = 1) {
  if (size) ImGui::PushFont(nullptr, size);
  dl->AddText(p, U32(c, alpha), t);
  if (size) ImGui::PopFont();
}
void TextCentered(ImDrawList* dl, ImVec2 c, const ImVec4& col, const char* t, float size = 0.f, float alpha = 1) {
  const ImVec2 s = TextSize(t, size);
  TextAt(dl, ImVec2(c.x - s.x / 2, c.y - s.y / 2), col, t, size, alpha);
}

// A tooltip for a drawn area (no item there).
void AreaTip(ImVec2 a, ImVec2 b, const std::string& text) {
  if (ImGui::IsWindowHovered() && !ImGui::IsAnyItemHovered() && ImGui::IsMouseHoveringRect(a, b)) ImGui::SetTooltip("%s", text.c_str());
}

// Signal bars centred on c, h high, on a dark pill so they read over a line.
void SignalPill(ImDrawList* dl, ImVec2 c, int rssi, float h) {
  const float total = h * (4 * 0.22f + 3 * 0.12f), padX = h * 0.3f, padY = h * 0.18f;
  const ImVec2 p(c.x - total / 2, c.y - h / 2);
  dl->AddRectFilled(ImVec2(p.x - padX, p.y - padY), ImVec2(p.x + total + padX, p.y + h + padY), U32(ImVec4(0.067f, 0.075f, 0.098f, 1)), h * 0.3f);
  DrawBars(dl, p, h, rssi);
}

enum class Stroke { Solid, Dashed, Dotted, Broken };
ImVec2 Lerp(ImVec2 a, ImVec2 b, float t) { return ImVec2(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t); }
ImVec2 Bez(ImVec2 a, ImVec2 b, ImVec2 c, ImVec2 d, float t) {
  const float u = 1 - t;
  return ImVec2(u * u * u * a.x + 3 * u * u * t * b.x + 3 * u * t * t * c.x + t * t * t * d.x,
                u * u * u * a.y + 3 * u * u * t * b.y + 3 * u * t * t * c.y + t * t * t * d.y);
}
// A link: a cubic curve (a line when the control points lie on it) in one of four styles.
void Curve(ImDrawList* dl, ImVec2 p0, ImVec2 p1, ImVec2 p2, ImVec2 p3, ImU32 col, float th, Stroke st) {
  constexpr int n = 40;
  ImVec2 pts[n + 1];
  float len[n + 1];
  len[0] = 0;
  for (int i = 0; i <= n; ++i) {
    pts[i] = Bez(p0, p1, p2, p3, float(i) / n);
    if (i) len[i] = len[i - 1] + std::hypot(pts[i].x - pts[i - 1].x, pts[i].y - pts[i - 1].y);
  }
  if (st == Stroke::Solid) { dl->AddPolyline(pts, n + 1, col, ImDrawFlags_None, th); return; }
  if (st == Stroke::Broken) {   // a gap in the middle, its ends marked
    constexpr int g0 = n * 2 / 5, g1 = n * 3 / 5;
    dl->AddPolyline(pts, g0 + 1, col, ImDrawFlags_None, th);
    dl->AddPolyline(pts + g1, n - g1 + 1, col, ImDrawFlags_None, th);
    const float s = th + 4 * Px();
    for (int e : {g0, g1}) dl->AddLine(ImVec2(pts[e].x - s * 0.4f, pts[e].y + s), ImVec2(pts[e].x + s * 0.4f, pts[e].y - s), col, th);
    return;
  }
  const auto at = [&](float dist) {
    int i = 1;
    while (i < n && len[i] < dist) ++i;
    const float seg = len[i] - len[i - 1];
    return Lerp(pts[i - 1], pts[i], seg > 0 ? (dist - len[i - 1]) / seg : 0);
  };
  const float px = Px();
  if (st == Stroke::Dotted) {
    for (float d = 0; d <= len[n]; d += 5 * px) dl->AddCircleFilled(at(d), std::max(th * 0.55f, 0.9f * px), col, 8);
    return;
  }
  for (float d = 0; d < len[n]; d += 11 * px) dl->AddLine(at(d), at(std::min(len[n], d + 6 * px)), col, th);
}
void Line(ImDrawList* dl, ImVec2 a, ImVec2 b, ImU32 col, float th, Stroke st) {
  Curve(dl, a, Lerp(a, b, 1.f / 3), Lerp(a, b, 2.f / 3), b, col, th, st);
}
void DashedRect(ImDrawList* dl, ImVec2 a, ImVec2 b, ImU32 col, float th) {
  a = ImVec2(a.x + th, a.y + th);   // inside the box, like AddRect
  b = ImVec2(b.x - th, b.y - th);
  Line(dl, a, ImVec2(b.x, a.y), col, th, Stroke::Dashed);
  Line(dl, ImVec2(b.x, a.y), b, col, th, Stroke::Dashed);
  Line(dl, b, ImVec2(a.x, b.y), col, th, Stroke::Dashed);
  Line(dl, ImVec2(a.x, b.y), a, col, th, Stroke::Dashed);
}
// A radio link from a to b (level): coloured by its signal and 1 to 4 px thick (its bar count), its bars on a
// pill at pillX, and the dBm as a tooltip over the link, halfH above and below.
void SignalLink(ImDrawList* dl, ImVec2 a, ImVec2 b, int rssi, float pillX, float pillH, float halfH) {
  dl->AddLine(a, b, U32(RssiColor(rssi), 0.85f), float(std::max(1, Bars(rssi))) * Px());
  SignalPill(dl, ImVec2(pillX, a.y), rssi, pillH);
  char t[256];
  std::snprintf(t, sizeof t, TR("%d dBm"), rssi);
  AreaTip(ImVec2(a.x, a.y - halfH), ImVec2(b.x, b.y + halfH), t);
}

// A dot travelling along a link while frames go over it.
void Pulse(ImDrawList* dl, ImVec2 p0, ImVec2 p1, ImVec2 p2, ImVec2 p3, const ImVec4& col, double now, double speed = 0.8) {
  const float t = float(std::fmod(now * speed, 1.0));
  const ImVec2 c = Bez(p0, p1, p2, p3, t);
  dl->AddCircleFilled(c, 4.5f * Px(), U32(col, 0.25f), 12);
  dl->AddCircleFilled(c, 2.5f * Px(), U32(col), 12);
}
void PulseLine(ImDrawList* dl, ImVec2 a, ImVec2 b, const ImVec4& col, double now, double speed = 0.8) {
  Pulse(dl, a, Lerp(a, b, 1.f / 3), Lerp(a, b, 2.f / 3), b, col, now, speed);
}

// A card: the page's card colour with an edge.
void Card(ImDrawList* dl, ImVec2 a, ImVec2 b, const ImVec4& edge, float edgeAlpha = 0.55f, float th = 1) {
  const float r = ImGui::GetFontSize() * 0.5f;
  dl->AddRectFilled(a, b, U32(lh::ui::CardColor()), r);
  dl->AddRect(a, b, U32(edge, edgeAlpha), r, 0, th * Px());
}

// One pip per slot the dongle has: filled green = connected, filled grey = paired and off, hollow = empty.
int PipCount(const DongleState& d) { return std::clamp(d.slotCount, 1, kSlots); }
float SlotPips(ImDrawList* dl, ImVec2 left, float r, const DongleState& d, float alpha = 1) {
  for (int i = 0; i < PipCount(d); ++i) {
    const ImVec2 c(left.x + r + float(i) * r * 2.7f, left.y);
    const auto& s = d.slots[i];
    if (s.used) dl->AddCircleFilled(c, r, U32(s.active ? kGood : kOff, alpha), 12);
    else dl->AddCircle(c, r - 0.5f * Px(), U32(kOff, 0.6f * alpha), 12, Px());
  }
  return r * 2.7f * float(PipCount(d));
}

// A dongle's node, its parts stacked in the middle of [a, b]: icon, role word, serial, then the slot pips (pips)
// or a line of text (extra). absent: the dongle isn't plugged in (a dashed outline, that text for the serial).
void NodeCard(ImDrawList* dl, ImVec2 a, ImVec2 b, const ImVec4& c, const char* word, const std::string& id,
              const DongleState* pips = nullptr, const char* extra = nullptr, const char* absent = nullptr,
              Icon icon = Icon::Dongle) {
  const float fs = ImGui::GetFontSize(), lh = ImGui::GetTextLineHeight(), tlh = TitleHeight(), iconS = fs * 2.2f;
  const float cx = (a.x + b.x) / 2;
  const bool more = !absent && (pips || extra);
  const ImVec4 col = absent ? kOff : c;
  if (absent) DashedRect(dl, a, b, U32(kOff, 0.6f), Px());
  else Card(dl, a, b, c, 0.75f, 1.5f);
  float y = (a.y + b.y - iconS - fs * 0.3f - tlh - lh - (more ? fs * 0.6f + lh : 0)) / 2;
  lh::ui::DrawIcon(dl, icon, ImVec2(cx, y + iconS / 2), iconS, U32(col, absent ? 0.6f : 1));
  y += iconS + fs * 0.3f;
  // Smaller when the word is wider than the card (longer in some languages).
  const float wordW = TextSize(word, lh::ui::kTitleSize).x, room = (b.x - a.x) - fs;
  TextCentered(dl, ImVec2(cx, y + tlh / 2), col, word, wordW > room ? lh::ui::kTitleSize * room / wordW : lh::ui::kTitleSize);
  y += tlh;
  TextCentered(dl, ImVec2(cx, y + lh / 2), kMuted, absent ? absent : id.c_str());
  y += lh + fs * 0.6f + lh / 2;
  if (!more) return;
  const float r = fs * 0.22f;
  if (pips) SlotPips(dl, ImVec2(cx - r * 2.7f * float(PipCount(*pips)) / 2, y), r, *pips);
  else TextCentered(dl, ImVec2(cx, y), kText, extra);
}

// Three pips: how much of what was asked came back.
void HealthPips(ImDrawList* dl, ImVec2 left, float r, int n, const ImVec4& col, bool hollow) {
  for (int i = 0; i < 3; ++i) {
    const ImVec2 c(left.x + r + float(i) * r * 2.7f, left.y);
    if (!hollow && i < n) dl->AddCircleFilled(c, r, U32(col), 12);
    else dl->AddCircle(c, r - 0.5f * Px(), U32(col, hollow ? 0.8f : 0.35f), 12, Px());
  }
}
int AnswerPips(const DongleState::RelaySat& r) {
  if (r.asksPerSec < 0.5) return 3;
  const double f = r.srepsPerSec / r.asksPerSec;
  return f > 0.9 ? 3 : f > 0.5 ? 2 : 1;
}

// Diagonal lines over a rect, `step` apart.
void Hatch(ImDrawList* dl, ImVec2 a, ImVec2 b, ImU32 col, float step, float th) {
  const float h = b.y - a.y;
  dl->PushClipRect(a, b, true);
  for (float x = a.x - h; x < b.x; x += step) dl->AddLine(ImVec2(x, b.y), ImVec2(x + h, a.y), col, th);
  dl->PopClipRect();
}
// The "saved" fill: green stripes.
void SavedFill(ImDrawList* dl, ImVec2 a, ImVec2 b, float r, ImDrawFlags corners) {
  dl->AddRectFilled(a, b, U32(kGood, 0.28f), r, corners);
  Hatch(dl, a, b, U32(kGood, 0.85f), 4 * Px(), 1.5f * Px());
}

// Before and after on a 0 to 30 % scale: the whole coloured length is what the main misses alone; the
// striped green part is what the repeater saved; the solid part (coloured by loss) is still lost.
void LossBar(ImDrawList* dl, ImVec2 a, ImVec2 b, double own, double merged) {
  const float w = b.x - a.x, r = (b.y - a.y) * 0.3f, px = Px();
  dl->AddRectFilled(a, b, U32(kTrack), r);
  for (double t : {10.0, 20.0}) {   // scale ticks
    const float x = a.x + w * float(t / kLossScale);
    dl->AddLine(ImVec2(x, a.y + 1), ImVec2(x, b.y - 1), U32(kOff, 0.18f), px);
  }
  if (own < 0) return;
  merged = std::clamp(merged, 0.0, own);
  const auto X = [&](double v) { return a.x + w * float(std::clamp(v / kLossScale, 0.0, 1.0)); };
  const float xm = X(merged), xo = X(own);
  if (xo - xm > 0.5f) SavedFill(dl, ImVec2(xm, a.y), ImVec2(xo, b.y), r, ImDrawFlags_RoundCornersRight);
  if (merged > 0) dl->AddRectFilled(a, ImVec2(std::max(xm, a.x + 2 * px), b.y), U32(LossColor(merged), 0.95f), r, ImDrawFlags_RoundCornersLeft);
  if (own > kLossScale) {   // off the scale: a notch at the end
    const float h = b.y - a.y;
    dl->AddTriangleFilled(ImVec2(b.x - h * 0.6f, a.y), ImVec2(b.x, a.y + h / 2), ImVec2(b.x - h * 0.6f, b.y), U32(kText, 0.9f));
  }
}

// 0 to 100 %, one segment: green above 90 %, yellow above 60 %, red below.
void HeardBar(ImDrawList* dl, ImVec2 a, ImVec2 b, double frac) {
  const float r = (b.y - a.y) * 0.3f;
  dl->AddRectFilled(a, b, U32(kTrack), r);
  if (frac <= 0) return;
  const ImVec4 c = frac > 0.9 ? kGood : frac > 0.6 ? kWarn : kBad;
  dl->AddRectFilled(a, ImVec2(a.x + (b.x - a.x) * float(std::min(1.0, frac)), b.y), U32(c, 0.9f), r);
}

// A dongle's LED patterns (doorman/dongle-fw/src/main.c):
// - Relaying (sat == 2): solid yellow (matches Repeater UI color)
// - Standby (sat == 1): slow 2 s yellow fade
// - Weak (sat == 3): fast 0.5 s red fade
// - Searching (sat == 0): 1 s purple fade
// - Normal (main on PC): solid blue (matches MAIN UI color)
// - MainNoUsb (main, power only / no USB data): solid cyan
enum class Led { Relaying, Standby, Weak, Searching, Normal, MainNoUsb };
Led LedFor(const DongleState& d, Sat st) {
  if (d.satState == 2) return Led::Relaying;
  if (d.satState == 1) return Led::Standby;
  if (d.satState == 3) return Led::Weak;
  if (d.satState == 0) return Led::Searching;
  return st == Sat::Searching ? Led::Searching : Led::Relaying;
}
// The LED as it glows/fades now: a live dot, then one period of the pattern as a row of blocks with the moment
// now lit.
float LedGlyph(ImDrawList* dl, ImVec2 left, float h, Led led, double now, float alpha = 1) {
  const ImVec4 c = led == Led::Relaying || led == Led::Standby ? kAccent
                 : led == Led::Weak ? kBad
                 : led == Led::Searching ? kLedPurple
                 : led == Led::MainNoUsb ? kLedCyan
                 : kInfo;
  const double fadePeriod = led == Led::Standby ? 2.0
                          : led == Led::Searching ? 1.0
                          : led == Led::Weak ? 0.5
                          : 0.0;
  float level = 1.f;
  if (fadePeriod > 0.0) {
    const double t = std::fmod(now, fadePeriod), half = fadePeriod * 0.5;
    level = float((t < half ? t : fadePeriod - t) / half);
  }
  const float r = h * 0.3f;
  const ImVec2 dot(left.x + r, left.y);
  if (level > 0.05f) {
    dl->AddCircleFilled(dot, r * 1.7f, U32(c, 0.22f * level * alpha), 16);
    dl->AddCircleFilled(dot, r, U32(c, (0.25f + 0.75f * level) * alpha), 16);
  } else {
    dl->AddCircle(dot, r, U32(c, 0.5f * alpha), 16, Px());
  }
  const int n = 10;
  const double step = fadePeriod > 0.0 ? fadePeriod / double(n) : 0.1;
  const int cur = int(std::fmod(now, step * n) / step);
  const float bw = h * 0.24f, gap = h * 0.08f, x0 = left.x + r * 2 + h * 0.35f;
  for (int i = 0; i < n; ++i) {
    const ImVec2 a(x0 + float(i) * (bw + gap), left.y - h * 0.28f), b(a.x + bw, left.y + h * 0.28f);
    if (fadePeriod > 0.0) {
      const float f = i < n / 2 ? float(i + 1) / float(n / 2) : float(n - i) / float(n / 2);
      dl->AddRectFilled(a, b, U32(c, (i == cur ? 1.f : 0.2f + 0.55f * f) * alpha), 1);
    } else {
      dl->AddRectFilled(a, b, U32(c, (i == cur ? 1.f : 0.45f) * alpha), 1);
    }
  }
  return x0 + float(n) * (bw + gap) - left.x;
}

// Rings travelling out from the repeater toward the main while it searches.
void Radar(ImDrawList* dl, ImVec2 c, float radius, const ImVec4& col, double now) {
  constexpr float pi = std::numbers::pi_v<float>;
  for (int i = 0; i < 3; ++i) {
    const float t = float(std::fmod(now + i * 0.5, 1.5) / 1.5);
    lh::ui::Arc(dl, c, radius * (0.2f + 0.8f * t), pi * 0.8f, pi * 1.2f, U32(col, (1 - t) * 0.8f), 1.5f * Px());
  }
}

// Three dots lighting in turn: waiting for something.
void WaitDots(ImDrawList* dl, ImVec2 left, float r, const ImVec4& col, double now) {
  for (int i = 0; i < 3; ++i) {
    const float a = 0.25f + 0.75f * float(std::max(0.0, std::sin((now * 3 - i * 0.6) * 1.6)));
    dl->AddCircleFilled(ImVec2(left.x + r + float(i) * r * 3, left.y), r, U32(col, a), 12);
  }
}

// A row of its own that only waits (a read hasn't come yet).
void WaitRow(double now) {
  const ImVec2 p = ImGui::GetCursorScreenPos();
  WaitDots(ImGui::GetWindowDrawList(), ImVec2(p.x, p.y + ImGui::GetTextLineHeight() / 2), ImGui::GetFontSize() * 0.3f, kOff, now);
  ImGui::Dummy(ImVec2(ImGui::GetFontSize() * 3, ImGui::GetTextLineHeight()));
}

// The Update chip (firmware too old), its left edge at x, centred on cy.
void UpdateChip(ImDrawList* dl, float x, float cy) {
  const float fs = ImGui::GetFontSize(), lh = ImGui::GetTextLineHeight();
  const ImVec2 ca(x, cy - lh / 2 - fs * 0.2f), cb(x + ImGui::CalcTextSize(TR("Update")).x + fs, cy + lh / 2 + fs * 0.2f);
  dl->AddRectFilled(ca, cb, U32(kWarn, 0.18f), fs * 0.3f);
  dl->AddRect(ca, cb, U32(kWarn, 0.8f), fs * 0.3f, 0, Px());
  TextAt(dl, ImVec2(ca.x + fs * 0.5f, cy - lh / 2), kWarn, TR("Update"));
}

// "This dongle firmware has no ..." and the button to the Firmware page: true when clicked.
bool NeedsFirmware(const char* what) {
  ImGui::Spacing();
  ImGui::AlignTextToFramePadding();
  Dot(kWarn, 5, true);
  ImGui::TextColored(kWarn, TR("This dongle firmware has no %s."), what);
  ImGui::SameLine();
  return TintButton(TR("Open firmware page"), kAccent);
}

// An arrowhead at tip, pointing along (dx, dy).
void Arrowhead(ImDrawList* dl, ImVec2 tip, float dx, float dy, float size, ImU32 col) {
  const float l = std::hypot(dx, dy);
  if (l <= 0) return;
  dx /= l; dy /= l;
  dl->AddTriangleFilled(tip, ImVec2(tip.x - dx * size - dy * size * 0.6f, tip.y - dy * size + dx * size * 0.6f),
                        ImVec2(tip.x - dx * size + dy * size * 0.6f, tip.y - dy * size - dx * size * 0.6f), col);
}

// The A/B switch: a slider with I (on) and O (off). Returns true when clicked.
bool PowerSwitch(const char* id, bool on, const ImVec4& c) {
  const float fh = ImGui::GetFrameHeight(), h = fh * 0.78f, w = h * 2.1f, px = Px();
  const ImVec2 p = ImGui::GetCursorScreenPos();
  const bool clicked = ImGui::InvisibleButton(id, ImVec2(w, fh));
  const bool hover = ImGui::IsItemHovered(), held = ImGui::IsItemActive();
  if (hover) ImGui::SetMouseCursor(ImGuiMouseCursor_Hand);
  ImDrawList* dl = ImGui::GetWindowDrawList();
  const ImVec2 a(p.x, p.y + (fh - h) / 2), b(p.x + w, a.y + h);
  const float k = held ? 0.75f : hover ? 0.6f : 0.45f;
  dl->AddRectFilled(a, b, on ? U32(ImVec4(c.x * k, c.y * k, c.z * k, 1)) : U32(ImVec4(0.14f, 0.16f, 0.20f, 1)), h / 2);
  dl->AddRect(a, b, U32(on ? c : kOff, hover ? 0.9f : 0.6f), h / 2, 0, px);
  const float ks = h - 4 * px;
  const ImVec2 ka(on ? b.x - 2 * px - ks : a.x + 2 * px, a.y + 2 * px);
  dl->AddRectFilled(ka, ImVec2(ka.x + ks, ka.y + ks), U32(on ? kText : kOff), ks / 2);
  // I on the free side when on, O when off
  const float fx = on ? (a.x + ka.x) / 2 : (ka.x + ks + b.x) / 2, cy = (a.y + b.y) / 2;
  if (on) dl->AddLine(ImVec2(fx, cy - h * 0.22f), ImVec2(fx, cy + h * 0.22f), U32(kText), 1.5f * px);
  else dl->AddCircle(ImVec2(fx, cy), h * 0.2f, U32(kOff), 12, 1.5f * px);
  return clicked;
}

// A small tinted button that fits a text row.
bool SmallTint(const char* label, const ImVec4& c) {
  PushTint(c);
  const bool r = ImGui::Button(label);
  ImGui::PopStyleColor(3);
  return r;
}

// ---- info blocks: a (?) at a section header's right edge opens a card under it ----


// Extras for a section: header() draws widgets in a strip `width` wide left of the (?) (at: the strip's top
// left, one text line high); body() draws under the info text, inside the info block.
struct SectionExtra {
  float width = 0;
  std::function<void(ImVec2 at)> header;
  std::function<void()> body;
};

// A section header: the label in capitals, a rule, (?) at the right (and an x to close when close is
// given); the info block opens under it.
void Section(const char* label, bool* close = nullptr, const SectionExtra* extra = nullptr) {
  ImGui::Spacing();
  ImDrawList* dl = ImGui::GetWindowDrawList();
  const float lh = ImGui::GetTextLineHeight(), w = ImGui::GetContentRegionAvail().x, fs = ImGui::GetFontSize();
  const ImVec2 p = ImGui::GetCursorScreenPos();
  const float tw = ImGui::CalcTextSize(label).x;
  dl->AddText(p, U32(kMuted), label);
  const float right = p.x + w - (close ? lh + fs * 0.6f : 0);
  const float strip = extra && extra->width > 0 ? extra->width + fs * 0.6f : 0;
  dl->AddLine(ImVec2(p.x + tw + fs * 0.6f, p.y + lh / 2), ImVec2(std::max(p.x + tw + fs * 0.6f, right - fs * 0.6f - strip), p.y + lh / 2),
              ImGui::GetColorU32(ImGuiCol_Separator), Px());
  ImGui::PushID(label);
  if (strip > 0 && extra->header) extra->header(ImVec2(right - strip, p.y));
  if (close) {
    ImGui::SetCursorScreenPos(ImVec2(p.x + w - lh, p.y));
    const ImVec2 c(p.x + w - lh / 2, p.y + lh / 2);
    *close = ImGui::InvisibleButton("close", ImVec2(lh, lh));
    const bool hover = ImGui::IsItemHovered();
    const float s = lh * 0.3f;
    const ImU32 col = hover ? IM_COL32(235, 240, 248, 255) : lh::ui::kMutedText;
    dl->AddLine(ImVec2(c.x - s, c.y - s), ImVec2(c.x + s, c.y + s), col, 1.5f * Px());
    dl->AddLine(ImVec2(c.x - s, c.y + s), ImVec2(c.x + s, c.y - s), col, 1.5f * Px());
  }
  ImGui::PopID();
  ImGui::SetCursorScreenPos(p);
  ImGui::Dummy(ImVec2(w, lh));
}


// Two dongles and an arrow between them: "this becomes a repeater of that", for the confirms.
void PairPicture(const ImVec4& lc, const char* lw, const std::string& lid, const ImVec4& rc, const char* rw, const std::string& rid,
                 const ImVec4& arrow) {
  ImDrawList* dl = ImGui::GetWindowDrawList();
  const float fs = ImGui::GetFontSize(), lh = ImGui::GetTextLineHeight(), px = Px();
  const ImVec2 p = ImGui::GetCursorScreenPos();
  const float bw = fs * 9, bh = lh * 2 + fs * 1.2f, gap = fs * 6;
  const auto box = [&](float x, const ImVec4& c, const char* word, const std::string& id) {
    const ImVec2 a(x, p.y), b(x + bw, p.y + bh);
    Card(dl, a, b, c, 0.7f);
    lh::ui::DrawIcon(dl, Icon::Dongle, ImVec2(a.x + fs * 1.3f, (a.y + b.y) / 2), lh * 1.5f, U32(c));
    TextAt(dl, ImVec2(a.x + fs * 2.4f, a.y + fs * 0.6f), c, word);
    TextAt(dl, ImVec2(a.x + fs * 2.4f, a.y + fs * 0.6f + lh), kText, id.c_str());
  };
  box(p.x, lc, lw, lid);
  box(p.x + bw + gap, rc, rw, rid);
  const float y = p.y + bh / 2, x0 = p.x + bw + fs * 0.6f, x1 = p.x + bw + gap - fs * 0.6f;
  dl->AddLine(ImVec2(x0, y), ImVec2(x1 - fs * 0.5f, y), U32(arrow), 3 * px);
  Arrowhead(dl, ImVec2(x1, y), 1, 0, fs * 0.7f, U32(arrow));
  ImGui::Dummy(ImVec2(bw * 2 + gap, bh));
}

}  // namespace

// ---- state kept across pages ----

// The A/B and mode means, and the set-up's last step (the repeater left USB and answers).
void Ui::PollRepeaters(const std::vector<DongleState>& all, double now) {
  if (now - abLast_ >= 1.0) {   // the A/B: mean loss per device with a repeater on, and with none on
    abLast_ = now;
    for (const auto& m : all) {   // the Timing page's scoreboard: mean loss per device per mode in effect
      if (!m.haveTiming || m.modeNow < 0 || m.modeNow > 3 || (m.haveRole && m.role == 1)) continue;
      auto& mm = modeMeans_[m.serial];
      for (int i = 0; i < kSlots; ++i)
        if (m.slots[i].active && m.slots[i].lossPercent >= 0) { mm.sum[m.modeNow][i] += m.slots[i].lossPercent; mm.n[m.modeNow][i]++; }
    }
    for (const auto& m : all) {
      if (!m.haveRole || m.role != 0 || !m.extras) continue;
      auto& ab = abMeans_[m.serial];
      const int b = m.satMask ? 0 : 1;
      for (int i = 0; i < kSlots; ++i)
        if (m.slots[i].active && m.slots[i].lossPercent >= 0) { ab.sum[b][i] += m.slots[i].lossPercent; ab.n[b][i]++; }
    }
  }
  std::string made, mainSerial;
  int id = 0;
  bool fresh = false;
  {
    std::lock_guard lock(resultsMutex_);
    made = repeaterMade_; mainSerial = repeaterMadeMain_; id = repeaterMadeId_; fresh = madeFresh_;
    madeFresh_ = false;
  }
  if (fresh) { placementOpen_ = true; placeDoneAt_ = 0; }
  if (made.empty()) return;
  const bool onUsb = std::any_of(all.begin(), all.end(), [&](const DongleState& s) { return s.serial == made; });
  for (const auto& m : all)
    if (m.serial == mainSerial && !placeDoneAt_ && !onUsb &&
        SocketState(m.relaySats[id], m.satMask & (1u << id), true) == Sock::Live) {
      placeDoneAt_ = now;
      Toast(lh::i18n::Fmt(TR("%s on"), RName(id).c_str()), false, 3);
    }
  if (placeDoneAt_ && now - placeDoneAt_ > 10) {   // done: the tracker goes
    std::lock_guard lock(resultsMutex_);
    repeaterMade_.clear();
    placeDoneAt_ = 0;
  }
}

// The switch mask shown: the one just set until the dongle reports it (its reads are once a second).
uint8_t Ui::ShownMask(const DongleState& d) {
  const auto it = maskPending_.find(d.serial);
  if (it == maskPending_.end()) return d.satMask;
  if (now_ < it->second.second && d.satMask != it->second.first) return it->second.first;
  maskPending_.erase(it);
  return d.satMask;
}

bool Ui::SetUpFor(const std::string& serial) {
  std::lock_guard lock(resultsMutex_);
  return !repeaterMade_.empty() && (repeaterMade_ == serial || repeaterMadeMain_ == serial);
}

// ---- actions: the dongle's role, then the main's mask ----

void Ui::Link(const std::string& from, const std::string& main, int id) {   // opens the confirm
  linkFrom_ = from; linkTo_ = main; linkId_ = id; openLink_ = true;
}

void Ui::StartLink(const std::string& fromSerial, const std::string& mainSerial, int id) {
  const auto& all = manager_.Dongles();
  const auto from = FindBySerial(all, fromSerial), main = FindBySerial(all, mainSerial);
  if (!from || !main) { Toast(TR("Link failed: dongle unplugged"), true, 3); return; }
  const DongleState f = from->Snapshot(), m = main->Snapshot();
  if (id < 0 || KnownIds(all, m) & (1u << id) || WrongWay(f, m)) return;
  const uint32_t base = m.netBase;
  const uint8_t mask = uint8_t(m.satMask | 1u << id);
  from->SetRole(1, id, base, [this, main, mask, fromSerial, mainSerial, id](bool ok, const std::string& msg) {
    if (!ok) { Post("Link failed: " + msg, false); return; }
    main->SetRepeaters(mask, true, [this, fromSerial, mainSerial, id](bool ok2, const std::string& msg2) {
      if (!ok2) { Post("Link failed: " + msg2, false); return; }
      std::lock_guard lock(resultsMutex_);
      results_.push_back({RName(id) + " linked", true, 3});
      repeaterMade_ = fromSerial;
      repeaterMadeMain_ = mainSerial;
      repeaterMadeId_ = id;
      madeFresh_ = true;
    });
  });
}

void Ui::StartReturn(const std::string& serial) {
  const auto& all = manager_.Dongles();
  const auto rep = FindBySerial(all, serial);
  if (!rep) return;
  const DongleState d = rep->Snapshot();
  const auto main = FindByNetBase(all, d.mainBase, d.serial);
  const int id = d.satId;
  rep->SetRole(0, 0, 0, [this, main, id, serial](bool ok, const std::string& msg) {
    if (!ok) { Post("Return failed: " + msg, false); return; }
    {
      std::lock_guard lock(resultsMutex_);
      results_.push_back({TR("Back to normal"), true, 3});
      if (repeaterMade_ == serial) repeaterMade_.clear();
    }
    if (main) {
      const auto m = main->Snapshot();
      if (m.satMask & (1u << id))
        main->SetRepeaters(uint8_t(m.satMask & ~(1u << id)), true, [this](bool ok2, const std::string& msg2) {
          if (!ok2) Post("Switch failed: " + msg2, false);
        });
    }
  });
}

// ---- the page ----

constexpr uint8_t kTstDcdc = 0x10;    // DML_TST_DCDC

// Testing: the radios' DC/DC converter (fw 0x0058+), off again when the dongle restarts, with each device's loss
// beside it so a problem shows as it happens.
void Ui::Testing(const DongleState& d) {
  Title(TR("Testing"), Icon::Wrench);
  DongleStrip(d);
  if (!d.haveDcdc) { ImGui::TextDisabled(TR("Needs a dongle firmware update")); return; }
  bool on = (d.testFlags & kTstDcdc) != 0;
  if (ImGui::Checkbox(TR("Enable experimental power saving"), &on))
    if (const auto dongle = Current()) {
      const uint8_t flags = uint8_t(on ? d.testFlags | kTstDcdc : d.testFlags & ~kTstDcdc);
      dongle->SetTestFlags(flags, [this](bool ok, const std::string& msg) { Post(ok ? msg : lh::i18n::Fmt(TR("Failed: %s"), msg.c_str()), ok); });
    }
  ImGui::PushStyleColor(ImGuiCol_ChildBg, ImVec4(0.12f, 0.18f, 0.28f, 1));
  ImGui::BeginChild("dcdc-info", ImVec2(0, 0), ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY,
                    ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
  Dot(kInfo, 5);
  ImGui::TextColored(kInfo, "%s", TR("Experimental"));
  ImGui::PushTextWrapPos(0);
  ImGui::TextUnformatted(TR("Index controllers and VIVE Tracker 3.0s run their radio on a more efficient power converter. "
                            "In battery tests they lasted about 3 to 4 % longer."));
  ImGui::TextUnformatted(TR("The stock firmware never uses this converter, so the long-term effects are not known yet."));
  ImGui::TextColored(kWarn, "%s", TR("If a device stops responding, turn this off, then turn the device off and on again."));
  ImGui::TextDisabled("%s", TR("Off again when the dongle restarts."));
  ImGui::PopTextWrapPos();
  ImGui::EndChild();
  ImGui::PopStyleColor();
  double loss = 0;
  int n = 0;
  for (int k = 0; k < d.slotCount && k < kSlots; ++k)
    if (d.slots[k].active && d.slots[k].lossPercent >= 0) { loss += d.slots[k].lossPercent; ++n; }
  if (n) ImGui::TextColored(LossColor(loss / n), TR("Average loss: %.1f %%"), loss / n);
  else ImGui::TextDisabled(TR("No devices connected"));
  if (n && ImGui::BeginTable("testing", 3, ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerH | ImGuiTableFlags_SizingStretchProp)) {
    ImGui::TableSetupColumn(TR("Device"));
    ImGui::TableSetupColumn(TR("Loss"), ImGuiTableColumnFlags_WidthFixed, ImGui::GetFontSize() * 5);
    ImGui::TableSetupColumn(TR("Converter"), ImGuiTableColumnFlags_WidthFixed, ImGui::GetFontSize() * 8);
    ImGui::TableHeadersRow();
    for (int k = 0; k < d.slotCount && k < kSlots; ++k) {
      const auto& s = d.slots[k];
      if (!s.active) continue;
      ImGui::TableNextRow();
      ImGui::TableNextColumn();
      ImGui::TextUnformatted(DeviceLabel(s).c_str());
      ImGui::TableNextColumn();
      if (s.lossPercent >= 0) ImGui::TextColored(LossColor(s.lossPercent), "%.1f %%", s.lossPercent); else ImGui::TextDisabled("-");
      ImGui::TableNextColumn();
      const uint8_t got = d.testRadio[k];
      bool want = on;                                       // with this slot's own converter setting (0x4C)
      if (d.testDcdc[k] == 1) want = false;
      else if (d.testDcdc[k] == 2) want = true;
      if (got == 0xFF || d.testMask[k] == 0xFF) ImGui::TextColored(kWarn, TR("Needs update"));
      else if (!(d.testMask[k] & kTstDcdc)) ImGui::TextDisabled(TR("Not available"));
      else if (bool(got & kTstDcdc) != want) ImGui::TextDisabled(TR("Applying"));
      else if (want) ImGui::TextColored(kAccent, TR("Power saving"));
      else ImGui::TextDisabled(TR("Standard"));
    }
    ImGui::EndTable();
  }
}

void Ui::Repeater(const DongleState& d) {
  const ImVec2 titlePos = ImGui::GetCursorPos();
  const float availW = ImGui::GetContentRegionAvail().x;
  Title(TR("Repeater"), Icon::Repeater);
  const ImVec2 afterTitle = ImGui::GetCursorPos();
  {
    const char* label = TR("Placement and LED guide");
    const float bw = FitWidth(ImGui::GetFontSize() * 12, {label});
    const float fh = ImGui::GetFrameHeight(), tlh = TitleHeight();
    ImGui::SetCursorPos(ImVec2(titlePos.x + availW - bw, titlePos.y + std::max(0.f, (tlh - fh) / 2)));
    if (TintButton(label, placementOpen_ ? kInfo : kMuted, bw)) placementOpen_ = !placementOpen_;
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", TR("Where to place a repeater and what its LED means"));
  }
  ImGui::SetCursorPos(afterTitle);
  ImGui::PushStyleColor(ImGuiCol_Text, kMuted);
  ImGui::TextWrapped("%s", TR("A spare dongle relays packets the main misses. It only needs a USB charger."));
  ImGui::PopStyleColor();
  RepeaterModals();
  if (placementOpen_) {
    bool tooFar = false;
    if (d.haveRole && RoleOf(d) == Role::Main) {
      std::string made, madeMain;
      int madeId = 0;
      {
        std::lock_guard lock(resultsMutex_);
        made = repeaterMade_; madeMain = repeaterMadeMain_; madeId = repeaterMadeId_;
      }
      if (!made.empty() && madeMain == d.serial && madeId >= 0 && madeId < kMaxRepeaters) {
        const auto& all = manager_.Dongles();
        const uint8_t mask = ShownMask(d), known = KnownIds(all, d) | mask;
        tooFar = SockFor(d, madeId, mask, known) == Sock::Lost && !FindBySerial(all, made);
      }
    }
    PlacementPanel(tooFar);
  }
  DongleStrip(d);
  if (!d.extras) {
    if (NeedsFirmware(TR("repeater role"))) page_ = Page::Firmware;
    return;
  }
  if (!d.haveRole) {
    ImGui::Spacing();
    WaitRow(now_);
    return;
  }
  switch (RoleOf(d)) {
    case Role::Repeater: RepeaterSelf(d); break;
    case Role::Spare: RepeaterSpare(d); break;
    case Role::Main: RepeaterMain(d); break;
  }
  // Repeater mode and LED auto-dim, kept on the dongle.
  ImGui::Spacing();
  const float fs = ImGui::GetFontSize(), w = FitWidth(fs * 14, {TR("Disable repeater mode"), TR("Enable repeater mode")});
  const float rowY = ImGui::GetCursorPosY();
  if (d.firmware >= 0x0059) {
    bool always = d.ledAlwaysOn;
    if (ImGui::Checkbox(TR("Keep LED always on"), &always)) {
      if (const auto dongle = Current())
        dongle->SetLedAlwaysOn(always, [this](bool ok, const std::string& msg) { Post(ok ? msg : lh::i18n::Fmt(TR("Failed: %s"), msg.c_str()), ok); });
    }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", TR("Don't turn the LED off after 60 s idle"));
    ImGui::SameLine();
    ImGui::SetCursorPosY(rowY);
  }
  ImGui::SetCursorPosX(ImGui::GetWindowContentRegionMax().x - w);
  if (TintButton(d.repeaterEnabled ? TR("Disable repeater mode") : TR("Enable repeater mode"), d.repeaterEnabled ? kBad : kGood, w)) {
    if (const auto dongle = Current())
      dongle->SetRepeaterMode(!d.repeaterEnabled, [this](bool ok, const std::string& msg) { Post(ok ? msg : lh::i18n::Fmt(TR("Failed: %s"), msg.c_str()), ok); });
  }
}

// The two confirms: a picture first, one line, the verb on the button.
void Ui::RepeaterModals() {
  const auto& all = manager_.Dongles();
  if (openLink_) { ImGui::OpenPopup(TR("Link as repeater")); openLink_ = false; }
  if (openReturn_) { ImGui::OpenPopup(TR("Return to normal##confirm")); openReturn_ = false; }
  {
    const auto from = FindBySerial(all, linkFrom_), main = FindBySerial(all, linkTo_);
    const DongleState f = from ? from->Snapshot() : DongleState{}, m = main ? main->Snapshot() : DongleState{};
    const bool can = from && main && linkId_ >= 0 && !(KnownIds(all, m) & (1u << linkId_)) && !WrongWay(f, m);
    const auto body = [&] {
      if (!from || !main) { ImGui::TextColored(kWarn, TR("Dongle unplugged.")); return; }
      PairPicture(RoleColor(f), RoleWord(RoleOf(f)), Short4(f.serial), kInfo, TR("MAIN"), Short4(m.serial), kAccent);
      ImGui::Spacing();
      if (can) ImGui::Text(TR("%s becomes %s of %s."), Short4(f.serial).c_str(), RName(linkId_).c_str(), Short4(m.serial).c_str());
      else ImGui::TextColored(kWarn, TR("Main is full"));
      if (f.paired)
        ImGui::TextColored(kBad, TRN("Its %d paired device stops working with it.", "Its %d paired devices stop working with it.", f.paired), f.paired);
    };
    if (Confirm(TR("Link as repeater"), nullptr, TR("Link"), body, can)) StartLink(linkFrom_, linkTo_, linkId_);
  }
  {
    const auto rep = FindBySerial(all, returnFor_);
    const DongleState r = rep ? rep->Snapshot() : DongleState{};
    const bool mainHere = rep && FindByNetBase(all, r.mainBase, r.serial);
    const auto body = [&] {
      if (!rep) { ImGui::TextColored(kWarn, TR("Dongle unplugged.")); return; }
      PairPicture(kAccent, lh::i18n::Fmt(TR("REPEATER %s"), RName(r.satId).c_str()).c_str(), Short4(r.serial), kOff, TR("SPARE"), Short4(r.serial), kBad);
      ImGui::Spacing();
      ImGui::Text(TR("%s runs on its own again."), Short4(r.serial).c_str());
      if (!mainHere) ImGui::TextColored(kWarn, TR("Then switch %s off on the main."), RName(r.satId).c_str());
    };
    if (Confirm(TR("Return to normal##confirm"), nullptr, TR("Return"), body, rep != nullptr)) StartReturn(returnFor_);
  }
}

// Zone A: one card per dongle plugged in (this PC), plus wireless peers heard over the air (a remote main
// that a local repeater follows, or a wireless repeater joined to a local main). Each main comes first with
// its repeaters after it, then the rest. Click selects local dongles.
void Ui::DongleStrip(const DongleState& d) {
  const auto& all = manager_.Dongles();
  Section(TR("DONGLES"));
  std::vector<DongleState> list;
  for (const auto& o : all) list.push_back(o->Snapshot());
  struct StripCard {
    enum class Kind { Local, RemoteMain, RemoteRep } kind = Kind::Local;
    size_t localIdx = 0;      // Local, or RemoteRep's parent main index in `list`
    uint32_t netBase = 0;     // RemoteMain: its netBase; RemoteRep: parent main's netBase
    int satId = 0;            // RemoteRep: repeater id
    bool following = false;   // RemoteMain: at least one local repeater is actively synced to it
  };
  auto netHex = [](uint32_t nb) {
    char t[16];
    std::snprintf(t, sizeof t, "%08X", nb);
    return std::string(t);
  };
  std::vector<size_t> mains;
  std::vector<bool> placed(list.size());
  for (size_t i = 0; i < list.size(); ++i)
    if (RoleOf(list[i]) == Role::Main) mains.push_back(i);
  std::stable_sort(mains.begin(), mains.end(), [&](size_t x, size_t y) { return list[x].paired > list[y].paired; });

  std::vector<StripCard> cards;
  for (size_t m : mains) {
    cards.push_back({StripCard::Kind::Local, m, list[m].netBase, 0, false});
    placed[m] = true;
    uint8_t localSatMask = 0;
    for (size_t j = 0; j < list.size(); ++j)
      if (!placed[j] && RoleOf(list[j]) == Role::Repeater && list[m].netBase && list[j].mainBase == list[m].netBase) {
        cards.push_back({StripCard::Kind::Local, j, list[j].mainBase, list[j].satId, false});
        placed[j] = true;
        if (list[j].satId >= 0 && list[j].satId < kMaxRepeaters) localSatMask |= uint8_t(1u << list[j].satId);
      }
    // Wireless repeaters that joined this local main over the air (not plugged into this PC).
    for (int k = 0; k < kMaxRepeaters; ++k) {
      if ((list[m].autoMask >> k & 1) && !(localSatMask >> k & 1))
        cards.push_back({StripCard::Kind::RemoteRep, m, list[m].netBase, k, false});
    }
  }
  // Local repeaters whose main is on another PC (wireless): show the remote main card first, then its local repeaters.
  std::vector<uint32_t> remoteMains;
  for (size_t j = 0; j < list.size(); ++j) {
    if (placed[j] || RoleOf(list[j]) != Role::Repeater) continue;
    const uint32_t mb = list[j].mainBase;
    if (mb && std::find(remoteMains.begin(), remoteMains.end(), mb) == remoteMains.end()) {
      remoteMains.push_back(mb);
      bool anyFollowing = false;
      for (size_t q = 0; q < list.size(); ++q)
        if (!placed[q] && RoleOf(list[q]) == Role::Repeater && list[q].mainBase == mb && SatSynced(SatState(list[q], nullptr)))
          anyFollowing = true;
      cards.push_back({StripCard::Kind::RemoteMain, 0, mb, 0, anyFollowing});
      for (size_t q = 0; q < list.size(); ++q)
        if (!placed[q] && RoleOf(list[q]) == Role::Repeater && list[q].mainBase == mb) {
          cards.push_back({StripCard::Kind::Local, q, mb, list[q].satId, false});
          placed[q] = true;
        }
    }
  }
  for (int pass = 0; pass < 2; ++pass)   // remaining repeaters without netBase, then spares
    for (size_t j = 0; j < list.size(); ++j)
      if (!placed[j] && (pass == 1 || RoleOf(list[j]) == Role::Repeater)) {
        cards.push_back({StripCard::Kind::Local, j, 0, 0, false});
        placed[j] = true;
      }

  ImDrawList* dl = ImGui::GetWindowDrawList();
  const float fs = ImGui::GetFontSize(), lh = ImGui::GetTextLineHeight(), fh = ImGui::GetFrameHeight(), px = Px();
  const float tlh = TitleHeight(), pad = fs * 0.6f, gap = fs * 1.1f, W = ImGui::GetContentRegionAvail().x;
  float cw = std::max(fs * 14, pad * 2 + tlh + fs * 0.45f + TextSize(TR("REMOTE MAIN"), lh::ui::kTitleSize).x);
  for (const auto& s : list)
    cw = std::max(cw, pad * 2 + tlh + fs * 0.45f + TextSize(BoardName(s.board, s.softdeviceVariant).c_str(), lh::ui::kTitleSize).x);
  cw = std::min(cw, W);
  const float ch = pad * 2 + tlh + lh + fh + fs * 0.4f, rowStep = ch + fs * 0.7f;
  const int perRow = std::max(1, int((W + gap) / (cw + gap)));
  const int rows = std::max(1, (int(cards.size()) + perRow - 1) / perRow);
  const ImVec2 p = ImGui::GetCursorScreenPos();
  for (size_t n = 0; n < cards.size(); ++n) {
    const StripCard& c = cards[n];
    const ImVec2 a(p.x + float(int(n) % perRow) * (cw + gap), p.y + float(int(n) / perRow) * rowStep), b(a.x + cw, a.y + ch);
    const float r = fs * 0.5f;
    float x = a.x + pad, y = a.y + pad;

    if (c.kind == StripCard::Kind::RemoteMain) {
      dl->AddRectFilled(a, b, U32(lh::ui::CardColor(), 0.7f), r);
      DashedRect(dl, a, b, U32(c.following ? kInfo : kOff, c.following ? 0.75f : 0.55f), px);
      lh::ui::DrawIcon(dl, Icon::Wireless, ImVec2(x + tlh / 2, y + tlh / 2), tlh, U32(c.following ? kInfo : kOff));
      dl->PushClipRect(a, b, true);
      TextAt(dl, ImVec2(x + tlh + fs * 0.45f, y), c.following ? kInfo : kOff, TR("REMOTE MAIN"), lh::ui::kTitleSize);
      dl->PopClipRect();
      y += tlh + fs * 0.2f;
      TextAt(dl, ImVec2(x, y), kMuted, netHex(c.netBase).c_str());
      const char* otherTag = TR("(other PC)");
      TextAt(dl, ImVec2(b.x - pad - ImGui::CalcTextSize(otherTag).x, y), kMuted, otherTag, 0.f, 0.75f);
      y += lh + fs * 0.2f;
      const float cy = y + fh / 2;
      TextAt(dl, ImVec2(x, cy - lh / 2), c.following ? kGood : kMuted, TR("Discovered wirelessly"));
      char tip[128];
      std::snprintf(tip, sizeof tip, TR("Remote main (other PC)\nNet 0x%08X"), c.netBase);
      AreaTip(a, b, tip);
      continue;
    }

    if (c.kind == StripCard::Kind::RemoteRep) {
      const DongleState& ms = list[c.localIdx];
      const auto& ar = ms.autoReps[c.satId];
      const uint8_t mask = ShownMask(ms);
      const Sock st = SockFor(ms, c.satId, mask, KnownIds(all, ms) | mask);
      const ImVec4 sc = SockColor(st);
      dl->AddRectFilled(a, b, U32(lh::ui::CardColor(), 0.7f), r);
      DashedRect(dl, a, b, U32(kAccent, 0.65f), px);
      lh::ui::DrawIcon(dl, Icon::Wireless, ImVec2(x + tlh / 2, y + tlh / 2), tlh, U32(kAccent));
      const std::string title = ar.board >= 0 ? BoardName(ar.board) : RName(c.satId);
      dl->PushClipRect(a, b, true);
      TextAt(dl, ImVec2(x + tlh + fs * 0.45f, y), kAccent, title.c_str(), lh::ui::kTitleSize);
      dl->PopClipRect();
      y += tlh + fs * 0.2f;
      TextAt(dl, ImVec2(x, y), kAccent, RName(c.satId).c_str());
      if (!ar.serial.empty()) TextAt(dl, ImVec2(x + ImGui::CalcTextSize("R1").x + fs * 0.6f, y), kMuted, ar.serial.c_str());
      const char* wTag = TR("Wireless");
      TextAt(dl, ImVec2(b.x - pad - ImGui::CalcTextSize(wTag).x, y), kMuted, wTag, 0.f, 0.75f);
      y += lh + fs * 0.2f;
      const float cy = y + fh / 2;
      TextAt(dl, ImVec2(x, cy - lh / 2), sc, SockWord(st));
      char tip[192];
      std::snprintf(tip, sizeof tip, TR("Wireless repeater %s\nHears main %d dBm, heard %d dBm"),
                    ar.serial.empty() ? RName(c.satId).c_str() : ar.serial.c_str(), ar.hearsMainRssi, ar.heardRssi);
      AreaTip(a, b, tip);
      continue;
    }

    const DongleState& s = list[c.localIdx];
    const bool me = s.serial == d.serial, old = s.open && !s.extras;
    const Role role = RoleOf(s);
    const ImVec4 rc = RoleColor(s);
    const float alpha = old ? 0.45f : 1;
    ImGui::PushID(s.serial.c_str());
    ImGui::SetCursorScreenPos(a);
    ImGui::SetNextItemAllowOverlap();
    if (ImGui::InvisibleButton("card", ImVec2(cw, ch))) {
      dongle_ = s.serial;
      if (old) page_ = Page::Firmware;
    }
    const bool hover = ImGui::IsItemHovered();
    if (hover) {
      ImGui::SetMouseCursor(ImGuiMouseCursor_Hand);
      ImGui::SetTooltip(TR("%s\nFirmware 0x%04X"), s.serial.c_str(), s.firmware);
    }
    dl->AddRectFilled(a, b, U32(lh::ui::CardColor()), r);
    if (me) dl->AddRectFilled(a, b, IM_COL32(110, 168, 255, 34), r);
    else if (hover) dl->AddRectFilled(a, b, IM_COL32(255, 255, 255, 12), r);
    if (me) dl->AddRect(a, b, IM_COL32(235, 240, 248, 235), r, 0, 2 * px);
    else dl->AddRect(a, b, U32(rc, 0.45f), r, 0, px);
    // row 1: icon and role; row 2: serial + (this PC) tag; row 3: what the role shows
    lh::ui::DrawIcon(dl, role == Role::Repeater ? Icon::Repeater : Icon::Dongle, ImVec2(x + tlh / 2, y + tlh / 2), tlh, U32(rc, alpha));
    const float tx = x + tlh + fs * 0.45f;
    dl->PushClipRect(a, b, true);
    TextAt(dl, ImVec2(tx, y), rc, BoardName(s.board, s.softdeviceVariant).c_str(), lh::ui::kTitleSize, alpha);
    dl->PopClipRect();
    y += tlh + fs * 0.2f;
    float sx = x;
    if (role == Role::Repeater && s.haveRole) {
      TextAt(dl, ImVec2(x, y), kAccent, RName(s.satId).c_str());
      sx += ImGui::CalcTextSize("R1").x + fs * 0.6f;
    }
    TextAt(dl, ImVec2(sx, y), kMuted, ShortSerial(s.serial).c_str(), 0.f, alpha);
    const char* localTag = TR("(this PC)");
    TextAt(dl, ImVec2(b.x - pad - ImGui::CalcTextSize(localTag).x, y), kMuted, localTag, 0.f, 0.75f * alpha);
    y += lh + fs * 0.2f;
    const float cy = y + fh / 2;
    if (!s.open) {
      TextAt(dl, ImVec2(x, cy - lh / 2), kBad, TR("Can't open"));
    } else if (old) {   // the click goes to the Firmware page
      UpdateChip(dl, x, cy);
    } else if (!s.haveRole) {
      WaitDots(dl, ImVec2(x, cy), fs * 0.25f, kOff, now_);
    } else if (role == Role::Main || role == Role::Spare) {
      SlotPips(dl, ImVec2(x, cy), fs * 0.26f, s);
    } else if (role == Role::Repeater) {
      const auto main = FindByNetBase(all, s.mainBase, s.serial);
      const DongleState ms = main ? main->Snapshot() : DongleState{};
      const Sat st = SatState(s, main ? &ms : nullptr);
      const float w = LedGlyph(dl, ImVec2(x, cy), lh, LedFor(s, st), now_, st == Sat::Starting ? 0.4f : 1);
      TextAt(dl, ImVec2(x + w + fs * 0.4f, cy - lh / 2), SatColor(st), SatWord(st));
    }
    ImGui::PopID();
  }
  ImGui::SetCursorScreenPos(p);
  ImGui::Dummy(ImVec2(W, float(rows) * rowStep - fs * 0.3f));
}

// The main's view: its repeater sockets, the devices between, and the before/after loss of each.
void Ui::RepeaterMain(const DongleState& d) {
  const auto dongle = Current();
  const auto& all = manager_.Dongles();
  const uint8_t mask = ShownMask(d);
  const uint8_t known = KnownIds(all, d) | mask;
  // repeaters of this main plugged in here, a spare that could become one
  std::array<std::string, kMaxRepeaters> who{};
  for (const auto& o : all) {
    const auto s = o->Snapshot();
    if (o->Serial() != d.serial && s.haveRole && s.role == 1 && s.mainBase == d.netBase && s.satId >= 0 && s.satId < kMaxRepeaters)
      who[s.satId] = s.serial;
  }
  std::array<Sock, kMaxRepeaters> sock{};
  bool anyOn = false, anyAnswer = false, anyLost = false;
  for (int k = 0; k < kMaxRepeaters; ++k) {
    sock[k] = SockFor(d, k, mask, known);
    anyOn |= (mask >> k) & 1;
    anyAnswer |= sock[k] == Sock::Live || sock[k] == Sock::Standby || sock[k] == Sock::Weak;
    anyLost |= sock[k] == Sock::Lost;
  }

  // the set-up steps: while this main has no repeater
  if (!known) {
    ImGui::Spacing();
    ImGui::TextColored(kMuted, TR("No repeater"));
  }

  Section(TR("LINK MAP"));
  ImGui::Spacing();
  ImDrawList* dl = ImGui::GetWindowDrawList();
  const float fs = ImGui::GetFontSize(), lh = ImGui::GetTextLineHeight(), fh = ImGui::GetFrameHeight(), px = Px(), tlh = TitleHeight();
  const float W = ImGui::GetContentRegionAvail().x, pad = fs * 0.6f;
  const ImVec2 p = ImGui::GetCursorScreenPos();
  const float sockW = fs * 16, sockH = pad * 2 + tlh + fs * 0.3f + fh, sockGap = fs * 0.6f;
  const float bandH = sockH * kMaxRepeaters + sockGap * (kMaxRepeaters - 1), nodeW = fs * 9;
  const float sx = p.x + W - sockW;
  const ImVec2 na(p.x, p.y), nb(p.x + nodeW, p.y + bandH);
  const float ncy = (na.y + nb.y) / 2;

  // the main
  NodeCard(dl, na, nb, kInfo, TR("MAIN"), ShortSerial(d.serial), &d);
  {
    char tip[256];
    if (d.haveTiming && d.cycleUs) std::snprintf(tip, sizeof tip, TR("Net 0x%08X\nCost %d us  %.0f %%"), d.netBase, d.reserveUs, 100.0 * d.reserveUs / d.cycleUs);
    else std::snprintf(tip, sizeof tip, TR("Net 0x%08X\nCost %d us"), d.netBase, d.reserveUs);
    AreaTip(na, nb, tip);
  }

  // the sockets and the backhaul to each
  for (int k = 0; k < kMaxRepeaters; ++k) {
    const Sock st = sock[k];
    const ImVec4 sc = SockColor(st);
    const auto& r = d.relaySats[k];
    const ImVec2 a(sx, p.y + float(k) * (sockH + sockGap)), b(sx + sockW, a.y + sockH);
    ImGui::PushID(k);
    if (st != Sock::Empty) {
      const ImVec2 b0(nb.x, ncy + (float(k) - 0.5f * (kMaxRepeaters - 1)) * fs * 1.2f), b3(a.x, (a.y + b.y) / 2);
      const float dx = (b3.x - b0.x) * 0.5f;
      const ImVec2 b1(b0.x + dx, b0.y), b2(b3.x - dx, b3.y);
      const Stroke style = st == Sock::Off ? Stroke::Dotted : st == Sock::Weak ? Stroke::Dashed : st == Sock::Lost ? Stroke::Broken : Stroke::Solid;
      Curve(dl, b0, b1, b2, b3, U32(sc, st == Sock::Off ? 0.6f : 0.85f), 2 * px, style);
      if (st == Sock::Live && r.acceptedPerSec > 0.5) Pulse(dl, b3, b2, b1, b0, kAccent, now_, 0.6);
    }
    if (st == Sock::Empty) {
      DashedRect(dl, a, b, U32(kOff, 0.45f), px);
      const ImVec2 c(a.x + pad + tlh / 2, a.y + pad + tlh / 2);
      dl->AddCircle(c, tlh * 0.42f, U32(kOff, 0.8f), 16, 1.5f * px);
      dl->AddLine(ImVec2(c.x - tlh * 0.2f, c.y), ImVec2(c.x + tlh * 0.2f, c.y), U32(kOff), 1.5f * px);
      dl->AddLine(ImVec2(c.x, c.y - tlh * 0.2f), ImVec2(c.x, c.y + tlh * 0.2f), U32(kOff), 1.5f * px);
      TextAt(dl, ImVec2(c.x + tlh / 2 + fs * 0.45f, a.y + pad), kOff, RName(k).c_str(), lh::ui::kTitleSize);
      const float y = a.y + pad + tlh + fs * 0.3f;
      TextAt(dl, ImVec2(a.x + pad, y + (fh - lh) / 2), kOff, TR("Empty"));
      ImGui::PopID();
      continue;
    }
    Card(dl, a, b, sc, st == Sock::Off ? 0.4f : 0.75f, st == Sock::Off ? 1.f : 1.5f);
    // row 1: icon, R1, (?) and the NO ANSWER mark
    const float iy = a.y + pad;
    const bool wireless = d.autoMask >> k & 1;
    const auto& ar = d.autoReps[k];
    const std::string title = wireless && !ar.serial.empty() ? BoardName(ar.board) + " " + ar.serial : RName(k);
    lh::ui::DrawIcon(dl, wireless && who[k].empty() ? Icon::Wireless : who[k].empty() ? Icon::Repeater : Icon::Wire,
                     ImVec2(a.x + pad + tlh / 2, iy + tlh / 2), tlh, U32(kAccent, st == Sock::Off ? 0.6f : 1));
    const float titleRight = b.x - pad - lh - fs * (st == Sock::Lost ? 1.8f : 0.3f);
    dl->PushClipRect(a, ImVec2(titleRight, b.y), true);
    TextAt(dl, ImVec2(a.x + pad + tlh + fs * 0.45f, iy), kAccent, title.c_str(), wireless ? 0.f : lh::ui::kTitleSize);
    dl->PopClipRect();
    if (st == Sock::Lost && std::fmod(now_, 1.0) < 0.6) {
      const ImVec2 c(b.x - pad - lh - fs * 1.1f, iy + tlh / 2);
      dl->AddCircleFilled(c, lh * 0.5f, U32(kBad), 16);
      TextCentered(dl, c, ImVec4(0.08f, 0.09f, 0.12f, 1), "!");
    }
    // row 2: the switch and ON / OFF; the state and its pips at the right
    const float ry = iy + tlh + fs * 0.3f;
    ImGui::SetCursorScreenPos(ImVec2(a.x + pad, ry));
    const bool on = mask & (1u << k);
    if (wireless) {   // joined on its own: the main keeps it while it answers, no switch
      TextAt(dl, ImVec2(a.x + pad, ry + (fh - lh) / 2), kMuted, who[k].empty() ? TR("Wireless") : TR("(this PC)"));
    } else if (PowerSwitch("power", on, on ? (st == Sock::Lost ? kBad : kGood) : kOff)) {
      const uint8_t next = uint8_t(on ? mask & ~(1u << k) : mask | (1u << k));
      maskPending_[d.serial] = {next, now_ + 3};
      const std::string word = RName(k) + (on ? " off" : " on");
      dongle->SetRepeaters(next, false, [this, word](bool ok, const std::string& msg) { Post(ok ? word : lh::i18n::Fmt(TR("Switch failed: %s"), msg.c_str()), ok); });
    }
    if (!wireless) {
      const float swEnd = ImGui::GetItemRectMax().x;
      TextAt(dl, ImVec2(swEnd + fs * 0.4f, ry + (fh - lh) / 2), on ? kText : kOff, on ? TR("ON") : TR("OFF"));
    }
    if (st != Sock::Off) {
      const bool pips = st != Sock::Lost;
      const float r2 = fs * 0.22f, pipsW = pips ? r2 * 2.7f * 3 : 0;
      const float wx = b.x - pad - pipsW;
      const float ww = ImGui::CalcTextSize(SockWord(st)).x;
      TextAt(dl, ImVec2(wx - ww - (pips ? fs * 0.4f : 0), ry + (fh - lh) / 2), sc, SockWord(st));
      if (st == Sock::Live || st == Sock::Weak) HealthPips(dl, ImVec2(wx, ry + fh / 2), r2, st == Sock::Weak ? 1 : AnswerPips(r), sc, false);
      else if (st == Sock::Standby) HealthPips(dl, ImVec2(wx, ry + fh / 2), r2, 0, sc, true);
    }
    const std::string last = r.msSinceSrep == 0xFFFFFFFFu ? "-" : [&] { char t[24]; std::snprintf(t, sizeof t, "%.1f s", r.msSinceSrep / 1000.0); return std::string(t); }();
    auto tip = lh::i18n::Fmt(TR("%s\nLast answer %s\nAsked %.0f/s\nAnswered %.0f/s\nTaken %.0f/s%s%s"),
                            title.c_str(), last.c_str(), r.asksPerSec, r.srepsPerSec, r.acceptedPerSec,
                            who[k].empty() ? "" : "\n", who[k].c_str());
    if (wireless) {
      tip += lh::i18n::Fmt(TR("\nJoined on its own\nHears the main at %d dBm\nHeard at %d dBm%s"),
                          ar.hearsMainRssi, ar.heardRssi,
                          d.uselessFor ? TR("\nNot helping: it hears too little of the devices. Move it")
                                       : d.relaying ? "" : TR("\nStandby: nothing is lost, so it isn't asked"));
    }
    AreaTip(a, b, tip);
    ImGui::PopID();
  }

  // the device rows: left link to the main, the device, the loss bar, right link to the repeaters
  std::vector<int> rows;
  for (int i = 0; i < kSlots; ++i)
    if (d.slots[i].used) rows.push_back(i);
  enum class Right { None, Off, Grey, Live } right = anyAnswer ? Right::Live : anyLost ? Right::Grey : known ? Right::Off : Right::None;
  if (!anyOn && right != Right::None) right = Right::Off;
  const float headY = p.y + bandH + fs * 0.7f, rowY0 = headY + lh + fs * 0.2f, rowH = fh;
  const float xBusL = (na.x + nb.x) / 2, xIcon = nb.x + fs * 0.7f, xBusR = sx + sockW / 2;
  const float lossTextW = fs * 5.5f;
  const float xName = xIcon + lh + fs * 2.0f;
  const float nameW = std::clamp(xBusR - xName - fs * 11 - lossTextW - fs * 9, fs * 7, fs * 15);
  const float lossW = std::clamp(xBusR - xName - nameW - lossTextW - fs * 11, fs * 11, fs * 17);
  const float xBar = xName + nameW + fs * 0.5f, xBarEnd = xBar + lossW, xLossText = xBarEnd + fs * 0.6f, xRight = xLossText + lossTextW;
  const float lastY = rows.empty() ? rowY0 : rowY0 + (float(rows.size()) - 0.5f) * rowH;
  if (!rows.empty()) {
    TextCentered(dl, ImVec2((xBusL + xIcon) / 2, headY + lh / 2), kMuted, TR("at main"));
    TextAt(dl, ImVec2(xBar, headY), kMuted, TR("loss"));
    if (right != Right::None) TextCentered(dl, ImVec2((xRight + xBusR) / 2, headY + lh / 2), kMuted, TR("at repeater"));
    dl->AddLine(ImVec2(xBusL, nb.y), ImVec2(xBusL, lastY), U32(kInfo, 0.55f), 2 * px);
    if (right != Right::None)
      Line(dl, ImVec2(xBusR, p.y + bandH), ImVec2(xBusR, lastY), U32(right == Right::Live ? kAccent : kOff, right == Right::Live ? 0.6f : 0.45f), 2 * px,
           right == Right::Off ? Stroke::Dotted : Stroke::Solid);
  } else {
    TextAt(dl, ImVec2(xIcon, headY), kOff, TR("No devices paired"));
  }
  const auto& ab = abMeans_[d.serial];
  for (size_t n = 0; n < rows.size(); ++n) {
    const int i = rows[n];
    const auto& s = d.slots[i];
    const float y0 = rowY0 + float(n) * rowH, cy = y0 + rowH / 2;
    const float dim = s.active ? 1.f : 0.45f;
    const ImVec2 la(xBusL, cy), lb(xIcon - fs * 0.35f, cy);
    if (s.active) {
      SignalLink(dl, la, lb, s.rssiDongle, (la.x + lb.x) / 2, lh * 0.75f, rowH / 2);
    } else {
      Line(dl, la, lb, U32(kOff, 0.5f), px, Stroke::Dotted);
    }
    // the device
    lh::ui::DrawIcon(dl, Icon::Tracker, ImVec2(xIcon + lh / 2, cy), lh, U32(s.active ? kText : kOff, s.active ? 0.85f : 0.6f));
    char num[8];
    std::snprintf(num, sizeof num, "%d", i);
    TextAt(dl, ImVec2(xIcon + lh + fs * 0.5f, cy - lh / 2), kMuted, num, 0.f, dim);
    const std::string name = DeviceLabel(s);
    dl->PushClipRect(ImVec2(xName, y0), ImVec2(xName + nameW, y0 + rowH), true);
    TextAt(dl, ImVec2(xName, cy - lh / 2), s.active ? kText : kOff, name.c_str());
    dl->PopClipRect();
    if (ImGui::CalcTextSize(name.c_str()).x > nameW) AreaTip(ImVec2(xName, y0), ImVec2(xName + nameW, y0 + rowH), name);
    // loss: before / after
    const ImVec2 ba(xBar, cy - lh * 0.38f), bb(xBarEnd, cy + lh * 0.38f);
    const double polls = s.pollsPerSec;
    // 0x23's answers include every answer a repeater relayed: that's the loss the driver sees. The main's
    // own loss adds them back.
    const double own = s.lossPercent < 0 || polls <= 0 ? -1 : std::min(100.0, s.lossPercent + 100.0 * d.relayRelayedPerSec[i] / polls);
    if (!s.active) {
      dl->AddRectFilled(ba, bb, U32(kTrack, 0.6f), (bb.y - ba.y) * 0.3f);
      TextAt(dl, ImVec2(ba.x + fs * 0.5f, cy - lh / 2), kOff, TR("off"));
    } else {
      LossBar(dl, ba, bb, own, s.lossPercent);
      char t[32];
      if (own < 0) std::snprintf(t, sizeof t, "-");
      else if (anyOn) std::snprintf(t, sizeof t, "%.0f", own);
      else std::snprintf(t, sizeof t, "%.0f %%", own);
      TextAt(dl, ImVec2(xLossText, cy - lh / 2), own < 0 ? kOff : LossColor(own), t);
      if (anyOn && own >= 0) {   // "9 > 1 %": an arrow glyph between
        const float tx = xLossText + ImGui::CalcTextSize(t).x + fs * 0.35f, ar = lh * 0.22f;
        dl->AddTriangleFilled(ImVec2(tx, cy - ar), ImVec2(tx + ar * 1.4f, cy), ImVec2(tx, cy + ar), U32(kMuted));
        char m[16];
        std::snprintf(m, sizeof m, "%.0f %%", std::max(0.0, s.lossPercent));
        TextAt(dl, ImVec2(tx + ar * 1.4f + fs * 0.35f, cy - lh / 2), LossColor(s.lossPercent), m);
      }
      std::string tip;
      char t2[256];
      std::snprintf(t2, sizeof t2, TR("Main alone %.1f %%"), std::max(0.0, own));
      tip = t2;
      if (anyOn) {
        std::snprintf(t2, sizeof t2, TR("\nWith repeater %.1f %%\nSaved %.0f of %.0f /s"), std::max(0.0, s.lossPercent), d.relayAcceptedPerSec[i],
                      polls * std::max(0.0, own) / 100);   // of what the main missed
        tip += t2;
      }
      for (int bkt = 0; bkt < 2; ++bkt)
        if (ab.n[bkt][i] >= 5) {
          std::snprintf(t2, sizeof t2, TR("\nMean %s %.1f %%"), bkt == 0 ? TR("ON ") : TR("OFF"), ab.sum[bkt][i] / ab.n[bkt][i]);
          tip += t2;
        }
      AreaTip(ImVec2(xBar, y0), ImVec2(xRight, y0 + rowH), tip);
    }
    // right link to the repeaters
    if (right != Right::None) {
      const ImVec2 ra(xRight, cy), rb(xBusR, cy);
      const int rr = d.relaySatRssi[i];
      if (right == Right::Live && s.active && rr) {
        SignalLink(dl, ra, rb, rr, rb.x - fs * 3, lh * 0.75f, rowH / 2);
        if (d.relayAcceptedPerSec[i] > 0.5) PulseLine(dl, ra, rb, kGood, now_ + i * 0.37, 0.7);
      } else {
        Line(dl, ra, rb, U32(kOff, right == Right::Grey ? 0.55f : 0.4f), px, right == Right::Grey && s.active ? Stroke::Solid : Stroke::Dotted);
      }
    }
  }
  const float mapH = (rows.empty() ? headY + lh : rowY0 + float(rows.size()) * rowH) - p.y;
  ImGui::SetCursorScreenPos(p);
  ImGui::Dummy(ImVec2(W, mapH));

  // legend and the action row
  ImGui::Spacing();
  {
    const ImVec2 q = ImGui::GetCursorScreenPos();
    const float sw = fs * 1.6f, sh = lh * 0.6f, y = q.y + (fh - sh) / 2;
    float x = q.x;
    const auto item = [&](int kind, const char* text) {
      const ImVec2 a(x, y), b(x + sw, y + sh);
      if (kind == 0) dl->AddRect(a, b, U32(kMuted, 0.8f), sh * 0.3f, 0, px);
      else if (kind == 1) SavedFill(dl, a, b, sh * 0.3f, ImDrawFlags_RoundCornersAll);
      else dl->AddRectFilled(a, b, U32(kWarn, 0.95f), sh * 0.3f);
      TextAt(dl, ImVec2(b.x + fs * 0.4f, q.y + (fh - lh) / 2), kMuted, text);
      x = b.x + fs * 0.4f + ImGui::CalcTextSize(text).x + fs * 1.4f;
    };
    if (!rows.empty()) {
      dl->PushClipRect(ImVec2(q.x, q.y), ImVec2(q.x + W, q.y + fh), true);
      item(0, TR("main alone"));
      if (anyOn) item(1, "saved");
      item(2, TR("still lost"));
      dl->PopClipRect();
      ImGui::SetCursorScreenPos(ImVec2(x, q.y));
      ImGui::AlignTextToFramePadding();
      ImGui::TextDisabled(TR("0 to 30 %%"));
      ImGui::SetCursorScreenPos(q);
      ImGui::Dummy(ImVec2(W, fh));
    }
  }
}

// A dongle with nothing connected: it becomes a repeater by itself near a dongle that has devices.
void Ui::RepeaterSpare(const DongleState& d) {
  ImGui::Spacing();
  ImGui::PushStyleColor(ImGuiCol_Text, kMuted);
  ImGui::TextWrapped("%s", d.repeaterEnabled
                               ? TR("Nothing connected. Becomes a repeater when a main nearby has a device on.")
                               : TR("Nothing connected. Repeater mode is off."));
  ImGui::PopStyleColor();
}

// The repeater's own view, on USB: what it hears, the same as on its charger.
void Ui::RepeaterSelf(const DongleState& d) {
  const auto& all = manager_.Dongles();
  const auto main = FindByNetBase(all, d.mainBase, d.serial);
  const DongleState ms = main ? main->Snapshot() : DongleState{};
  const Sat sat = SatState(d, main ? &ms : nullptr);
  const ImVec4 sc = SatColor(sat);

  if (!main) {
    ImGui::Spacing();
    ImGui::PushStyleColor(ImGuiCol_Text, kMuted);
    ImGui::TextWrapped("%s", d.autoRepeater
                                 ? TR("Relaying for a main on another PC. Turn on one of its own devices or disable repeater mode to stop.")
                                 : TR("Relaying for a main on another PC."));
    ImGui::PopStyleColor();
  }

  Section(TR("LINK MAP"));
  ImGui::Spacing();
  ImDrawList* dl = ImGui::GetWindowDrawList();
  const float fs = ImGui::GetFontSize(), lh = ImGui::GetTextLineHeight(), fh = ImGui::GetFrameHeight(), px = Px(), tlh = TitleHeight();
  const float W = ImGui::GetContentRegionAvail().x, pad = fs * 0.6f;
  const ImVec2 p = ImGui::GetCursorScreenPos();
  const float nodeW = fs * 15, repW = fs * 15, bandH = fs * 7.2f;
  const ImVec2 na(p.x, p.y), nb(p.x + nodeW, p.y + bandH), ra(p.x + W - repW, p.y), rb(p.x + W, p.y + bandH);
  const float cy = p.y + bandH / 2;
  // the main
  {
    if (main) {
      NodeCard(dl, na, nb, kInfo, TR("MAIN"), ShortSerial(ms.serial), nullptr, TR("(this PC)"));
    } else if (d.mainBase && SatSynced(sat)) {
      char nbHex[16];
      std::snprintf(nbHex, sizeof nbHex, "%08X", d.mainBase);
      NodeCard(dl, na, nb, kInfo, TR("REMOTE MAIN"), nbHex, nullptr, TR("Wireless"), nullptr, Icon::Wireless);
    } else {
      NodeCard(dl, na, nb, kInfo, TR("REMOTE MAIN"), "", nullptr, nullptr, TR("Wireless"), Icon::Wireless);
    }
    char tip[256];
    std::snprintf(tip, sizeof tip, main ? TR("Main (this PC)\nNet 0x%08X") : TR("Remote main (other PC)\nNet 0x%08X"), d.mainBase);
    AreaTip(na, nb, tip);
  }
  // the backhaul
  {
    const ImVec2 b0(nb.x, cy), b3(ra.x, cy);
    const float mx = (b0.x + b3.x) / 2;
    if (sat == Sat::Searching) {
      Line(dl, b0, b3, U32(kLedPurple, 0.55f), 1.5f * px, Stroke::Dotted);
      dl->AddCircleFilled(ImVec2(mx, cy), lh * 0.75f, U32(ImVec4(0.067f, 0.075f, 0.098f, 1)), 16);
      TextCentered(dl, ImVec2(mx, cy), kLedPurple, "?", lh::ui::kTitleSize);
      Radar(dl, ImVec2(ra.x, cy), fs * 6, kLedPurple, now_);
    } else if (SatSynced(sat)) {
      SignalLink(dl, b0, b3, d.satMainRssi, mx, lh * 0.9f, lh);
      if (sat == Sat::Relaying) PulseLine(dl, b0, b3, kAccent, now_, 0.7);
    } else if (sat == Sat::OffAtMain) {
      dl->AddLine(b0, b3, U32(kOff, 0.7f), 2 * px);
    }
  }
  // the repeater
  {
    Card(dl, ra, rb, sc, 0.8f, 1.5f);
    float y = ra.y + pad;
    const float x = ra.x + pad;
    lh::ui::DrawIcon(dl, Icon::Repeater, ImVec2(x + tlh / 2, y + tlh / 2), tlh, U32(kAccent));
    TextAt(dl, ImVec2(x + tlh + fs * 0.45f, y), kAccent, RName(d.satId).c_str(), lh::ui::kTitleSize);
    const char* localTag = TR("(this PC)");
    TextAt(dl, ImVec2(rb.x - pad - ImGui::CalcTextSize(localTag).x, y + (tlh - lh) / 2), kMuted, localTag);
    y += tlh + fs * 0.5f;
    if (sat == Sat::Starting) WaitDots(dl, ImVec2(x, y + lh / 2), fs * 0.25f, kOff, now_);
    else dl->AddCircleFilled(ImVec2(x + fs * 0.3f, y + lh / 2), fs * 0.3f, U32(sc), 12);
    TextAt(dl, ImVec2(x + fs * (sat == Sat::Starting ? 1.6f : 1.0f), y), sc, SatWord(sat), lh::ui::kTitleSize);
    y += tlh + fs * 0.5f;
    TextAt(dl, ImVec2(x, y), kMuted, TR("LED"));
    LedGlyph(dl, ImVec2(x + fs * 2.4f, y + lh / 2), lh, LedFor(d, sat), now_, sat == Sat::Starting ? 0.35f : 1);
    char tip[256];
    std::snprintf(tip, sizeof tip, TR("Channel %d\n%.0f cycles/s\nAsked %.0f/s\nAnswered %.0f/s\nNet 0x%08X"), d.satChannel,
                  d.satCyclesPerSec, d.satNeedsPerSec, d.satSrepsPerSec, d.netBase);
    AreaTip(ra, rb, tip);
  }
  // the devices: what the repeater hears of each
  std::vector<int> rows;
  for (int i = 0; i < kSlots; ++i)
    if ((main && ms.slots[i].used) || d.satHeardPerSec[i] >= 0.5) rows.push_back(i);
  const float headY = p.y + bandH + fs * 0.7f, rowY0 = headY + lh + fs * 0.2f, rowH = fh;
  const float xIcon = p.x + fs * 1.0f, xName = xIcon + lh + fs * 2.0f, xBusR = ra.x + repW / 2;
  const float textW = fs * 4;
  const float nameW = std::clamp(xBusR - xName - fs * 11 - textW - fs * 9, fs * 7, fs * 15);
  const float barW = std::clamp(xBusR - xName - nameW - textW - fs * 11, fs * 11, fs * 17);
  const float xBar = xName + nameW + fs * 0.5f, xBarEnd = xBar + barW, xText = xBarEnd + fs * 0.6f, xRight = xText + textW;
  const bool hearing = SatSynced(sat) || sat == Sat::OffAtMain;
  if (!rows.empty()) {
    TextAt(dl, ImVec2(xBar, headY), kMuted, "heard");
    const float lastY = rowY0 + (float(rows.size()) - 0.5f) * rowH;
    Line(dl, ImVec2(xBusR, rb.y), ImVec2(xBusR, lastY), U32(hearing ? kAccent : kOff, 0.5f), 2 * px, hearing ? Stroke::Solid : Stroke::Dotted);
  }
  for (size_t n = 0; n < rows.size(); ++n) {
    const int i = rows[n];
    const float y0 = rowY0 + float(n) * rowH, rcy = y0 + rowH / 2;
    const double frac = d.satCyclesPerSec > 0 ? std::min(1.0, d.satHeardPerSec[i] / d.satCyclesPerSec) : 0;
    const bool off = main && ms.slots[i].used && !ms.slots[i].active && frac <= 0;   // the device is off
    const bool heard = hearing && frac > 0;
    lh::ui::DrawIcon(dl, Icon::Tracker, ImVec2(xIcon + lh / 2, rcy), lh, U32(heard ? kText : kOff, heard ? 0.85f : 0.6f));
    char num[8];
    std::snprintf(num, sizeof num, "%d", i);
    TextAt(dl, ImVec2(xIcon + lh + fs * 0.5f, rcy - lh / 2), kMuted, num);
    std::string name;
    if (main && ms.slots[i].used) name = DeviceLabel(ms.slots[i]);
    else { char t[256]; std::snprintf(t, sizeof t, TR("Slot %d"), i); name = t; }
    dl->PushClipRect(ImVec2(xName, y0), ImVec2(xName + nameW, y0 + rowH), true);
    TextAt(dl, ImVec2(xName, rcy - lh / 2), heard ? kText : kOff, name.c_str());
    dl->PopClipRect();
    const ImVec2 ba(xBar, rcy - lh * 0.38f), bb(xBarEnd, rcy + lh * 0.38f);
    HeardBar(dl, ba, bb, hearing ? frac : 0);
    if (off) {
      TextAt(dl, ImVec2(ba.x + fs * 0.5f, rcy - lh / 2), kOff, TR("off"));
    } else if (hearing && d.satCyclesPerSec > 0) {
      char t[16];
      std::snprintf(t, sizeof t, "%.0f %%", 100 * frac);
      TextAt(dl, ImVec2(xText, rcy - lh / 2), frac > 0.9 ? kGood : frac > 0.6 ? kWarn : kBad, t);
      char tip[256];
      std::snprintf(tip, sizeof tip, TR("%.0f of %.0f /s"), d.satHeardPerSec[i], d.satCyclesPerSec);
      AreaTip(ImVec2(xBar, y0), ImVec2(xRight, y0 + rowH), tip);
    }
    const ImVec2 la(xRight, rcy), lb(xBusR, rcy);
    const int rr = d.satHeardRssi[i];
    if (heard && rr) {
      SignalLink(dl, la, lb, rr, lb.x - fs * 3, lh * 0.75f, rowH / 2);
    } else if (hearing && !off) {
      Line(dl, la, lb, U32(kOff, 0.4f), px, Stroke::Dotted);
    }
  }
  const float mapH = (rows.empty() ? headY : rowY0 + float(rows.size()) * rowH) - p.y;
  ImGui::SetCursorScreenPos(p);
  ImGui::Dummy(ImVec2(W, mapH));
}

// Where to put the repeater: four tiles. Opens by itself after a link; the Placement button reopens it.
void Ui::PlacementPanel(bool tooFar) {
  bool close = false;
  Section(TR("PLACE IT"), &close);
  if (close) {
    placementOpen_ = false;
    // the repeater already left USB: the set-up is over from here on
    std::lock_guard lock(resultsMutex_);
    if (!repeaterMade_.empty() && !FindBySerial(manager_.Dongles(), repeaterMade_)) repeaterMade_.clear();
    return;
  }
  ImGui::Spacing();
  ImDrawList* dl = ImGui::GetWindowDrawList();
  const float fs = ImGui::GetFontSize(), lh = ImGui::GetTextLineHeight(), px = Px(), tlh = TitleHeight();
  const float W = ImGui::GetContentRegionAvail().x, gap = fs * 0.8f, th = std::max(fs * 7.3f, fs * 1.1f + tlh + lh * 1.18f * 7);
  const float tw = std::min(fs * 10, (W - gap * 3) / 4.6f), lw = W - (tw + gap) * 3;
  const ImVec2 p = ImGui::GetCursorScreenPos();
  const auto tile = [&](int i, float w, const ImVec4& edge) {
    const ImVec2 a(p.x + float(i) * (tw + gap), p.y), b(a.x + w, a.y + th);
    Card(dl, a, b, edge, 0.5f, edge.x == kBad.x ? 2.f : 1.f);
    if (i < 3) {
      char num[4];
      std::snprintf(num, sizeof num, "%d", i + 1);
      TextAt(dl, ImVec2(a.x + fs * 0.6f, a.y + fs * 0.4f), kMuted, num, lh::ui::kTitleSize);
    }
    return std::make_pair(a, b);
  };
  const ImU32 ink = U32(kAccent);
  {   // 1: unplug
    const auto [a, b] = tile(0, tw, kOff);
    const float cx = (a.x + b.x) / 2, cy = a.y + th * 0.47f, s = fs * 2;
    lh::ui::DrawIcon(dl, Icon::Dongle, ImVec2(cx - fs * 1.9f, cy), s, ink);
    dl->AddLine(ImVec2(cx - fs * 1.9f, cy - s * 0.45f), ImVec2(cx - fs * 1.9f, cy - s * 0.62f), ink, 2 * px);
    const float y = cy - s * 0.62f;
    dl->AddLine(ImVec2(cx - fs * 1.9f, y), ImVec2(cx - fs * 0.5f, y), ink, 2 * px);
    for (float k : {-0.25f, 0.35f}) dl->AddLine(ImVec2(cx + fs * k - fs * 0.15f, y + fs * 0.35f), ImVec2(cx + fs * k + fs * 0.15f, y - fs * 0.35f), U32(kText), 2 * px);
    dl->AddLine(ImVec2(cx + fs * 0.65f, y), ImVec2(cx + fs * 1.6f, y), U32(kOff), 2 * px);
    lh::ui::DrawIcon(dl, Icon::Plug, ImVec2(cx + fs * 2.1f, y + fs * 0.2f), fs * 1.2f, U32(kOff));
    TextCentered(dl, ImVec2(cx, b.y - lh), kText, TR("Unplug"));
  }
  {   // 2: charger
    const auto [a, b] = tile(1, tw, kOff);
    const float cx = (a.x + b.x) / 2, cy = a.y + th * 0.47f, s = fs * 2;
    lh::ui::DrawIcon(dl, Icon::Dongle, ImVec2(cx - fs * 1.4f, cy), s, ink);
    lh::ui::DrawIcon(dl, Icon::Charger, ImVec2(cx + fs * 1.4f, cy), s, U32(kText, 0.85f));
    dl->AddLine(ImVec2(cx - fs * 0.85f, cy), ImVec2(cx + fs * 0.75f, cy), U32(kGood), 3 * px);
    TextCentered(dl, ImVec2(cx, b.y - lh), kText, TR("Charger"));
  }
  {   // 3: across the room, top-down
    const ImVec4 edge = tooFar ? kBad : kOff;
    const auto [a, b] = tile(2, tw, edge);
    const ImVec2 ra(a.x + fs * 2.2f, a.y + fs * 0.7f), rb(b.x - fs * 0.8f, b.y - lh * 1.9f);
    dl->AddRect(ra, rb, U32(kMuted, 0.5f), 2 * px, 0, px);
    const ImVec2 mc(ra.x + fs * 0.75f, rb.y - fs * 0.75f), rc(rb.x - fs * 0.75f, ra.y + fs * 0.75f);
    Line(dl, mc, rc, U32(tooFar ? kBad : kOff, 0.8f), 1.5f * px, Stroke::Dotted);
    dl->AddCircleFilled(mc, fs * 0.55f, U32(kInfo), 16);
    TextCentered(dl, mc, ImVec4(0.08f, 0.09f, 0.12f, 1), "M");
    dl->AddCircleFilled(rc, fs * 0.55f, U32(kAccent), 16);
    TextCentered(dl, rc, ImVec4(0.08f, 0.09f, 0.12f, 1), "R");
    TextAt(dl, ImVec2(ra.x + fs * 0.3f, ra.y + fs * 0.2f), kMuted, TR("head high"));
    TextCentered(dl, ImVec2((a.x + b.x) / 2, b.y - lh), tooFar ? kBad : kText, tooFar ? TR("Too far") : TR("Across room"));
  }
  {   // the LED, live (matches doorman/dongle-fw/src/main.c)
    const auto [a, b] = tile(3, lw, kOff);
    TextAt(dl, ImVec2(a.x + fs * 0.6f, a.y + fs * 0.4f), kMuted, TR("LED"), lh::ui::kTitleSize);
    const char* dimNote = TR("Off after 60 s idle");
    TextAt(dl, ImVec2(b.x - fs * 0.6f - ImGui::CalcTextSize(dimNote).x, a.y + fs * 0.4f + (tlh - lh) / 2), kOff, dimNote);
    const float y1 = a.y + fs * 0.4f + tlh + fs * 0.6f, step = lh * 1.18f, x = a.x + fs * 0.8f;
    struct Row { Led led; ImVec4 col; const char* text; };
    const Row rows[] = {
        {Led::Relaying,  kAccent,    TR("Relaying")},
        {Led::Standby,   kAccent,    TR("Standby")},
        {Led::Weak,      kBad,       TR("Weak signal, move closer")},
        {Led::Searching, kLedPurple, TR("Searching for a main")},
        {Led::Normal,    kInfo,      TR("Main on PC")},
        {Led::MainNoUsb, kLedCyan,   TR("Main on a charger")},
    };
    dl->PushClipRect(a, b, true);
    for (int i = 0; i < 6; ++i) {
      const float y = y1 + step * float(i);
      const float w = LedGlyph(dl, ImVec2(x, y), lh, rows[i].led, now_);
      TextAt(dl, ImVec2(x + w + fs * 0.7f, y - lh / 2), rows[i].col, rows[i].text);
    }
    dl->PopClipRect();
  }
  ImGui::Dummy(ImVec2(W, th));
}

// ---- Timing (0x2D, firmware that answers 0x3F) ----
// One scene, three zones: the loadout (a card per mode, with a picture of the mode's cycle), the live cycle
// (the running cycle to scale) and the devices. Same components and colours as the Repeater page: the
// dongle's POLL is blue, a device's answer warm.

namespace {

// "5 592 us"
std::string Us(uint32_t us) {
  char t[256];
  if (us >= 1000) std::snprintf(t, sizeof t, TR("%u %03u us"), us / 1000, us % 1000);
  else std::snprintf(t, sizeof t, TR("%u us"), us);
  return t;
}

// The picture of an offered mode's cycle (1, 3): three devices, adaptive slots, one time scale for both (a
// shorter picture is a shorter cycle). Illustration constants, not live data.

// A start mark over a POLL: filled = started by the hardware timer, hollow = started by software.
void StartMark(ImDrawList* dl, ImVec2 top, float s, bool timer, ImU32 col) {
  const ImVec2 t0(top.x - s * 0.55f, top.y), t1(top.x + s * 0.55f, top.y), t2(top.x, top.y + s);
  if (timer) dl->AddTriangleFilled(t0, t1, t2, col);
  else dl->AddTriangle(t0, t1, t2, col, Px());
}
// playhead 0..1: a line sweeping the picture (< 0: none).
void CycleGlyph(ImDrawList* dl, ImVec2 a, ImVec2 b, int mode, float playhead, float alpha = 1) {
  if (!TimingModeOffered(mode)) return;
  const bool timer = mode == 3;
  const float px = Px(), full = b.x - a.x, H = b.y - a.y;
  const float W = full * (timer ? 0.68f : 0.70f), markH = H * 0.32f, y0 = a.y + markH, y1 = b.y;
  const float ry0 = y0 + (y1 - y0) * 0.18f, ry1 = y1 - (y1 - y0) * 0.18f;
  const ImU32 blue = U32(kInfo, 0.9f * alpha), warm = U32(kAccent, 0.85f * alpha), edge = U32(kMuted, 0.75f * alpha), ink = U32(kText, 0.85f * alpha);
  dl->AddRectFilled(ImVec2(a.x, y0), ImVec2(a.x + W, y1), U32(kTrack, alpha), 2 * px);
  const auto slotEdge = [&](float x1) { Line(dl, ImVec2(x1, y0), ImVec2(x1, y1), edge, px, Stroke::Dotted); };
  const float gap = full * 0.01f, sw = W / 3, pollW = full * 0.035f, replyW = full * 0.14f;
  for (int i = 0; i < 3; ++i) {
    const float x = a.x + sw * float(i);
    dl->AddRectFilled(ImVec2(x, y0), ImVec2(x + pollW, y1), blue);
    dl->AddRectFilled(ImVec2(x + pollW + gap, ry0), ImVec2(x + pollW + gap + replyW, ry1), warm);
    StartMark(dl, ImVec2(x + pollW / 2, a.y), markH * 0.85f, timer, ink);
    slotEdge(x + sw);
  }
  if (playhead >= 0) {
    const float x = a.x + W * playhead;
    dl->AddLine(ImVec2(x, a.y), ImVec2(x, y1), U32(kText, 0.9f * alpha), 1.5f * px);
  }
}

// A mode card's state.
enum class CardState { Reading, Running, Switching, Leaving, Idle, Locked };
CardState ModeCardState(const DongleState& d, int m) {
  if (!d.extras) return CardState::Locked;
  if (!d.haveTiming) return CardState::Reading;
  if (d.modeNow == m && d.modeRequested == m) return CardState::Running;
  if (d.modeRequested == m) return CardState::Switching;
  if (d.modeNow == m) return CardState::Leaving;
  return CardState::Idle;
}

// The pin ("keep this mode on this dongle"): a round head on a needle, filled when pinned.
bool PinGlyph(const char* id, ImVec2 at, float s, bool pinned, const ImVec4& c) {
  ImGui::SetCursorScreenPos(at);
  const bool clicked = ImGui::InvisibleButton(id, ImVec2(s, s));
  const bool hover = ImGui::IsItemHovered();
  if (hover) ImGui::SetMouseCursor(ImGuiMouseCursor_Hand);
  ImDrawList* dl = ImGui::GetWindowDrawList();
  const float px = Px(), r = s * 0.24f;
  const ImVec2 head(at.x + s * 0.5f, at.y + s * 0.32f);
  const ImU32 col = U32(c, hover ? 1.f : pinned ? 0.95f : 0.6f);
  dl->AddLine(ImVec2(head.x, head.y + r), ImVec2(head.x, at.y + s * 0.95f), col, 1.5f * px);
  if (pinned) dl->AddCircleFilled(head, r, col, 16);
  else dl->AddCircle(head, r, col, 16, 1.5f * px);
  return clicked;
}

// The running cycle as a list of parts. The reads it comes from (0x2D every 2 s, the slots every 1 s) can
// disagree around a mode change, so nothing asserts: a sum above cycleUs scales the bar to the sum.
enum class Seg { Device, Join, Reserve, Rest };
struct CycleSeg { Seg kind; int slot; uint32_t us; std::string label; };
struct Cycle { std::vector<CycleSeg> segs; uint32_t total = 0; };
Cycle BuildCycle(const DongleState& d) {
  Cycle c;
  for (int i = 0; i < kSlots; ++i)
    if (d.slots[i].active) c.segs.push_back({Seg::Device, i, d.slotUs, std::to_string(i)});
  const bool reserve = d.haveRole && d.role == 0 && d.satMask && d.reserveUs > 0;
  c.segs.push_back({Seg::Join, -1, uint32_t(kJoinWindowUs), TR("join")});
  if (reserve) c.segs.push_back({Seg::Reserve, -1, uint32_t(d.reserveUs), d.satMask == 1 ? "R1" : d.satMask == 2 ? "R2" : "R"});
  uint32_t sum = 0;
  for (const auto& s : c.segs) sum += s.us;
  if (d.cycleUs > sum) c.segs.push_back({Seg::Rest, -1, d.cycleUs - sum, ""});
  c.total = std::max(sum, d.cycleUs);
  return c;
}

// Diagonal stripes over a rect (the repeater reserve).
void Stripes(ImDrawList* dl, ImVec2 a, ImVec2 b, const ImVec4& c, float fill, float line) {
  dl->AddRectFilled(a, b, U32(c, fill));
  Hatch(dl, a, b, U32(c, line), 5 * Px(), 1.2f * Px());
}

// A drawn tile: a big value and what the value is.
void TileAt(ImDrawList* dl, ImVec2 a, ImVec2 b, const char* value, const char* label, const ImVec4& color) {
  const float fs = ImGui::GetFontSize();
  Card(dl, a, b, kOff, 0.35f);
  ImGui::PushFont(nullptr, lh::ui::kLargeSize);
  const float big = ImGui::GetTextLineHeight();
  ImGui::PopFont();
  TextAt(dl, ImVec2(a.x + fs * 0.7f, a.y + fs * 0.5f), color, value, lh::ui::kLargeSize);
  TextAt(dl, ImVec2(a.x + fs * 0.7f, a.y + fs * 0.5f + big + fs * 0.1f), kMuted, label);
}

// Dims a drawn zone (its data is stale).
void DimZone(ImDrawList* dl, ImVec2 a, ImVec2 b) { dl->AddRectFilled(a, b, IM_COL32(17, 19, 25, 150)); }

}  // namespace

void Ui::Timing(const DongleState& d) {
  Title(TR("Timing"), Icon::Timing);
  if (!d.extras) {   // the nav item is hidden; this shows after switching dongles here
    Loadout(d, true);
    if (NeedsFirmware(TR("timing modes"))) page_ = Page::Firmware;
    return;
  }
  if (d.extras && !d.haveRole) {   // the role decides what this page is: wait for it
    ImGui::Spacing();
    WaitRow(now_);
    return;
  }
  if (d.haveRole && d.role == 1) { TimingForRepeater(d); return; }
  // live: 0x2D is read only while this is called
  Loadout(d, false);
  LiveCycle(d);
  TimingDevices(d);
}

// Zone A: a card per mode, like a loadout select: 3 (the default) and 1 (upstream's behaviour, kept for
// troubleshooting). Click a card to switch; the pin keeps the mode. Any other mode (set by another tool, such
// as `load.py timing 0`) shows as a notice under the cards, with the reset. oldFw: no timing modes (every card
// dimmed, nothing clickable).
void Ui::Loadout(const DongleState& d, bool oldFw) {
  const auto dongle = Current();
  Section(TR("LOADOUT"));
  ImGui::Spacing();
  ImDrawList* dl = ImGui::GetWindowDrawList();
  const float fs = ImGui::GetFontSize(), lh = ImGui::GetTextLineHeight(), fh = ImGui::GetFrameHeight(), px = Px(), tlh = TitleHeight();
  const float W = ImGui::GetContentRegionAvail().x, pad = fs * 0.6f, gap = fs * 0.8f;
  constexpr int modes[] = {3, 1};
  const float cw = std::min(fs * 20, (W - gap) / 2);
  const float glyphH = lh * 1.6f, ch = pad * 2 + tlh + lh + fs * 0.5f + glyphH + fs * 0.4f + fh;
  const ImVec2 p = ImGui::GetCursorScreenPos();
  const auto keepIt = keepModes_.find(d.serial);
  // a saved pin on a mode this page doesn't offer is ignored (treated as no pin)
  const int keep = keepIt != keepModes_.end() && TimingModeOffered(keepIt->second) ? keepIt->second : -1;
  for (size_t k = 0; k < 2; ++k) {
    const int m = modes[k];
    const ImVec2 a(p.x + float(k) * (cw + gap), p.y), b(a.x + cw, a.y + ch);
    const CardState st = oldFw ? CardState::Locked : ModeCardState(d, m);
    const bool clickable = !oldFw && (st == CardState::Idle || st == CardState::Leaving || st == CardState::Locked);
    ImGui::PushID(m);
    ImGui::SetCursorScreenPos(a);
    ImGui::SetNextItemAllowOverlap();
    const bool clicked = ImGui::InvisibleButton("card", ImVec2(cw, ch));
    const bool hover = ImGui::IsItemHovered() && clickable;
    if (hover) ImGui::SetMouseCursor(ImGuiMouseCursor_Hand);
    if (clicked && clickable) {
      if (st == CardState::Locked) {
        page_ = Page::Firmware;
      } else {
        dongle->SetTimingMode(m, Report(lh::i18n::Fmt(TR("Mode %d"), m)));
        if (keep >= 0) { keepModes_[d.serial] = m; knownDirty_ = true; }   // the pin follows the selection
      }
    }
    if (st == CardState::Locked && hover) ImGui::SetTooltip(TR("This dongle firmware has no timing modes"));
    // the card's edge carries the state
    const float alpha = st == CardState::Locked || st == CardState::Reading ? 0.45f : 1;
    if (oldFw) {
      dl->AddRectFilled(a, b, U32(lh::ui::CardColor()), fs * 0.5f);
      DashedRect(dl, a, b, U32(kOff, 0.5f), px);
    } else if (st == CardState::Running) {
      Card(dl, a, b, kGood, 1, 2);
      dl->AddRectFilled(a, b, U32(kGood, 0.06f), fs * 0.5f);
    } else if (st == CardState::Switching) {
      Card(dl, a, b, kInfo, 0.45f + 0.55f * float(0.5 + 0.5 * std::sin(now_ * 5)), 2);
    } else if (st == CardState::Leaving) {
      Card(dl, a, b, kGood, 0.5f, 2);
    } else {
      Card(dl, a, b, hover ? kAccent : kOff, hover ? 0.9f : st == CardState::Idle ? 0.45f : 0.3f, hover ? 1.5f : 1);
    }
    // number (title font) and badge; the word under them
    float y = a.y + pad;
    char num[4];
    std::snprintf(num, sizeof num, "%d", m);
    TextAt(dl, ImVec2(a.x + pad, y), st == CardState::Running ? kGood : kText, num, lh::ui::kTitleSize, alpha);
    if (const char* tag = ModeTag(m)) {
      const ImVec2 bs = BadgeSize(tag);
      Badge(dl, ImVec2(b.x - pad - bs.x, y + (tlh - bs.y) / 2), tag, kGood, alpha);
    }
    y += tlh;
    TextAt(dl, ImVec2(a.x + pad, y), kText, ModeWord(m), 0.f, alpha);
    y += lh;
    y += fs * 0.5f;
    CycleGlyph(dl, ImVec2(a.x + pad, y), ImVec2(b.x - pad, y + glyphH), m, st == CardState::Running ? float(std::fmod(now_, 1.0)) : -1.f, alpha);
    // footer: the state at the left, the pin at the right
    const float cy = b.y - pad - fh / 2;
    if (!oldFw) {
      if (st == CardState::Reading) {
        WaitDots(dl, ImVec2(a.x + pad, cy), fs * 0.22f, kOff, now_);
      } else if (st == CardState::Locked) {
        UpdateChip(dl, a.x + pad, cy);
      } else if (st == CardState::Running || st == CardState::Leaving) {
        const float r = fs * 0.3f, la = st == CardState::Running ? 1.f : 0.5f;
        if (st == CardState::Running && std::fmod(now_, 1.0) > 0.1) dl->AddCircleFilled(ImVec2(a.x + pad + r, cy), r * 1.8f, U32(kGood, 0.2f), 16);
        dl->AddCircleFilled(ImVec2(a.x + pad + r, cy), r, U32(kGood, la), 16);
        TextAt(dl, ImVec2(a.x + pad + r * 2 + fs * 0.45f, cy - lh / 2), kGood, TR("ON"), 0.f, la);
      } else if (st == CardState::Switching) {
        WaitDots(dl, ImVec2(a.x + pad, cy), fs * 0.18f, kInfo, now_);
        TextAt(dl, ImVec2(a.x + pad + fs * 1.7f, cy - lh / 2), kInfo, TR("SWITCHING"));
      }
      const bool pinned = keep == m;
      if (pinned || (d.modeRequested == m && st != CardState::Locked)) {
        const float s = lh * 1.2f;
        if (PinGlyph("pin", ImVec2(b.x - pad - s, cy - s / 2), s, pinned, pinned ? kAccent : kMuted)) {
          if (pinned) { keepModes_.erase(d.serial); Toast(TR("Pin removed"), false, 3); }
          else { keepModes_[d.serial] = m; Toast(lh::i18n::Fmt(TR("Mode %d pinned"), m), false, 3); }
          knownDirty_ = true;
        }
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", TR("Set again whenever this dongle connects"));
      }
    }
    ImGui::PopID();
  }
  ImGui::SetCursorScreenPos(p);
  ImGui::Dummy(ImVec2(W, ch));
  if (oldFw || !d.haveTiming) return;
  // under the cards: a mode this app doesn't offer, in effect or requested, and the reset
  const int lab = !TimingModeOffered(d.modeNow) && d.modeNow >= 0 ? d.modeNow
                  : !TimingModeOffered(d.modeRequested) && d.modeRequested >= 0 ? d.modeRequested : -1;
  const bool reset = (d.modeRequested >= 0 && d.modeRequested != kDefaultTimingMode) || (keep >= 0 && keep != kDefaultTimingMode);
  if (lab < 0 && !reset) return;
  const ImVec2 q = ImGui::GetCursorScreenPos();
  if (lab >= 0) {
    TextAt(dl, q, kWarn, d.modeNow == lab ? TR("Custom timing, set by another tool.") : TR("Custom timing requested by another tool."));
  }
  ImGui::SetCursorScreenPos(ImVec2(q.x, lab >= 0 ? q.y + lh + fs * 0.6f : q.y));
  if (reset) {
    char label[256];
    std::snprintf(label, sizeof label, TR("Reset to mode %d"), kDefaultTimingMode);
    if (SmallTint(label, kAccent)) {
      const bool hadPin = keepModes_.erase(d.serial) > 0;
      if (hadPin) knownDirty_ = true;
      if (d.modeRequested != kDefaultTimingMode) {
        const std::string what = lh::i18n::Fmt(TR("Mode %d"), kDefaultTimingMode);
        dongle->SetTimingMode(kDefaultTimingMode, [this, hadPin, what](bool ok, const std::string& msg) {
          Post(ok ? (hadPin ? lh::i18n::Fmt(TR("%s. Pin removed."), msg.c_str()) : msg) : lh::i18n::Fmt(TR("%s failed: %s"), what.c_str(), msg.c_str()), ok, 4);
        });
      } else if (hadPin) {
        Toast(TR("Pin removed"), false, 3);
      }
    }
  }
  if (!reset) ImGui::Dummy(ImVec2(W, 0));
}

// Zone B: the running cycle to scale and two tiles.
void Ui::LiveCycle(const DongleState& d) {
  const float fs = ImGui::GetFontSize(), lh = ImGui::GetTextLineHeight(), fh = ImGui::GetFrameHeight(), px = Px();
  Section(TR("LIVE CYCLE"));
  ImGui::Spacing();
  ImDrawList* dl = ImGui::GetWindowDrawList();
  const float W = ImGui::GetContentRegionAvail().x, gap = fs * 0.8f;
  const ImVec2 p = ImGui::GetCursorScreenPos();
  const bool stale = !d.haveTiming || Now() - d.timingTime > 12;
  ImGui::PushFont(nullptr, lh::ui::kLargeSize);
  const float big = ImGui::GetTextLineHeight();
  const float digits = ImGui::CalcTextSize("00000").x;   // (five digits fit)
  ImGui::PopFont();
  const float tileW = std::max(fs * 7, digits + fs * 1.6f), tileH = big + lh + fs * 1.1f;
  char v[32];
  // No device connected: no cycle to speak of (only the join beacon's tail, ~0.1 ms).
  const bool idle = d.joined == 0;
  if (d.haveTiming && d.cycleUs && !idle) std::snprintf(v, sizeof v, "%.0f", 1e6 / d.cycleUs); else std::snprintf(v, sizeof v, "-");
  TileAt(dl, p, ImVec2(p.x + tileW, p.y + tileH), v, TR("cycles/s"), kInfo);
  if (d.haveTiming && d.cycleUs && !idle) std::snprintf(v, sizeof v, "%.1f", d.cycleUs / 1000.0); else std::snprintf(v, sizeof v, "-");
  TileAt(dl, ImVec2(p.x + tileW + gap, p.y), ImVec2(p.x + tileW * 2 + gap, p.y + tileH), v, TR("ms"), kText);
  // the bar: tick labels above, the parts, the legend under
  const float bx0 = p.x + tileW * 2 + gap * 2.5f, bx1 = p.x + W, barW = bx1 - bx0;
  const float by0 = p.y + lh + fs * 0.25f, barH = lh + fh * 0.75f, by1 = by0 + barH;
  const float zoneH = std::max(tileH, by1 - p.y + fs * 0.4f + lh);
  if (!d.haveTiming) {
    WaitDots(dl, ImVec2(bx0, by0 + barH / 2), fs * 0.3f, kOff, now_);
  } else {
    const Cycle cyc = BuildCycle(d);
    const float k = cyc.total ? barW / float(cyc.total) : 0;
    TextAt(dl, ImVec2(bx0, p.y), kMuted, "0");
    const std::string right = Us(d.cycleUs);
    const float rw = ImGui::CalcTextSize(right.c_str()).x;
    TextAt(dl, ImVec2(bx1 - rw, p.y), kMuted, right.c_str());
    const auto age = lh::i18n::Fmt(TR("Read %.0f s ago"), std::max(0.0, Now() - d.timingTime));
    AreaTip(ImVec2(bx1 - rw, p.y), ImVec2(bx1, p.y + lh), age);
    dl->AddRectFilled(ImVec2(bx0, by0), ImVec2(bx1, by1), U32(kTrack), fs * 0.25f);
    float x = bx0;
    const float fillY0 = by0 + lh + fs * 0.05f;
    for (const auto& s : cyc.segs) {
      const float w = float(s.us) * k, x1 = x + w;
      const ImVec2 a(x, by0), b(x1, by1);
      std::string tip;
      char t[256];
      switch (s.kind) {
        case Seg::Device: {
          const float pollW = std::min(w * 0.12f, fs * 0.45f);
          const float ex = std::min(w, float(d.exAvgUs) * k), mx = std::min(w, float(d.exMaxUs) * k);
          dl->AddRectFilled(ImVec2(x, fillY0), ImVec2(x + std::max(ex, pollW), by1), U32(kAccent, 0.8f));
          dl->AddRectFilled(ImVec2(x, by0), ImVec2(x + pollW, by1), U32(kInfo, 0.95f));
          if (d.exMaxUs) dl->AddLine(ImVec2(x + mx, fillY0 - fs * 0.2f), ImVec2(x + mx, by1), U32(kText, 0.9f), 1.5f * px);
          tip = lh::i18n::Fmt(TR("%d  %s\nSlot width %s\nExchange %s\nLongest %s\nAnswer up to %d B"),
                              s.slot, DeviceLabel(d.slots[size_t(s.slot)]).c_str(), Us(d.slotUs).c_str(),
                              Us(d.exAvgUs).c_str(), Us(d.exMaxUs).c_str(), d.answerBytes);
          break;
        }
        case Seg::Join:
          dl->AddRectFilled(ImVec2(x + px, by0 + px), ImVec2(x1 - px, by1 - px), U32(kOff, 0.3f));
          tip = lh::i18n::Fmt(TR("Join window %s"), Us(s.us).c_str());
          break;
        case Seg::Reserve:
          Stripes(dl, ImVec2(x + px, by0 + px), ImVec2(x1 - px, by1 - px), kAccent, 0.2f, 0.7f);
          std::snprintf(t, sizeof t, "%s  %.0f %%", Us(s.us).c_str(), d.cycleUs ? 100.0 * s.us / d.cycleUs : 0.0);
          tip = t;
          break;
        case Seg::Rest: break;
      }
      if (s.kind != Seg::Rest && x > bx0) dl->AddLine(ImVec2(x, by0), ImVec2(x, by1), U32(ImVec4(0.067f, 0.075f, 0.098f, 1)), 1.5f * px);
      if (!s.label.empty()) {
        const float tw = ImGui::CalcTextSize(s.label.c_str()).x;
        if (tw + fs * 0.4f < w)
          TextAt(dl, ImVec2(s.kind == Seg::Device ? x + std::min(w * 0.12f, fs * 0.45f) + fs * 0.25f : x + (w - tw) / 2, by0 + fs * 0.05f),
                 s.kind == Seg::Reserve ? kAccent : s.kind == Seg::Join ? kMuted : kText, s.label.c_str());
      }
      if (!tip.empty()) AreaTip(a, b, tip);
      x = x1;
    }
    // under the bar: the legend
    const float ly = by1 + fs * 0.4f;
    {
      const float sw = fs * 1.2f, sh = lh * 0.6f, sy = ly + (lh - sh) / 2;
      float lx = bx0;
      const bool reserve = d.haveRole && d.role == 0 && d.satMask && d.reserveUs > 0;
      for (int kk = 0; kk < 5; ++kk) {
        if (kk == 4 && !reserve) break;
        const char* words[] = {TR("dongle"), TR("device answers"), TR("longest"), TR("new devices"), TR("repeater")};
        const ImVec2 a(lx, sy), b(lx + sw, sy + sh);
        if (kk == 0) dl->AddRectFilled(ImVec2(a.x + sw * 0.35f, a.y), ImVec2(a.x + sw * 0.65f, b.y), U32(kInfo, 0.95f));
        else if (kk == 1) dl->AddRectFilled(a, b, U32(kAccent, 0.8f));
        else if (kk == 2) dl->AddLine(ImVec2(a.x + sw / 2, a.y - px), ImVec2(a.x + sw / 2, b.y + px), U32(kText, 0.9f), 1.5f * px);
        else if (kk == 3) dl->AddRectFilled(a, b, U32(kOff, 0.3f));
        else Stripes(dl, a, b, kAccent, 0.2f, 0.7f);
        TextAt(dl, ImVec2(b.x + fs * 0.35f, ly), kMuted, words[kk]);
        lx = b.x + fs * 0.35f + ImGui::CalcTextSize(words[kk]).x + fs * 1.2f;
      }
    }
    if (!stale) {   // the playhead: once a second (real cycles are far too fast to show)
      const float hx = bx0 + barW * float(std::fmod(now_, 1.0));
      dl->AddLine(ImVec2(hx, by0 - fs * 0.2f), ImVec2(hx, by1 + fs * 0.2f), U32(kText, 0.85f), 1.5f * px);
    }
  }
  const float zoneEnd = p.y + zoneH;
  if (stale && d.haveTiming) DimZone(dl, p, ImVec2(p.x + W, zoneEnd));
  ImGui::SetCursorScreenPos(p);
  ImGui::Dummy(ImVec2(W, zoneEnd - p.y));
}

// Zone C: one row per paired device: signal and loss (hover a loss bar: each mode's average this session).
void Ui::TimingDevices(const DongleState& d) {
  const float fs = ImGui::GetFontSize(), lh = ImGui::GetTextLineHeight(), fh = ImGui::GetFrameHeight();
  Section(TR("DEVICES"));
  ImGui::Spacing();
  if (d.paired == 0) {
    ImGui::TextDisabled(TR("Nothing paired"));
    return;
  }
  ImDrawList* dl = ImGui::GetWindowDrawList();
  const float W = ImGui::GetContentRegionAvail().x;
  const ImVec2 p = ImGui::GetCursorScreenPos();
  const float xSig = p.x + fs * 1.6f, xIcon = p.x + fs * 3.4f, xNum = xIcon + lh + fs * 0.4f, xName = xNum + fs * 1.4f;
  const float lossTextW = fs * 4, rest = W - (xName - p.x) - lossTextW - fs * 2;
  const float nameW = std::clamp(rest * 0.45f, fs * 8, fs * 16), lossW = std::clamp(rest - nameW, fs * 8, fs * 17);
  const float xBar = xName + nameW + fs * 0.5f, xLossT = xBar + lossW + fs * 0.6f, xEnd = xLossT + lossTextW;
  TextCentered(dl, ImVec2(xSig, p.y + lh / 2), kMuted, TR("signal"));
  TextAt(dl, ImVec2(xBar, p.y), kMuted, TR("loss"));
  const float rowY0 = p.y + lh + fs * 0.3f, rowH = fh;
  const auto meansIt = modeMeans_.find(d.serial);
  int n = 0;
  for (int i = 0; i < kSlots; ++i) {
    const auto& s = d.slots[i];
    if (!s.used) continue;
    const float y0 = rowY0 + float(n++) * rowH, cy = y0 + rowH / 2, dim = s.active ? 1.f : 0.45f;
    if (s.active) {
      SignalPill(dl, ImVec2(xSig, cy), s.rssiDongle, lh * 0.75f);
      char t[256];
      std::snprintf(t, sizeof t, TR("%d dBm"), s.rssiDongle);
      AreaTip(ImVec2(p.x, y0), ImVec2(xIcon - fs * 0.2f, y0 + rowH), t);
    }
    lh::ui::DrawIcon(dl, Icon::Tracker, ImVec2(xIcon + lh / 2, cy), lh, U32(s.active ? kText : kOff, s.active ? 0.85f : 0.6f));
    char num[8];
    std::snprintf(num, sizeof num, "%d", i);
    TextAt(dl, ImVec2(xNum, cy - lh / 2), kMuted, num, 0.f, dim);
    const std::string name = DeviceLabel(s);
    dl->PushClipRect(ImVec2(xName, y0), ImVec2(xName + nameW, y0 + rowH), true);
    TextAt(dl, ImVec2(xName, cy - lh / 2), s.active ? kText : kOff, name.c_str());
    dl->PopClipRect();
    if (ImGui::CalcTextSize(name.c_str()).x > nameW) AreaTip(ImVec2(xName, y0), ImVec2(xName + nameW, y0 + rowH), name);
    const ImVec2 ba(xBar, cy - lh * 0.38f), bb(xBar + lossW, cy + lh * 0.38f);
    if (!s.active) {
      dl->AddRectFilled(ba, bb, U32(kTrack, 0.6f), (bb.y - ba.y) * 0.3f);
      TextAt(dl, ImVec2(ba.x + fs * 0.5f, cy - lh / 2), kOff, TR("off"));
      continue;
    }
    LossBar(dl, ba, bb, s.lossPercent, s.lossPercent);
    if (s.lossPercent >= 0) {
      char t[16];
      std::snprintf(t, sizeof t, "%.0f %%", s.lossPercent);
      TextAt(dl, ImVec2(xLossT, cy - lh / 2), LossColor(s.lossPercent), t);
      // the mode scoreboard: this session's average loss per mode in effect
      std::string tip;
      char t2[256];
      std::snprintf(t2, sizeof t2, TR("Loss %.1f %%"), s.lossPercent);
      tip = t2;
      if (meansIt != modeMeans_.end())
        for (int m : {3, 1})
          if (meansIt->second.n[m][size_t(i)] >= 5) {
            std::snprintf(t2, sizeof t2, TR("\nMode %d average %.1f %%  (%d s)"), m, meansIt->second.sum[m][size_t(i)] / meansIt->second.n[m][size_t(i)],
                          meansIt->second.n[m][size_t(i)]);
            tip += t2;
          }
      AreaTip(ImVec2(xBar, y0), ImVec2(xEnd, y0 + rowH), tip);
    }
  }
  const float zoneEnd = rowY0 + float(n) * rowH;
  ImGui::SetCursorScreenPos(p);
  ImGui::Dummy(ImVec2(W, zoneEnd - p.y));
}

// A dongle in the repeater role follows the main's cycle: the timing mode is set on the main. The page shows
// where the timing lives and the jump to the main.
void Ui::TimingForRepeater(const DongleState& d) {
  const auto& all = manager_.Dongles();
  ImDrawList* dl = ImGui::GetWindowDrawList();
  const float fs = ImGui::GetFontSize(), lh = ImGui::GetTextLineHeight(), px = Px(), tlh = TitleHeight();
  ImGui::Spacing();
  ImGui::Spacing();
  if (d.roleRunning != d.role) {   // the role change hasn't taken effect yet
    WaitRow(now_);
    return;
  }
  const auto main = FindByNetBase(all, d.mainBase, d.serial);
  const DongleState m = main ? main->Snapshot() : DongleState{};
  const float W = ImGui::GetContentRegionAvail().x, bw = fs * 11, bh = fs * 2.6f + tlh + lh * 2 + fs * 0.8f, gap = fs * 16;
  const ImVec2 p = ImGui::GetCursorScreenPos();
  const float x0 = p.x + std::max(0.f, (W - bw * 2 - gap) / 2), x1 = x0 + bw + gap;
  NodeCard(dl, ImVec2(x0, p.y), ImVec2(x0 + bw, p.y + bh), kAccent, TR("REPEATER"), RName(d.satId) + "  " + Short4(d.serial),
           nullptr, TR("(this PC)"), nullptr, Icon::Repeater);
  if (main) {
    NodeCard(dl, ImVec2(x1, p.y), ImVec2(x1 + bw, p.y + bh), kInfo, TR("MAIN"), Short4(m.serial), nullptr,
             m.haveTiming ? ModeLabel(m.modeNow) : TR("(this PC)"));
  } else if (d.mainBase && d.satSynced) {
    char nbHex[16];
    std::snprintf(nbHex, sizeof nbHex, "%08X", d.mainBase);
    NodeCard(dl, ImVec2(x1, p.y), ImVec2(x1 + bw, p.y + bh), kInfo, TR("REMOTE MAIN"), nbHex, nullptr, TR("Wireless"), nullptr, Icon::Wireless);
  } else {
    NodeCard(dl, ImVec2(x1, p.y), ImVec2(x1 + bw, p.y + bh), kInfo, TR("REMOTE MAIN"), "", nullptr, nullptr, TR("Wireless"), Icon::Wireless);
  }
  // the arrow: the repeater follows the main's cycle
  const bool linked = main || d.satSynced;
  const float ay = p.y + bh / 2, ax0 = x0 + bw + fs * 0.8f, ax1 = x1 - fs * 0.8f;
  const ImVec4 ac = linked ? kAccent : kOff;
  if (linked) dl->AddLine(ImVec2(ax0, ay), ImVec2(ax1 - fs * 0.6f, ay), U32(ac), 3 * px);
  else Line(dl, ImVec2(ax0, ay), ImVec2(ax1 - fs * 0.6f, ay), U32(ac, 0.6f), 2 * px, Stroke::Dashed);
  Arrowhead(dl, ImVec2(ax1, ay), 1, 0, fs * 0.8f, U32(ac, linked ? 1.f : 0.6f));
  TextCentered(dl, ImVec2((ax0 + ax1) / 2, ay - fs * 1.1f), kMuted, TR("follows the cycle"));
  ImGui::SetCursorScreenPos(p);
  ImGui::Dummy(ImVec2(W, bh));
  ImGui::Spacing();
  ImGui::Spacing();
  if (main) {
    const float bw2 = fs * 13;
    ImGui::SetCursorScreenPos(ImVec2(x0 + (bw * 2 + gap - bw2) / 2, ImGui::GetCursorScreenPos().y));
    if (TintButton(TR("Show main's timing"), kInfo, bw2)) dongle_ = m.serial;
  } else {
    const char* t = TR("Timing is set on the main.");
    ImGui::SetCursorScreenPos(ImVec2(x0 + (bw * 2 + gap - ImGui::CalcTextSize(t).x) / 2, ImGui::GetCursorScreenPos().y));
    ImGui::TextColored(kMuted, "%s", t);
  }
}

void Ui::Firmware(const DongleState& d) {
  Title(TR("Firmware"), lh::ui::Icon::Chip);
  const auto dongle = Current();
  if (ImGui::BeginTable("fw", 2, ImGuiTableFlags_SizingStretchProp | ImGuiTableFlags_RowBg)) {
    const auto row = [](const char* a, const std::string& b) {
      ImGui::TableNextRow();
      ImGui::TableNextColumn(); ImGui::TextDisabled("%s", a);
      ImGui::TableNextColumn(); ImGui::TextUnformatted(b.c_str());
    };
    char t[256];
    row(TR("Dongle"), d.serial);
    const auto firmware = lh::i18n::Fmt(TR("%d (%s%s%s)"), d.firmware, BoardName(d.board, d.softdeviceVariant).c_str(),
                                        d.bank == 1 ? TR(", bank A") : d.bank == 2 ? TR(", bank B") : "",
                                        d.watchdog ? TR(", watchdog") : "");
    row(TR("Firmware"), firmware);
    row(TR("Up for"), Uptime(d.uptimeMs));
    std::snprintf(t, sizeof t, "0x%X", d.resetReason);
    row(TR("Last reset"), d.resetReason == 0 ? TR("power on") : d.resetReason & 1 ? TR("reset pin") : d.resetReason & 4 ? TR("software") : d.resetReason & 2 ? TR("watchdog") : t);
    std::snprintf(t, sizeof t, "%u%s", d.joinsHeard, "");
    row(TR("Join requests heard"), t);
    if (d.crashCount) {
      std::snprintf(t, sizeof t, TR("%u (last: type %u at 0x%08X)"), d.crashCount, d.crashType, d.crashPc);
      row(TR("Crashes"), t);
    } else {
      row(TR("Crashes"), TR("none"));
    }
    ImGui::EndTable();
  }
  ImGui::Spacing();
  if (BigButton(TR("Restart dongle"), ImGui::GetFontSize() * 12)) ImGui::OpenPopup(TR("Restart?"));
  if (d.crashCount) {
    ImGui::SameLine();
    if (BigButton(TR("Clear crash record"), ImGui::GetFontSize() * 12)) dongle->ClearCrash(Report(TR("Clear crash record")));
  }
  if (Confirm(TR("Restart?"), TR("Every device drops for a moment"))) dongle->Reset(Report(TR("Restart")));

  ImGui::Spacing();
  ImGui::SeparatorText(TR("Update"));
  const auto* board = d.FirmwareBoard();
  if (d.board < 0) {
    ImGui::TextDisabled(TR("Waiting for dongle information"));
  } else if (d.ValveSingleImage()) {
    ImGui::TextWrapped(TR("Update it from openhouse-installer: Update Devices"));
  } else if (d.Banked()) {
    // Updates itself: the packaged firmware (its board's zip) for the bank that isn't running.
    const fs::path dir = PackagedDongleDir();
    const bool have = board && !dir.empty() && lh::dongle_firmware::Has(dir, *board);
    if (!board) ImGui::TextColored(kWarn, "%s", d.softdeviceVariant ? lh::i18n::Fmt(TR("No firmware package for board #%d (SoftDevice)"), d.board).c_str()
                                                    : lh::i18n::Fmt(TR("No firmware package for board #%d"), d.board).c_str());
    else if (!have) ImGui::TextColored(kWarn, TR("Firmware not found next to the app"));
    else ImGui::TextDisabled("%s", lh::doorman_boards::ZipName(*board).c_str());
    ImGui::BeginDisabled(!have || updating_);
    if (TintButton(updating_ ? TR("Updating...") : TR("Update"), kAccent, ImGui::GetFontSize() * 12)) ImGui::OpenPopup(TR("Update?"));
    ImGui::EndDisabled();
    if (have && Confirm(TR("Update?"), TR("Every device drops for a few seconds")))
      StartBankUpdate(dongle, dir, *board, lh::doorman_boards::BankEntry(d.bank));
  } else {
    // Older firmware: through its bootloader, from a file (the install image in its board's zip).
    if (board)
      ImGui::TextWrapped(TR("Pick %s from %s"), lh::doorman_boards::InstallEntry(*board), lh::doorman_boards::ZipName(*board).c_str());
    ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x - ImGui::GetFontSize() * 13);
    ImGui::InputTextWithHint("##uf2", d.NordicDfu() ? TR("path to the .hex file") : TR("path to the .uf2 file"), firmwarePath_, sizeof firmwarePath_);
    ImGui::SameLine();
    const bool exists = firmwarePath_[0] && fs::exists(fs::u8path(firmwarePath_));
    ImGui::BeginDisabled(!exists || updating_);
    if (TintButton(updating_ ? TR("Updating...") : TR("Update"), kAccent, -1)) ImGui::OpenPopup(TR("Update?"));
    ImGui::EndDisabled();
    if (Confirm(TR("Update?"), TR("Every device drops for about 10 s"))) StartUpdate(dongle, firmwarePath_, d.NordicDfu());
  }
  {
    std::lock_guard lock(updateMutex_);
    if (!updateStatus_.empty()) ImGui::TextColored(updateError_ ? kBad : updating_ ? kInfo : kGood, "%s", updateStatus_.c_str());
  }
  if (dongle && d.role != 1) UsbSection({dongle}, {d}, false);
}

// Compatibility mode: fewer slots and USB interfaces, for USB hubs and controllers that can't carry every radio's
// endpoints. Turning it on asks first; the dongles restart either way.
void Ui::UsbSection(const std::vector<std::shared_ptr<Dongle>>& dongles, const std::vector<DongleState>& states, bool receiver) {
  if (dongles.empty()) return;
  ImGui::Spacing();
  ImGui::SeparatorText(TR("USB"));
  bool old = false, on = false, failsafe = false;
  for (const auto& d : states) {
    old |= d.firmware < 0x005A;
    on |= d.compat;
    failsafe |= d.usbMode == 2;
  }
  if (old) {
    ImGui::TextDisabled("%s", TR("Update the firmware to use Compatibility Mode"));
    compatAsk_ = false;
    return;
  }
  bool box = on;
  if (ImGui::Checkbox(TR("Compatibility Mode"), &box)) {
    if (box) compatAsk_ = true;
    else for (const auto& d : dongles) d->SetCompat(false, Report(TR("Compatibility Mode")));
  }
  if (on) ImGui::TextDisabled("%s", receiver ? TR("4 slots per radio. Slots 4-9 are off, their devices stay paired.")
                                             : TR("4 slots. Slots 4-9 are off, their devices stay paired."));
  if (failsafe) {
    ImGui::PushTextWrapPos(0);
    ImGui::TextColored(kBad, "%s", on ? TR("USB fail-safe: the USB controller it's on isn't stable. Move it to another USB port or hub.")
                                      : TR("USB fail-safe: the USB controller it's on isn't stable. Move it to another USB port or hub, or turn on Compatibility Mode."));
    ImGui::PopTextWrapPos();
  }
  if (std::exchange(compatAsk_, false)) ImGui::OpenPopup(TR("Turn on Compatibility Mode?"));
  if (Confirm(TR("Turn on Compatibility Mode?"),
              receiver ? TR("This will reduce the slots per radio from 10 to 4 to improve compatibility with USB hubs. Are you sure?")
                       : TR("This will reduce the slots from 10 to 4 to improve compatibility with USB hubs. Are you sure?")))
    for (const auto& d : dongles) d->SetCompat(true, Report(TR("Compatibility Mode")));
}

// A dongle (or a receiver's radio) in its USB fail-safe: once each time, which one and the two ways out. Enable takes
// the user to where the setting is (the dongle's or the receiver's Firmware page), so they know where to turn it off.
void Ui::FailsafePopup() {
  std::set<std::string> now;
  std::string key, name;
  bool compat = false;
  for (const auto& d : manager_.Dongles()) {
    const DongleState st = d->Snapshot();
    if (st.usbMode != 2) continue;
    const std::string k = st.ReceiverRadio() ? kReceiver + st.hub : st.serial;
    now.insert(k);
    if (key.empty() && !failsafeAcked_.count(k)) {
      key = k;
      name = st.ReceiverRadio() ? BoardName(st.board, st.softdeviceVariant) : TR("Dongle") + std::string(" ") + ShortSerial(st.serial);
      compat = st.compat;
    }
  }
  for (auto it = failsafeAcked_.begin(); it != failsafeAcked_.end();)   // out of it: warned again next time
    it = now.count(*it) ? std::next(it) : failsafeAcked_.erase(it);
  const char* id = TR("USB fail-safe");
  if (!key.empty() && failsafeKey_.empty()) {
    failsafeKey_ = key;
    failsafeName_ = name;
    failsafeCompat_ = compat;
    ImGui::OpenPopup(id);
  }
  if (!ImGui::BeginPopupModal(id, nullptr, ImGuiWindowFlags_AlwaysAutoResize)) return;
  ImGui::PushTextWrapPos(ImGui::GetFontSize() * 28);
  ImGui::TextWrapped("%s", lh::i18n::Fmt(failsafeCompat_
                                             ? TR("%s is in fail-safe mode because the USB controller it's connected to isn't stable. "
                                                  "Move it to another USB port or hub.")
                                             : TR("%s is in fail-safe mode because the USB controller it's connected to isn't stable. "
                                                  "Move it to another USB port or hub, or enable Compatibility Mode."),
                                         failsafeName_.c_str()).c_str());
  ImGui::PopTextWrapPos();
  ImGui::Spacing();
  const float h = ImGui::GetFrameHeight() * 1.5f;
  const char* enable = TR("Enable Compatibility Mode");
  bool close = false;
  if (ImGui::Button(TR("Ok"), ImVec2(ImGui::GetFontSize() * 7, h))) close = true;
  if (!failsafeCompat_) ImGui::SameLine();
  if (!failsafeCompat_ && ImGui::Button(enable, ImVec2(FitWidth(ImGui::GetFontSize() * 12, {enable}), h))) {
    dongle_ = failsafeKey_;
    page_ = Page::Firmware;
    compatAsk_ = true;
    close = true;
  }
  if (close) {
    failsafeAcked_.insert(failsafeKey_);
    failsafeKey_.clear();
    ImGui::CloseCurrentPopup();
  }
  ImGui::EndPopup();
}

// The package's firmwares/dongle/ (one zip per board): this app runs from the package's apps/, or its root.
fs::path Ui::PackagedDongleDir() {
  std::error_code ec;
#ifdef _WIN32
  wchar_t self[MAX_PATH * 2]{};
  GetModuleFileNameW(nullptr, self, DWORD(std::size(self)));
  const fs::path dir = fs::path(self).parent_path();
#else
  fs::path dir = fs::read_symlink("/proc/self/exe", ec).parent_path();
  if (ec) dir = fs::current_path();
#endif
  for (const fs::path& base : {dir, dir.parent_path()}) {
    const fs::path p = base / "firmwares" / "dongle";
    if (fs::is_directory(p, ec)) return p;
  }
  return {};
}

// Updates itself: the image for the bank that isn't running goes over USB (lh/dongle_bank.hpp).
void Ui::StartBankUpdate(std::shared_ptr<Dongle> dongle, const fs::path& dir, const lh::doorman_boards::Board& board,
                         const std::string& entry) {
  if (updating_) return;
  if (updater_.joinable()) updater_.join();
  const auto set = [this](const std::string& s, bool error = false) {
    std::lock_guard lock(updateMutex_);
    updateStatus_ = s;
    updateError_ = error;
  };
  std::vector<uint8_t> image;
  if (!lh::dongle_firmware::Read(dir, board, entry, &image) || image.size() < 1024) {
    set(lh::i18n::Fmt(TR("Can't read %s from %s"), entry.c_str(), lh::doorman_boards::ZipName(board).c_str()), true);
    return;
  }
  updating_ = true;
  set(TR("Writing the firmware..."));
  dongle->BankUpdate(std::move(image),
                     [set](float f) { char t[256]; std::snprintf(t, sizeof t, TR("Writing the firmware... %d%%"), int(f * 100)); set(t); },
                     [this, set](bool ok, const std::string& message) { set(ok ? message : lh::i18n::Fmt(TR("Update failed: %s"), message.c_str()), !ok); updating_ = false; });
}

void Ui::StartUpdate(std::shared_ptr<Dongle> dongle, const std::string& file, bool nordicDfu) {
  if (updating_) return;
  if (updater_.joinable()) updater_.join();
  updating_ = true;
  const auto set = [this](const std::string& s, bool error = false) {
    std::lock_guard lock(updateMutex_);
    updateStatus_ = s;
    updateError_ = error;
  };
  set(TR("Putting the dongle in update mode..."));
  if (nordicDfu) {
    updater_ = std::thread([this, dongle, file, set] {
      lh::dfu::Image image;
      std::string error;
      if (!lh::dfu::LoadHex(file, 0x1000, 0xDA000, &image, &error) || image.base != 0x1000) {
        set(error.empty() ? TR("This file isn't built for this dongle.") : lh::i18n::Fmt(TR("Can't use this file: %s"), error.c_str()), true);
        updating_ = false;
        return;
      }
      const auto before = lh::dfu::FindBootloaderPorts();
      dongle->EnterBootloader(nullptr);
      std::string port;
      for (const double until = Now() + 20; Now() < until && port.empty();) {
        std::this_thread::sleep_for(std::chrono::milliseconds(250));
        for (const auto& p : lh::dfu::FindBootloaderPorts())
          if (std::find(before.begin(), before.end(), p) == before.end()) port = p;
      }
      if (port.empty()) { set(TR("The DFU bootloader didn't show up. Press the dongle's RESET button and try again."), true); updating_ = false; return; }
      std::this_thread::sleep_for(std::chrono::milliseconds(500));  // let the port settle
      const bool ok = lh::dfu::Flash(port, image, [&](float f) {
        char text[256];
        std::snprintf(text, sizeof text, TR("Sending firmware... %d%%"), int(f * 100));
        set(text);
      }, &error);
      set(ok ? TR("Done: the dongle restarts with the new firmware.") : lh::i18n::Fmt(TR("Update failed: %s"), error.c_str()), !ok);
      updating_ = false;
    });
    return;
  }
  updater_ = std::thread([this, dongle, file, set] {
    const auto before = Uf2Drives();
    dongle->EnterBootloader(nullptr);
    const double until = Now() + 20;
    fs::path drive;
    while (Now() < until && drive.empty()) {
      std::this_thread::sleep_for(std::chrono::milliseconds(250));
      for (const auto& d : Uf2Drives())
        if (std::find(before.begin(), before.end(), d) == before.end() || before.size() == 0) drive = d;
    }
    if (drive.empty()) {
      set(TR("The update drive didn't show up. If it appeared but isn't mounted, mount it and copy the file onto it yourself."), true);
      updating_ = false;
      return;
    }
    set(lh::i18n::Fmt(TR("Copying onto %s..."), lh::platform::PathUtf8(drive).c_str()));
    std::error_code ec;
    fs::copy_file(fs::u8path(file), drive / fs::u8path(file).filename(), fs::copy_options::overwrite_existing, ec);
    std::error_code gone;
    if (ec && fs::exists(drive, gone)) {   // the drive leaves as the dongle restarts: that's success
      set(lh::i18n::Fmt(TR("Copy failed: %s"), ec.message().c_str()), true);
    } else {
      set(TR("Done: the dongle restarts with the new firmware."));
    }
    updating_ = false;
  });
}

void Ui::About() {
  Title(TR("About"), lh::ui::Icon::About);
  ImGui::TextWrapped(TR("Doorman Dongle Manager"));
  ImGui::Spacing();
  ImGui::TextWrapped(TR("One device per slot"));
  ImGui::Spacing();
  ImGui::TextDisabled(TR("openhouse %s"), lh::kVersion);
  if (ImGui::Button(TR("Release page"))) overlay::UpdateCheck::OpenReleasesPage();

}

}  // namespace openhouse::dongle
