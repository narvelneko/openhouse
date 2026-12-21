// doorman-dongle-manager: the Doorman Dongle Manager. The dongles plugged in, what's paired to
// each of their eight slots, pairing into a slot and unpairing, the radio's live performance,
// its channels and the dongle firmware. A desktop window (Windows, Linux), in the look of
// openhouse-overlay; it works with or without the openhouse driver running (with it, device
// names come from the driver's telemetry).
//
//   OPENHOUSE_DONGLE_SNAPSHOT=FILE.ppm  (testing) the frame after ~3 s goes to FILE, then exit
//   OPENHOUSE_DONGLE_FAKE_RECEIVER=N  (testing) a NekoVR receiver with N stand-in radios
//   OPENHOUSE_DONGLE_PAGE=slots|radio|channels|firmware|about  (testing) the page shown first
//   OPENHOUSE_DONGLE_FAKE_USB=compat|failsafe  (testing, with the fake receiver) compatibility mode, or the USB fail-safe
//   --failsafe OHDG-...  started by the driver for a dongle in its USB fail-safe: that dongle picked (nothing when
//                        the manager is open already: it shows the warning itself)
//   OPENHOUSE_DONGLE_FAKE_ANTENNA=1  (testing, with FAKE_RECEIVER=0) the stand-in is a Doorman Dongle with an antenna switch
//   OPENHOUSE_DONGLE_SCROLL_END=1  (testing) the page scrolled to its end
#include <GLFW/glfw3.h>
#include <imgui.h>
#include <backends/imgui_impl_glfw.h>
#include <backends/imgui_impl_opengl2.h>

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <thread>
#include <vector>

#ifdef _WIN32
#include <windows.h>
#else
#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>
#endif
#include <string>

#include "common/crash_log.hpp"
#include "platform/platform.hpp"
#include "common/desktop_identity.hpp"
#include "common/ui_fonts.hpp"
#include "common/ui_sharp_text.hpp"
#include "common/ui_scale.hpp"
#include "dongle_logo_rgba.h"
#include "logo_rgba.h"
#include "ui.hpp"

namespace {
using openhouse::overlay::kLogoRgba;
using openhouse::overlay::kLogoSize;

bool SnapshotDue(int frame, int w, int h) {
  const char* path = std::getenv("OPENHOUSE_DONGLE_SNAPSHOT");
  // OPENHOUSE_DONGLE_SNAPSHOT_FRAMES: frames to wait (180 by default), for the radio stats to settle.
  static const int wait = std::getenv("OPENHOUSE_DONGLE_SNAPSHOT_FRAMES") ? std::atoi(std::getenv("OPENHOUSE_DONGLE_SNAPSHOT_FRAMES")) : 180;
  if (!path || frame < wait) return false;
  std::vector<unsigned char> rgb(size_t(w) * h * 3);
  glPixelStorei(GL_PACK_ALIGNMENT, 1);
  glReadPixels(0, 0, w, h, GL_RGB, GL_UNSIGNED_BYTE, rgb.data());
  if (FILE* f = std::fopen(path, "wb")) {
    std::fprintf(f, "P6\n%d %d\n255\n", w, h);
    for (int y = h - 1; y >= 0; --y) std::fwrite(rgb.data() + size_t(y) * w * 3, 1, size_t(w) * 3, f);
    std::fclose(f);
  }
  return true;
}

GLuint UploadRgba(const uint8_t* rgba, int w, int h) {
  GLuint texture = 0;
  glGenTextures(1, &texture);
  glBindTexture(GL_TEXTURE_2D, texture);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
  glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
  glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, w, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, rgba);
  return texture;
}
}  // namespace

namespace {
// True for the first manager running (held until exit).
bool FirstInstance() {
#ifdef _WIN32
  CreateMutexW(nullptr, FALSE, L"Local\\openhouse-doorman-dongle-manager");
  return GetLastError() != ERROR_ALREADY_EXISTS;
#else
  const std::string path = lh::platform::DataDirectory() + "/doorman-dongle-manager.lock";
  const int fd = open(path.c_str(), O_RDWR | O_CREAT | O_CLOEXEC, 0644);
  return fd < 0 || flock(fd, LOCK_EX | LOCK_NB) == 0;   // (kept open)
#endif
}
}  // namespace

int main(int argc, char** argv) {
  std::string failsafe;
  for (int i = 1; i + 1 < argc; ++i)
    if (std::string(argv[i]) == "--failsafe") failsafe = argv[i + 1];
  if (!FirstInstance() && !failsafe.empty()) return 0;
  lh::crash::Install("doorman-dongle-manager");
  if (!glfwInit()) { std::fprintf(stderr, "doorman-dongle-manager: no display\n"); return 1; }
  constexpr int kBaseW = 1180, kBaseH = 760;
  const bool snapshot = std::getenv("OPENHOUSE_DONGLE_SNAPSHOT") != nullptr;
  lh::ui::ScaleChoice scaleChoice = lh::ui::LoadScaleChoice();
  float activeScale = lh::ui::ResolveScale(scaleChoice, kBaseW, kBaseH, "OPENHOUSE_DONGLE_SCALE", snapshot);
  lh::ui::DesktopIdentity("doorman-dongle-manager", "dongle-manager.png", "Doorman Dongle Manager");   // Wayland: the icon comes from the menu entry of that name
  GLFWwindow* window = lh::ui::CreateFixedAspectWindow(kBaseW, kBaseH, activeScale, "Doorman Dongle Manager");
  if (!window) { std::fprintf(stderr, "doorman-dongle-manager: can't open a window\n"); glfwTerminate(); return 1; }
  bool scaleDirty = false, scaleSave = false;
  glfwSetWindowUserPointer(window, &scaleDirty);
  glfwSetWindowContentScaleCallback(window, [](GLFWwindow* w, float, float) {
    if (auto* dirty = static_cast<bool*>(glfwGetWindowUserPointer(w))) *dirty = true;
  });
  glfwMakeContextCurrent(window);
  glfwSwapInterval(1);
  // The logo with a dongle badge (tools/make-app-icons.py).
  GLFWimage icon{openhouse::dongle::kDongleLogoSize, openhouse::dongle::kDongleLogoSize,
                 const_cast<unsigned char*>(openhouse::dongle::kDongleLogoRgba)};
  glfwSetWindowIcon(window, 1, &icon);
  ImGui::CreateContext();
  lh::ui::SharpTextSetUp();
  lh::ui::AppFonts fonts;
  openhouse::dongle::Ui::SetUpImGui(activeScale);
  ImGui_ImplGlfw_InitForOpenGL(window, true);
  ImGui_ImplOpenGL2_Init();
  int rc = 0;
  {
    openhouse::dongle::Ui ui;
    if (!failsafe.empty()) ui.Focus(failsafe);
    ui.SetLogo(UploadRgba(kLogoRgba, kLogoSize, kLogoSize));
    if (!snapshot) {
      ui.SetScaleDrawer([&] {
        if (lh::ui::DrawScaleCombo("##scale", scaleChoice, activeScale, kBaseW, kBaseH, window)) {
          scaleDirty = true;
          scaleSave = true;
        }
      });
    }
    double next = glfwGetTime();
    int frame = 0;
    while (!glfwWindowShouldClose(window)) {
      // 60 frames a second at most, 20 unfocused, none minimized (as openhouse-overlay)
      if (glfwGetWindowAttrib(window, GLFW_ICONIFIED)) {
        glfwWaitEventsTimeout(0.25);
        ui.Poll(glfwGetTime());
        continue;
      }
      const double interval = glfwGetWindowAttrib(window, GLFW_FOCUSED) ? 1.0 / 60 : 1.0 / 20;
      const double wait = next + interval - glfwGetTime();
      // Wait on the window's events, not a sleep: Windows hears a click (a drag starting) at once.
      if (wait > 0) glfwWaitEventsTimeout(wait);
      else glfwPollEvents();
      next = glfwGetTime();
      if (scaleDirty && !snapshot) {
        scaleDirty = false;
        const float nextScale = lh::ui::ResolveScale(scaleChoice, kBaseW, kBaseH, "OPENHOUSE_DONGLE_SCALE", false, window);
        if (std::fabs(nextScale - activeScale) > 0.001f) {
          activeScale = nextScale;
          lh::ui::ApplyWindowScale(window, kBaseW, kBaseH, activeScale);
          openhouse::dongle::Ui::SetUpImGui(activeScale);
        }
        if (scaleSave) {
          lh::ui::SaveScaleChoice(scaleChoice);
          scaleSave = false;
        }
      }
      ui.Poll(glfwGetTime());
      ImGui_ImplOpenGL2_NewFrame();
      ImGui_ImplGlfw_NewFrame();
      fonts.Apply();
      ImGui::NewFrame();
      if (!snapshot && lh::ui::HandleScaleShortcuts(scaleChoice, activeScale, kBaseW, kBaseH, window)) {
        scaleDirty = true;
        scaleSave = true;
      }
      ui.Draw(ImGui::GetIO().DisplaySize.x, ImGui::GetIO().DisplaySize.y);
      ImGui::Render();
      int w, h;
      glfwGetFramebufferSize(window, &w, &h);
      glViewport(0, 0, w, h);
      glClearColor(0.067f, 0.075f, 0.098f, 1);
      glClear(GL_COLOR_BUFFER_BIT);
      ImGui_ImplOpenGL2_RenderDrawData(ImGui::GetDrawData());
      lh::ui::SharpText();
      if (SnapshotDue(++frame, w, h)) break;
      glfwSwapBuffers(window);
    }
    glfwHideWindow(window);   // gone at once: closing the dongles can take a moment (USB on Windows)
    ui.SaveSettings();
  }
  ImGui_ImplOpenGL2_Shutdown();
  ImGui_ImplGlfw_Shutdown();
  ImGui::DestroyContext();
  glfwDestroyWindow(window);
  glfwTerminate();
  return rc;
}
