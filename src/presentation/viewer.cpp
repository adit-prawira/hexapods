#include "presentation/viewer.hpp"
#include "control/control.hpp"
#include "events/input_event.hpp"
#include "events/journal.hpp"
#include "imgui.h"
#include "imgui_impl_glfw.h"
#include "imgui_impl_opengl2.h"
#include "mujoco/mujoco.h"
#include "session/terrain_switch.hpp"
#include "world/world.hpp"
#include <cstdint>
#include <cstdio>
#include <initializer_list>
#include <memory>
#include <stdexcept>
#include <string>

namespace {
void onGlfwError(int code, const char* description) { std::fprintf(stderr, "glfw error %d: %s\n", code, description); }

constexpr std::initializer_list<int> kRegisteredKeys = {GLFW_KEY_SPACE, GLFW_KEY_R, GLFW_KEY_G, GLFW_KEY_O, GLFW_KEY_M, GLFW_KEY_W,
                                                        GLFW_KEY_A,     GLFW_KEY_S, GLFW_KEY_D, GLFW_KEY_Q, GLFW_KEY_E, GLFW_KEY_T};
} // namespace

Viewer::Viewer(World& world, Clock& clock, Journal& journal, Control& control, TerrainSwitch& terrainSwitch)
    : world_(world), clock_(clock), terrainSwitch_(terrainSwitch), journal_(journal), control_(control), interpreter_(control), session_(world, control, clock, journal) {
  glfwSetErrorCallback(onGlfwError);
  if (!glfwInit())
    throw std::runtime_error("glfwInit failed");

  window_ = glfwCreateWindow(1280, 800, "hexapods", nullptr, nullptr);
  if (!window_) {
    glfwTerminate();
    throw std::runtime_error("glfwCreateWindow failed");
  }
  glfwMakeContextCurrent(window_);
  glfwSwapInterval(1);

  keyboard_ = Keyboard(window_, kRegisteredKeys);
  mouse_ = std::make_unique<Mouse>(window_);

  mjv_defaultOption(&option_);
  mjv_defaultScene(&scene_);
  mjv_makeScene(&world_.model(), &scene_, 2000);
  mjr_defaultContext(&context_);
  mjr_makeContext(&world_.model(), &context_, 150);

  camera_.frameModel(world.model());

  perturbation_ = std::make_unique<Perturbation>(world_, *mouse_, journal_, window_, option_, scene_);
  hud_ = std::make_unique<Hud>(world_, control_, journal_, interpreter_, terrainSwitch_, keyboard_, [this]() { refreshModelResources(); });

  IMGUI_CHECKVERSION();
  ImGui::CreateContext();

  ImGui_ImplGlfw_InitForOpenGL(window_, true); // ImGui chains existing glfw callbacks
  ImGui_ImplOpenGL2_Init();
}

Viewer::~Viewer() {
  ImGui_ImplOpenGL2_Shutdown();
  ImGui_ImplGlfw_Shutdown();
  ImGui::DestroyContext();

  mjr_freeContext(&context_);
  mjv_freeScene(&scene_);
  glfwDestroyWindow(window_);
  glfwTerminate();
}

uint64_t Viewer::run() {
  double lastFrameTime = glfwGetTime();

  while (!glfwWindowShouldClose(window_)) {
    glfwPollEvents();
    keyboard_.poll();
    mouse_->poll();

    ImGui_ImplGlfw_NewFrame();
    ImGui_ImplOpenGL2_NewFrame();
    ImGui::NewFrame();

    handlePauseCommand();
    handleResetCommand();
    handleSwitchGaitCommand();
    handleSwitchPoseCommand();
    handleSwitchDriveModeCommand();
    handleActuatorCommand();
    handleDanceCommand();
    handleTeleopKeys();

    perturbation_->update();
    updateCamera();

    const double now = glfwGetTime();
    const double frameSeconds = now - lastFrameTime;

    lastFrameTime = now;
    stepWorld(frameSeconds);
    hud_->draw();
    ImGui::Render();
    draw();
  }

  return totalSteps_;
}

void Viewer::handlePauseCommand() {
  if (keyboard_.justPressed(GLFW_KEY_SPACE))
    clock_.togglePause();
}

void Viewer::handleResetCommand() {
  if (keyboard_.justPressed(GLFW_KEY_R)) {
    perturbation_->stop();
    session_.resetEpoch();
  }
}

void Viewer::handleSwitchGaitCommand() {
  if (keyboard_.justPressed(GLFW_KEY_G)) {
    control_.stopDance();
    DriveCommand& command = control_.driveCommand();
    hud_->commandGait(static_cast<DriveCommand::Gait>((static_cast<int>(command.gait) + 1) % 3));
  }
}

void Viewer::handleSwitchPoseCommand() {
  if (keyboard_.justPressed(GLFW_KEY_O))
    hud_->switchPose();
}

void Viewer::handleSwitchDriveModeCommand() {
  if (keyboard_.justPressed(GLFW_KEY_M))
    hud_->toggleDriveMode();
}

void Viewer::handleActuatorCommand() {
  if (keyboard_.justPressed(GLFW_KEY_T))
    hud_->toggleActuator();
}

void Viewer::handleDanceCommand() {
  if (!keyboard_.justPressed(GLFW_KEY_D))
    return;

  const bool wasDancing = control_.isDancing();
  const InputEvent event{world_.stepIndex(), InputEvent::Type::Dance, wasDancing ? "stop" : "start"};
  interpreter_.apply(event);
  // A start can be rejected (manual mode, sitting); only journal it if the
  // performance actually began. A stop always takes effect.
  if (wasDancing || control_.isDancing())
    journal_.append(event);
}

void Viewer::handleTeleopKeys() {
  const auto keyEdge = [&](int glfwKey, const char* token) {
    if (!control_.isManual())
      return;
    const auto journalAndApply = [&](const char* action) {
      const InputEvent event{world_.stepIndex(), InputEvent::Type::Key, std::string(token) + " " + action};
      journal_.append(event);
      interpreter_.apply(event);
    };
    if (keyboard_.justPressed(glfwKey))
      journalAndApply("press");
    if (keyboard_.justReleased(glfwKey))
      journalAndApply("release");
  };

  keyEdge(GLFW_KEY_W, "w");
  keyEdge(GLFW_KEY_S, "s");
  keyEdge(GLFW_KEY_A, "a");
  keyEdge(GLFW_KEY_D, "d");
  keyEdge(GLFW_KEY_Q, "q");
  keyEdge(GLFW_KEY_E, "e");
}

void Viewer::updateCamera() {
  if (ImGui::GetIO().WantCaptureMouse) {
    mouse_->clearScrollDelta();
    return;
  }

  const bool isLeftClickDown = mouse_->isDown(GLFW_MOUSE_BUTTON_LEFT);
  const bool grabButtonDown = mouse_->isControlDown() && isLeftClickDown;

  const bool wasLeftClickDown = mouse_->wasDown(GLFW_MOUSE_BUTTON_LEFT);
  const bool wasGrabButtonDown = mouse_->wasControlDown() && wasLeftClickDown;

  if (perturbation_->state().active || grabButtonDown || wasGrabButtonDown) {
    mouse_->clearScrollDelta();
    return;
  }

  const mjModel& model = world_.model();

  if (mouse_->isDown(GLFW_MOUSE_BUTTON_LEFT)) {
    camera_.orbit(model, mouse_->dragX(), mouse_->dragY());
  }

  if (mouse_->isDown(GLFW_MOUSE_BUTTON_RIGHT)) {
    camera_.pan(model, mouse_->dragX(), mouse_->dragY());
  }

  if (mouse_->isDown(GLFW_MOUSE_BUTTON_MIDDLE)) {
    camera_.zoom(model, mouse_->dragX(), mouse_->dragY());
  }

  if (mouse_->scrollDelta() != 0.0) {
    camera_.zoomScroll(model, mouse_->scrollDelta());
    mouse_->clearScrollDelta();
  }
};

void Viewer::stepWorld(double frameSeconds) { totalSteps_ += session_.advance(frameSeconds, perturbation_->state()); }

void Viewer::draw() {
  int frameBufferWidth = 0;
  int frameBufferHeight = 0;

  glfwGetFramebufferSize(window_, &frameBufferWidth, &frameBufferHeight);
  mjv_updateScene(&world_.model(), &world_.renderData(), &option_, &perturbation_->state(), &camera_.state(), mjCAT_ALL, &scene_);
  mjr_render(mjrRect{0, 0, frameBufferWidth, frameBufferHeight}, &scene_, &context_);
  ImGui_ImplOpenGL2_RenderDrawData(ImGui::GetDrawData());
  glfwSwapBuffers(window_);
}

void Viewer::refreshModelResources() {
  mjr_freeContext(&context_);
  mjv_freeScene(&scene_);

  perturbation_->reset();
  mjv_defaultScene(&scene_);
  mjv_makeScene(&world_.model(), &scene_, 2000);
  mjr_defaultContext(&context_);
  mjr_makeContext(&world_.model(), &context_, 150);
}