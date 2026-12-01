#include "presentation/viewer.hpp"
#include "control/control.hpp"
#include "events/input_event.hpp"
#include "events/journal.hpp"
#include "imgui.h"
#include "imgui_impl_glfw.h"
#include "imgui_impl_opengl2.h"
#include "mujoco/mujoco.h"
#include <cstdint>
#include <cstdio>
#include <initializer_list>
#include <memory>
#include <stdexcept>
#include <string>

namespace {
void onGlfwError(int code, const char* description) { std::fprintf(stderr, "glfw error %d: %s\n", code, description); }

const char* gaitToken(GaitParameters::Gait gait) {
  switch (gait) {
  case GaitParameters::Gait::Tripod:
    return "tripod";
  case GaitParameters::Gait::Ripple:
    return "ripple";
  case GaitParameters::Gait::Wave:
    return "wave";
  }
  return "tripod";
}

constexpr double kTeleopTurnRate = 1.5; // rad/s while Q or E is held
constexpr std::initializer_list<int> kRegisteredKeys = {GLFW_KEY_SPACE, GLFW_KEY_R, GLFW_KEY_G, GLFW_KEY_O, GLFW_KEY_M, GLFW_KEY_W,
                                                        GLFW_KEY_A,     GLFW_KEY_S, GLFW_KEY_D, GLFW_KEY_Q, GLFW_KEY_E, GLFW_KEY_T};

} // namespace

struct WindowState {
  double scrollDelta = 0.0;
};

Viewer::Viewer(World& world, Clock& clock, Journal& journal, Control& control) : world_(world), clock_(clock), journal_(journal), control_(control) {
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
  windowState_ = std::make_unique<WindowState>();

  glfwSetWindowUserPointer(window_, windowState_.get());
  glfwSetScrollCallback(window_, [](GLFWwindow* window, double _deltaX, double deltaY) {
    auto& state = *static_cast<WindowState*>(glfwGetWindowUserPointer(window));
    state.scrollDelta += deltaY;
  });

  mjv_defaultOption(&option_);
  mjv_defaultPerturb(&perturb_);
  mjv_defaultScene(&scene_);
  mjv_makeScene(&world_.model(), &scene_, 2000);
  mjr_defaultContext(&context_);
  mjr_makeContext(&world_.model(), &context_, 150);

  camera_.frameModel(world.model());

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
  glfwGetCursorPos(window_, &previousMouseX_, &previousMouseY_);
  double lastFrameTime = glfwGetTime();

  while (!glfwWindowShouldClose(window_)) {
    glfwPollEvents();
    keyboard_.poll();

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

    updateCamera();

    const double now = glfwGetTime();
    const double frameSeconds = now - lastFrameTime;

    lastFrameTime = now;
    stepWorld(frameSeconds);
    drawHud();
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
    world_.reset();
    control_.resetGaitParameters();
    control_.startWalking();
    clock_.startEpoch();
    journal_.append({0, InputEvent::Type::Reset, "reset"});
  }
}

void Viewer::handleSwitchGaitCommand() {
  if (keyboard_.justPressed(GLFW_KEY_G)) {
    control_.stopDance();
    GaitParameters& parameters = control_.gaitParameters();
    commandGait(static_cast<GaitParameters::Gait>((static_cast<int>(parameters.gait) + 1) % 3));
  }
}

void Viewer::handleSwitchPoseCommand() {
  if (keyboard_.justPressed(GLFW_KEY_O))
    switchPose();
}

void Viewer::handleSwitchDriveModeCommand() {
  if (keyboard_.justPressed(GLFW_KEY_M))
    toggleDriveMode();
}

void Viewer::handleActuatorCommand() {
  if (keyboard_.justPressed(GLFW_KEY_T))
    toggleActuator();
}

void Viewer::handleDanceCommand() {
  if (!keyboard_.justPressed(GLFW_KEY_D))
    return;

  if (control_.isDancing()) {
    control_.stopDance();
    journal_.append({world_.stepIndex(), InputEvent::Type::Dance, "stop"});
    return;
  }

  control_.startDance();
  if (control_.isDancing())
    journal_.append({world_.stepIndex(), InputEvent::Type::Dance, "start"});
}

void Viewer::toggleDriveMode() {
  if (control_.isAutomatic())
    control_.useManualDriveMode();
  else
    control_.useAutomaticDriveMode();
  journal_.append({world_.stepIndex(), InputEvent::Type::DriveMode, control_.driveMode().toString()});

  keyboard_.reset({GLFW_KEY_W, GLFW_KEY_A, GLFW_KEY_S, GLFW_KEY_D, GLFW_KEY_Q, GLFW_KEY_E});
}

void Viewer::toggleActuator() {
  const bool isActuatorEnabled = world_.isActuationEnabled();
  if (isActuatorEnabled)
    world_.disabledActuation();
  else
    world_.enableActuation();
  std::string label = isActuatorEnabled ? "Actuator OFF" : "Actuator ON";
  journal_.append({world_.stepIndex(), InputEvent::Type::Toggle, label});
}

void Viewer::handleTeleopKeys() {
  const auto keyEdge = [&](int glfwKey, const char* token) {
    if (!control_.isManual())
      return;
    if (keyboard_.justPressed(glfwKey))
      journal_.append({world_.stepIndex(), InputEvent::Type::Key, std::string(token) + "press"});
    if (keyboard_.justReleased(glfwKey))
      journal_.append({world_.stepIndex(), InputEvent::Type::Key, std::string(token) + "release"});
  };

  keyEdge(GLFW_KEY_W, "w");
  keyEdge(GLFW_KEY_S, "s");
  keyEdge(GLFW_KEY_A, "a");
  keyEdge(GLFW_KEY_D, "d");
  keyEdge(GLFW_KEY_Q, "q");
  keyEdge(GLFW_KEY_E, "e");

  if (control_.isManual())
    applyTeleopCommands();
}

void Viewer::applyTeleopCommands() {
  GaitParameters& parameters = control_.gaitParameters();
  parameters.forward = (keyboard_.isDown(GLFW_KEY_W) ? 1.0 : 0.0) - (keyboard_.isDown(GLFW_KEY_S) ? 1.0 : 0.0);
  parameters.lateral = (keyboard_.isDown(GLFW_KEY_A) ? 1.0 : 0.0) - (keyboard_.isDown(GLFW_KEY_D) ? 1.0 : 0.0);
  parameters.turnRate = (keyboard_.isDown(GLFW_KEY_E) ? kTeleopTurnRate : 0.0) - (keyboard_.isDown(GLFW_KEY_Q) ? kTeleopTurnRate : 0.0);
}

void Viewer::commandGait(GaitParameters::Gait gait) {
  control_.stopDance();
  control_.gaitParameters().gait = gait;
  journal_.append({world_.stepIndex(), InputEvent::Type::Gait, gaitToken(gait)});
}

void Viewer::switchPose() {
  if (control_.isSitCommanded()) {
    control_.stand();
    journal_.append({world_.stepIndex(), InputEvent::Type::Pose, "stand"});
  } else {
    control_.sit();
    journal_.append({world_.stepIndex(), InputEvent::Type::Pose, "sit"});
  }
}

void Viewer::updateCamera() {
  double mouseX = 0.0;
  double mouseY = 0.0;

  glfwGetCursorPos(window_, &mouseX, &mouseY);

  const double dragX = mouseX - previousMouseX_;
  const double dragY = mouseY - previousMouseY_;

  previousMouseX_ = mouseX;
  previousMouseY_ = mouseY;

  if (ImGui::GetIO().WantCaptureMouse) {
    windowState_->scrollDelta = 0.0;
    return;
  }

  const mjModel& model = world_.model();

  if (glfwGetMouseButton(window_, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS) {
    camera_.orbit(model, dragX, dragY);
  }

  if (glfwGetMouseButton(window_, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS) {
    camera_.pan(model, dragX, dragY);
  }

  if (glfwGetMouseButton(window_, GLFW_MOUSE_BUTTON_MIDDLE) == GLFW_PRESS) {
    camera_.zoom(model, dragX, dragY);
  }

  if (windowState_->scrollDelta != 0.0) {
    camera_.zoomScroll(model, windowState_->scrollDelta);
    windowState_->scrollDelta = 0.0;
  }
};

void Viewer::stepWorld(double frameSeconds) {
  const uint64_t stepsDue = clock_.advance(frameSeconds);
  for (uint64_t step = 0; step < stepsDue; ++step) {
    control_.update();
    world_.step();
    ++totalSteps_;
  }
}

void Viewer::draw() {
  int frameBufferWidth = 0;
  int frameBufferHeight = 0;

  glfwGetFramebufferSize(window_, &frameBufferWidth, &frameBufferHeight);
  mjv_updateScene(&world_.model(), &world_.renderData(), &option_, &perturb_, &camera_.state(), mjCAT_ALL, &scene_);
  mjr_render(mjrRect{0, 0, frameBufferWidth, frameBufferHeight}, &scene_, &context_);
  ImGui_ImplOpenGL2_RenderDrawData(ImGui::GetDrawData());
  glfwSwapBuffers(window_);
}

void Viewer::drawHud() {
  ImGui::SetNextWindowPos(ImVec2(14.0f, 14.0f), ImGuiCond_Once);
  ImGui::SetNextWindowBgAlpha(0.85f);
  ImGui::Begin("hexapods", nullptr, ImGuiWindowFlags_AlwaysAutoResize);

  drawStatistics();
  drawActuatorToggle();
  drawParametersSliders();
  drawGaitSelector();
  drawPoseButtons();
  drawDriveModeButton();

  ImGui::End();
}

void Viewer::drawStatistics() {
  const ImGuiIO& io = ImGui::GetIO();
  constexpr double kRadiansToDegree = 180 / M_PI;

  ImGui::Text("fps %.0f", io.Framerate);
  ImGui::Text("steps %llu", static_cast<unsigned long long>(world_.stepIndex()));
  ImGui::Text("tracking error: %.3f rad", world_.maxJointTrackingError());
  ImGui::Text("trunk pitch: %+.1f deg", world_.trunkPitch() * kRadiansToDegree);
  ImGui::Text("trunk height: %.3f", world_.trunkHeight());
  ImGui::Text("distance: %.2f m", world_.traveledDistance());
}

void Viewer::drawActuatorToggle() {
  const std::string label = world_.isActuationEnabled() ? "Actuator: ON (T)" : "Actuator: OFF (T)";
  if (ImGui::Button(label.c_str()))
    toggleActuator();
}

void Viewer::drawParametersSliders() {
  GaitParameters& parameters = control_.gaitParameters();
  const auto slider = [&](const char* name, const char* key, double& parameter, float minimum, float maximum, const char* format) {
    float value = static_cast<float>(parameter);
    if (ImGui::SliderFloat(name, &value, minimum, maximum, format)) {
      control_.stopDance();
      parameter = value;
      journal_.append({world_.stepIndex(), InputEvent::Type::Slider, std::string(key) + " " + std::to_string(value)});
    };
  };
  slider("Frequency", "frequency", parameters.frequency, 0.5f, 3.0f, "%.2f Hz");
  slider("Stride", "stride", parameters.stride, 0.0f, 0.17f, "%.3f m");
  slider("Stance Height", "stanceHeight", parameters.stanceHeight, 0.10f, 0.17f, "%.3f m");

  const bool isManual = control_.isManual();

  if (isManual)
    ImGui::BeginDisabled();

  slider("Turn Rate", "turnRate", parameters.turnRate, -1.5f, 1.5f, "%.2f rad/s");

  if (isManual)
    ImGui::EndDisabled();

  slider("Speed", "speed", parameters.speed, 0.25f, 3.0f, "%.2fx");
}

void Viewer::drawGaitSelector() {
  GaitParameters& parameters = control_.gaitParameters();
  const auto gaitButton = [&](const char* label, GaitParameters::Gait gait) {
    const bool isActive = parameters.gait == gait;
    if (isActive)
      ImGui::BeginDisabled();
    if (ImGui::Button(label)) {
      commandGait(gait);
    }

    if (isActive)
      ImGui::EndDisabled();
  };

  gaitButton("Tripod", GaitParameters::Gait::Tripod);
  ImGui::SameLine();

  gaitButton("Ripple", GaitParameters::Gait::Ripple);
  ImGui::SameLine();

  gaitButton("Wave", GaitParameters::Gait::Wave);
}

void Viewer::drawPoseButtons() {
  const bool sitCommanded = control_.isSitCommanded();
  if (sitCommanded)
    ImGui::BeginDisabled();

  if (ImGui::Button("Sit"))
    switchPose();

  if (sitCommanded)
    ImGui::EndDisabled();

  ImGui::SameLine();

  if (!sitCommanded)
    ImGui::BeginDisabled();

  if (ImGui::Button("Stand"))
    switchPose();

  if (!sitCommanded)
    ImGui::EndDisabled();
}

void Viewer::drawDriveModeButton() {
  const std::string label = control_.isManual() ? "Mode: Manual (M)" : "Mode: Automatic (M)";
  if (ImGui::Button(label.c_str()))
    toggleDriveMode();
}
