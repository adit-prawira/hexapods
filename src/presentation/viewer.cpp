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
#include <limits>
#include <memory>
#include <sstream>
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
constexpr std::initializer_list<int> kManeuverKeys = {GLFW_KEY_W, GLFW_KEY_A, GLFW_KEY_S, GLFW_KEY_D, GLFW_KEY_Q, GLFW_KEY_E};
constexpr int kTotalTerrainOptions = 3;
constexpr std::array<const char*, kTotalTerrainOptions> kTerrainNames = {"Flat Ground", "Ramp", "Stairs"};
constexpr std::array<const char*, kTotalTerrainOptions> kTerrainPaths = {"models/hexapod.xml", "models/ramp.xml", "models/staircase.xml"};
} // namespace

Viewer::Viewer(World& world, Clock& clock, Journal& journal, Control& control, TerrainSwitch& terrainSwitch)
    : world_(world), clock_(clock), journal_(journal), control_(control), terrainSwitch_(terrainSwitch) {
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

    updatePerturbation();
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
    stopPerturbation();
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

  keyboard_.reset(kManeuverKeys);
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
      journal_.append({world_.stepIndex(), InputEvent::Type::Key, std::string(token) + " press"});
    if (keyboard_.justReleased(glfwKey))
      journal_.append({world_.stepIndex(), InputEvent::Type::Key, std::string(token) + " release"});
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

void Viewer::updatePerturbation() {
  if (ImGui::GetIO().WantCaptureMouse) {
    stopPerturbation();
    return;
  }

  const bool isLeftClickDown = mouse_->isDown(GLFW_MOUSE_BUTTON_LEFT);
  const bool grabButtonDown = mouse_->isControlDown() && isLeftClickDown;

  const bool wasLeftClickDown = mouse_->wasDown(GLFW_MOUSE_BUTTON_LEFT);
  const bool wasGrabButtonDown = mouse_->wasControlDown() && wasLeftClickDown;

  if (grabButtonDown && !wasGrabButtonDown)
    startPerturbation();

  if (!perturb_.active)
    return;

  if (!grabButtonDown)
    stopPerturbation();
  else
    movePerturbation();
}

void Viewer::startPerturbation() {
  int windowWidth = 0;
  int windowHeight = 0;

  glfwGetWindowSize(window_, &windowWidth, &windowHeight);

  const bool isWindowSizeBelowMinimum = windowWidth <= 0 || windowHeight <= 0;
  if (isWindowSizeBelowMinimum)
    return;

  mjtNum selectedPoint[kSpatialDimensions] = {};
  int geometryId = -1;
  int flexId = -1;
  int skinId = -1;
  const int bodyId = mjv_select(&world_.model(), &world_.data(), &option_, static_cast<mjtNum>(windowWidth) / windowHeight, mouse_->x() / windowWidth,
                                1 - mouse_->y() / windowHeight, &scene_, selectedPoint, &geometryId, &flexId, &skinId);

  perturb_.select = bodyId > 0 ? bodyId : 0;
  perturb_.flexselect = bodyId > 0 ? flexId : -1;
  perturb_.skinselect = bodyId > 0 ? skinId : -1;

  if (bodyId <= 0)
    return;
  mjtNum selectionOffset[kSpatialDimensions] = {};
  mju_sub3(selectionOffset, selectedPoint, world_.data().xpos + kSpatialDimensions * bodyId);
  mju_mulMatTVec(perturb_.localpos, world_.data().xmat + kSpatialDimensions * kSpatialDimensions * bodyId, selectionOffset, kSpatialDimensions, kSpatialDimensions);
  mjv_initPerturb(&world_.model(), &world_.renderData(), &scene_, &perturb_);
  perturb_.active = mjPERT_TRANSLATE;
  journalPerturbation("start");
}

void Viewer::movePerturbation() {
  if (mouse_->dragX() == 0.0 && mouse_->dragY() == 0.0)
    return;
  int windowWidth = 0;
  int windowHeight = 0;

  glfwGetWindowSize(window_, &windowWidth, &windowHeight);

  if (windowHeight <= 0)
    return;

  mjv_movePerturb(&world_.model(), &world_.data(), mjMOUSE_MOVE_V, mouse_->dragX() / windowHeight, mouse_->dragY() / windowHeight, &scene_, &perturb_);

  journalPerturbation("move");
}

void Viewer::stopPerturbation() {
  if (!perturb_.active | perturb_.active2)
    return;

  journalPerturbation("stop");
  perturb_.active = 0;
  perturb_.active2 = 0;
}

void Viewer::journalPerturbation(const char* action) {
  std::ostringstream payload;
  payload << std::setprecision(std::numeric_limits<mjtNum>::max_digits10) << action << ' ' << perturb_.select;

  for (const mjtNum coordinate : perturb_.localpos)
    payload << ' ' << coordinate;

  payload << ' ' << perturb_.localmass;

  for (const mjtNum coordinate : perturb_.refselpos)
    payload << ' ' << coordinate;

  journal_.append({world_.stepIndex(), InputEvent::Type::Perturb, payload.str()});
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

  if (perturb_.active || grabButtonDown || wasGrabButtonDown) {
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

void Viewer::stepWorld(double frameSeconds) {
  const uint64_t stepsDue = clock_.advance(frameSeconds);
  for (uint64_t step = 0; step < stepsDue; ++step) {
    control_.update();
    world_.applyPertubationForce(perturb_);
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
  drawTerrainPicker();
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

void Viewer::drawTerrainPicker() {
  int currentSelectedTerrainId = -1;
  for (int terrainId = 0; terrainId < kTotalTerrainOptions; ++terrainId) {
    const bool selectedTerrainMatches = world_.terrain().modelPath() == kTerrainPaths[terrainId];
    if (!selectedTerrainMatches)
      continue;
    currentSelectedTerrainId = terrainId;
  }

  const char* currentLabel = currentSelectedTerrainId >= 0 ? kTerrainNames[currentSelectedTerrainId] : "Custom";

  if (!ImGui::BeginCombo("Terrain", currentLabel))
    return;

  for (int terrainId = 0; terrainId < kTotalTerrainOptions; ++terrainId) {
    const bool isSelected = currentSelectedTerrainId == terrainId;
    if (!ImGui::Selectable(kTerrainNames[terrainId], isSelected) || isSelected)
      continue;

    try {
      terrainSwitch_.select(kTerrainPaths[terrainId]);
      refreshModelResources();
      keyboard_.reset(kManeuverKeys);
    } catch (const std::exception& error) {
      std::fprintf(stderr, "terrain switch failed: %s\n", error.what());
    }
  }

  ImGui::EndCombo();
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
  slider("Leveling Strength", "levelingStrength", parameters.levelingStrength, 0.0f, 2.0f, "%.2fx");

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

void Viewer::refreshModelResources() {
  mjr_freeContext(&context_);
  mjv_freeScene(&scene_);

  mjv_defaultPerturb(&perturb_);
  mjv_defaultScene(&scene_);
  mjv_makeScene(&world_.model(), &scene_, 2000);
  mjr_defaultContext(&context_);
  mjr_makeContext(&world_.model(), &context_, 150);
}
