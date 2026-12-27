#include "presentation/hud.hpp"
#include "events/input_event.hpp"
#include "imgui.h"
#include "world/terrain_catalog.hpp"
#include <cstdio>
#include <initializer_list>
#include <string>

namespace {
constexpr std::initializer_list<int> kManeuverKeys = {GLFW_KEY_W, GLFW_KEY_A, GLFW_KEY_S, GLFW_KEY_D, GLFW_KEY_Q, GLFW_KEY_E};
} // namespace

Hud::Hud(World& world, Control& control, Journal& journal, CommandInterpreter& interpreter, TerrainSwitch& terrainSwitch, Keyboard& keyboard,
         std::function<void()> refreshModelResources)
    : world_(world), control_(control), journal_(journal), interpreter_(interpreter), terrainSwitch_(terrainSwitch), keyboard_(keyboard),
      refreshModelResources_(std::move(refreshModelResources)) {}

void Hud::draw() {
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

void Hud::toggleActuator() {
  const bool isActuatorEnabled = world_.isActuationEnabled();
  if (isActuatorEnabled)
    world_.disabledActuation();
  else
    world_.enableActuation();
  std::string label = isActuatorEnabled ? "Actuator OFF" : "Actuator ON";
  journal_.append({world_.stepIndex(), InputEvent::Type::Toggle, label});
}

void Hud::commandGait(DriveCommand::Gait gait) {
  const InputEvent event{world_.stepIndex(), InputEvent::Type::Gait, CommandInterpreter::gaitToken(gait)};
  journal_.append(event);
  interpreter_.apply(event);
}

void Hud::switchPose() {
  const InputEvent event{world_.stepIndex(), InputEvent::Type::Pose, control_.isSitCommanded() ? "stand" : "sit"};
  journal_.append(event);
  interpreter_.apply(event);
}

void Hud::toggleDriveMode() {
  const InputEvent event{world_.stepIndex(), InputEvent::Type::DriveMode, control_.isAutomatic() ? "manual" : "automatic"};
  journal_.append(event);
  interpreter_.apply(event);

  keyboard_.reset(kManeuverKeys);
}

void Hud::drawStatistics() {
  const ImGuiIO& io = ImGui::GetIO();
  constexpr double kRadiansToDegree = 180 / M_PI;

  ImGui::Text("fps %.0f", io.Framerate);
  ImGui::Text("steps %llu", static_cast<unsigned long long>(world_.stepIndex()));
  ImGui::Text("tracking error: %.3f rad", world_.maxJointTrackingError());
  ImGui::Text("trunk pitch: %+.1f deg", world_.trunkPitch() * kRadiansToDegree);
  ImGui::Text("trunk height: %.3f", world_.trunkHeight());
  ImGui::Text("distance: %.2f m", world_.traveledDistance());
}

void Hud::drawTerrainPicker() {
  const char* currentLabel = terrain_catalog::nameForPath(world_.terrain().modelPath());

  if (!ImGui::BeginCombo("Terrain", currentLabel))
    return;

  for (const terrain_catalog::Scene& scene : terrain_catalog::kScenes) {
    const bool isSelected = world_.terrain().modelPath() == scene.path;
    if (!ImGui::Selectable(scene.name, isSelected) || isSelected)
      continue;

    try {
      terrainSwitch_.select(scene.path);
      refreshModelResources_();
      keyboard_.reset(kManeuverKeys);
    } catch (const std::exception& error) {
      std::fprintf(stderr, "terrain switch failed: %s\n", error.what());
    }
  }

  ImGui::EndCombo();
}

void Hud::drawActuatorToggle() {
  const std::string label = world_.isActuationEnabled() ? "Actuator: ON (T)" : "Actuator: OFF (T)";
  if (ImGui::Button(label.c_str()))
    toggleActuator();
}

void Hud::drawParametersSliders() {
  GaitParameters& parameters = control_.gaitParameters();
  const auto slider = [&](const char* name, const char* key, double& parameter, float minimum, float maximum, const char* format) {
    float value = static_cast<float>(parameter);
    if (ImGui::SliderFloat(name, &value, minimum, maximum, format)) {
      const InputEvent event{world_.stepIndex(), InputEvent::Type::Slider, std::string(key) + " " + std::to_string(value)};
      journal_.append(event);
      interpreter_.apply(event);
    };
  };
  slider("Frequency", "frequency", parameters.frequency, 0.5f, 3.0f, "%.2f Hz");
  slider("Stride", "stride", parameters.stride, 0.0f, 0.17f, "%.3f m");
  slider("Stance Height", "stanceHeight", parameters.stanceHeight, 0.10f, 0.17f, "%.3f m");
  slider("Leveling Strength", "levelingStrength", parameters.levelingStrength, 0.0f, 2.0f, "%.2fx");

  const bool isManual = control_.isManual();

  if (isManual)
    ImGui::BeginDisabled();

  slider("Turn Rate", "turnRate", control_.driveCommand().turnRate, -1.5f, 1.5f, "%.2f rad/s");

  if (isManual)
    ImGui::EndDisabled();

  slider("Speed", "speed", parameters.speed, 0.25f, 3.0f, "%.2fx");
}

void Hud::drawGaitSelector() {
  DriveCommand& command = control_.driveCommand();
  const auto gaitButton = [&](const char* label, DriveCommand::Gait gait) {
    const bool isActive = command.gait == gait;
    if (isActive)
      ImGui::BeginDisabled();
    if (ImGui::Button(label)) {
      commandGait(gait);
    }

    if (isActive)
      ImGui::EndDisabled();
  };

  gaitButton("Tripod", DriveCommand::Gait::Tripod);
  ImGui::SameLine();

  gaitButton("Ripple", DriveCommand::Gait::Ripple);
  ImGui::SameLine();

  gaitButton("Wave", DriveCommand::Gait::Wave);
}

void Hud::drawPoseButtons() {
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

void Hud::drawDriveModeButton() {
  const std::string label = control_.isManual() ? "Mode: Manual (M)" : "Mode: Automatic (M)";
  if (ImGui::Button(label.c_str()))
    toggleDriveMode();
}