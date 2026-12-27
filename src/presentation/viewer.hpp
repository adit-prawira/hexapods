#pragma once
#include "control/control.hpp"
#include "events/command_interpreter.hpp"
#include "events/journal.hpp"
#include "presentation/camera.hpp"
#include "presentation/hud.hpp"
#include "presentation/keyboard.hpp"
#include "presentation/mouse.hpp"
#include "presentation/perturbation.hpp"

#include "session/clock.hpp"
#include "session/session.hpp"
#include "session/terrain_switch.hpp"
#include "world/world.hpp"
#include <GLFW/glfw3.h>
#include <cstdint>
#include <memory>
#include <mujoco/mujoco.h>

struct WindowState;

class Viewer {
public:
  Viewer(World& world, Clock& clock, Journal& journal, Control& control, TerrainSwitch& terrainSwitch);
  ~Viewer();

  Viewer(const Viewer&) = delete;
  Viewer& operator=(const Viewer&) = delete;

  uint64_t run();

private:
  void handlePauseCommand();
  void handleResetCommand();
  void handleSwitchGaitCommand();
  void handleSwitchPoseCommand();
  void handleSwitchDriveModeCommand();
  void handleDanceCommand();
  void handleActuatorCommand();
  void handleTeleopKeys();

  void updateCamera();

  void stepWorld(double frameSeconds);

  void draw();
  void refreshModelResources();

  World& world_;
  Clock& clock_;
  TerrainSwitch& terrainSwitch_;
  Journal& journal_;
  Control& control_;
  CommandInterpreter interpreter_;
  Session session_;
  Camera camera_;
  Keyboard keyboard_;
  std::unique_ptr<Mouse> mouse_;
  std::unique_ptr<Perturbation> perturbation_;
  std::unique_ptr<Hud> hud_;
  GLFWwindow* window_ = nullptr;
  mjvOption option_{};
  mjvScene scene_{};
  mjrContext context_{};

  uint64_t totalSteps_ = 0;
};