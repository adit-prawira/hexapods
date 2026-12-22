#pragma once
#include "control/control.hpp"
#include "events/command_interpreter.hpp"
#include "events/journal.hpp"
#include "presentation/camera.hpp"
#include "presentation/keyboard.hpp"
#include "presentation/mouse.hpp"

#include "session/clock.hpp"
#include "session/session.hpp"
#include "session/terrain_switch.hpp"
#include "world/world.hpp"
#include <GLFW/glfw3.h>
#include <cstdint>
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

  void commandGait(DriveCommand::Gait gait);
  void switchPose();

  void updatePerturbation();
  void startPerturbation();
  void movePerturbation();
  void stopPerturbation();
  void journalPerturbation(const char* action);

  void updateCamera();

  void toggleDriveMode();
  void toggleActuator();

  void stepWorld(double frameSeconds);

  void draw();
  void drawHud();
  void drawStatistics();
  void drawActuatorToggle();
  void drawParametersSliders();
  void drawGaitSelector();
  void drawPoseButtons();
  void drawDriveModeButton();
  void drawTerrainPicker();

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
  GLFWwindow* window_ = nullptr;
  mjvOption option_{};
  mjvPerturb perturb_{};
  mjvScene scene_{};
  mjrContext context_{};

  uint64_t totalSteps_ = 0;
};
