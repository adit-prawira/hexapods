#pragma once
#include "control/control.hpp"
#include "events/journal.hpp"
#include "presentation/camera.hpp"
#include "session/clock.hpp"
#include "world/world.hpp"
#include <GLFW/glfw3.h>
#include <cstdint>
#include <memory>
#include <mujoco/mujoco.h>

struct WindowState;

class Viewer {
public:
  Viewer(World& world, Clock& clock, Journal& journal, Control& control);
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
  void handleTeleopKeys();

  void updateCamera();
  void toggleDriveMode();
  void applyTeleopCommands();

  void stepWorld(double frameSeconds);

  void draw();
  void drawHud();
  void drawStatistics();
  void drawActuatorToggle();
  void drawParametersSliders();
  void drawGaitSelector();
  void drawPoseButtons();
  void drawDriveModeButton();

  World& world_;
  Clock& clock_;
  Journal& journal_;
  Control& control_;
  Camera camera_;
  GLFWwindow* window_ = nullptr;
  std::unique_ptr<WindowState> windowState_;
  mjvOption option_{};
  mjvPerturb perturb_{};
  mjvScene scene_{};
  mjrContext context_{};

  bool pauseKeyWasDown_ = false;
  bool resetKeyWasDown_ = false;
  bool gaitKeyWasDown_ = false;
  bool poseKeyWasDown_ = false;
  bool driveModeKeyWasDown_ = false;
  bool forwardKeyWasDown_ = false;
  bool backwardKeyWasDown_ = false;
  bool leftKeyWasDown_ = false;
  bool rightKeyWasDown_ = false;

  bool turnLeftKeyWasDown_ = false;
  bool turnRightKeyWasDown_ = false;

  double previousMouseX_ = 0.0;
  double previousMouseY_ = 0.0;

  uint64_t totalSteps_ = 0;
};
