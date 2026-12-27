#pragma once
#include "control/control.hpp"
#include "events/command_interpreter.hpp"
#include "events/journal.hpp"
#include "presentation/keyboard.hpp"
#include "session/terrain_switch.hpp"
#include "world/world.hpp"
#include <functional>

// The HUD panels: statistics, terrain picker, actuator toggle, parameter
// sliders, gait selector, pose buttons, drive-mode button. Owns the command
// actions its controls issue (journal + apply); the viewer's keyboard handlers
// delegate the same actions here, so the button and key paths cannot drift.
class Hud {
public:
  Hud(World& world, Control& control, Journal& journal, CommandInterpreter& interpreter, TerrainSwitch& terrainSwitch, Keyboard& keyboard,
      std::function<void()> refreshModelResources);

  void draw();

  void toggleActuator();
  void commandGait(DriveCommand::Gait gait);
  void switchPose();
  void toggleDriveMode();

private:
  void drawStatistics();
  void drawTerrainPicker();
  void drawActuatorToggle();
  void drawParametersSliders();
  void drawGaitSelector();
  void drawPoseButtons();
  void drawDriveModeButton();

  World& world_;
  Control& control_;
  Journal& journal_;
  CommandInterpreter& interpreter_;
  TerrainSwitch& terrainSwitch_;
  Keyboard& keyboard_;
  std::function<void()> refreshModelResources_;
};