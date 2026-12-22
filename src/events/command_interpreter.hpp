#pragma once
#include "control/control.hpp"
#include "events/input_event.hpp"
#include "world/morphology.hpp"
#include <mujoco/mujoco.h>
#include <string>

// The event-to-command interpreter: one home for the journal's token
// vocabulary and the rules that turn events into control commands. The
// viewer applies the live events it journals; replay applies journaled
// events through the same path, so live play and ghosts cannot drift apart.
class CommandInterpreter {
public:
  explicit CommandInterpreter(Control& control);

  // Apply one event to the control surface. Events outside Control's
  // responsibility (reset, actuator toggle, terrain, perturb) are ignored
  // here; perturb state is handled by applyPerturbation.
  void apply(const InputEvent& event);

  // Gait token vocabulary.
  static const char* gaitToken(DriveCommand::Gait gait);

  // Perturbation payload vocabulary: the journal writer and replay share the
  // exact format, at full mjtNum precision.
  static std::string perturbationPayload(const char* action, int bodyId, const mjtNum localPosition[kSpatialDimensions], mjtNum localMass,
                                         const mjtNum referencePosition[kSpatialDimensions]);
  static void applyPerturbation(mjvPerturb& perturbation, const InputEvent& event);

private:
  // Held teleop keys, rebuilt from Key edges; a drive-mode switch clears them
  // because the viewer re-edges held keys as fresh presses on every switch.
  struct HeldKeys {
    bool forward = false;
    bool backward = false;
    bool left = false;
    bool right = false;
    bool turnLeft = false;
    bool turnRight = false;
  };

  void applyKey(const InputEvent& event);
  void applyDriveMode(const InputEvent& event);
  void applySlider(const InputEvent& event);
  void applyGait(const InputEvent& event);
  void applyPose(const InputEvent& event);
  void applyDance(const InputEvent& event);
  void recomputeTeleopCommands();

  Control& control_;
  HeldKeys heldKeys_;
};