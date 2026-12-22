#include "events/command_interpreter.hpp"
#include <iomanip>
#include <limits>
#include <sstream>

namespace {
constexpr double kTeleopTurnRate = 1.5; // rad/s while Q or E is held
} // namespace

CommandInterpreter::CommandInterpreter(Control& control) : control_(control) {}

void CommandInterpreter::apply(const InputEvent& event) {
  switch (event.type) {
  case InputEvent::Type::Key:
    applyKey(event);
    break;
  case InputEvent::Type::DriveMode:
    applyDriveMode(event);
    break;
  case InputEvent::Type::Slider:
    applySlider(event);
    break;
  case InputEvent::Type::Gait:
    applyGait(event);
    break;
  case InputEvent::Type::Pose:
    applyPose(event);
    break;
  case InputEvent::Type::Dance:
    applyDance(event);
    break;
  default:
    break;
  }
}

const char* CommandInterpreter::gaitToken(DriveCommand::Gait gait) {
  switch (gait) {
  case DriveCommand::Gait::Tripod:
    return "tripod";
  case DriveCommand::Gait::Ripple:
    return "ripple";
  case DriveCommand::Gait::Wave:
    return "wave";
  }
  return "tripod";
}

void CommandInterpreter::applyKey(const InputEvent& event) {
  std::istringstream payload(event.payload);
  std::string key;
  std::string action;
  payload >> key >> action;
  if (action != "press" && action != "release")
    return;

  const bool isPress = action == "press";
  if (key == "w")
    heldKeys_.forward = isPress;
  else if (key == "s")
    heldKeys_.backward = isPress;
  else if (key == "a")
    heldKeys_.left = isPress;
  else if (key == "d")
    heldKeys_.right = isPress;
  else if (key == "q")
    heldKeys_.turnLeft = isPress;
  else if (key == "e")
    heldKeys_.turnRight = isPress;

  if (control_.isManual())
    recomputeTeleopCommands();
}

void CommandInterpreter::applyDriveMode(const InputEvent& event) {
  if (event.payload == "manual")
    control_.useManualDriveMode();
  else if (event.payload == "automatic")
    control_.useAutomaticDriveMode();
  heldKeys_ = HeldKeys{};
}

void CommandInterpreter::applySlider(const InputEvent& event) {
  control_.stopDance();
  GaitParameters& parameters = control_.gaitParameters();
  const auto separator = event.payload.find(' ');
  const std::string key = event.payload.substr(0, separator);
  const double value = std::stod(event.payload.substr(separator + 1));
  if (key == "frequency")
    parameters.frequency = value;
  else if (key == "stride")
    parameters.stride = value;
  else if (key == "stanceHeight")
    parameters.stanceHeight = value;
  else if (key == "turnRate")
    control_.driveCommand().turnRate = value;
  else if (key == "speed")
    parameters.speed = value;
  else if (key == "levelingStrength")
    parameters.levelingStrength = value;
}

void CommandInterpreter::applyGait(const InputEvent& event) {
  control_.stopDance();
  DriveCommand& command = control_.driveCommand();
  if (event.payload == "tripod")
    command.gait = DriveCommand::Gait::Tripod;
  else if (event.payload == "ripple")
    command.gait = DriveCommand::Gait::Ripple;
  else if (event.payload == "wave")
    command.gait = DriveCommand::Gait::Wave;
}

void CommandInterpreter::applyPose(const InputEvent& event) {
  if (event.payload == "sit")
    control_.sit();
  else if (event.payload == "stand")
    control_.stand();
}

void CommandInterpreter::applyDance(const InputEvent& event) {
  if (event.payload == "start")
    control_.startDance();
  else if (event.payload == "stop")
    control_.stopDance();
}

void CommandInterpreter::recomputeTeleopCommands() {
  DriveCommand& command = control_.driveCommand();
  command.forward = (heldKeys_.forward ? 1.0 : 0.0) - (heldKeys_.backward ? 1.0 : 0.0);
  command.lateral = (heldKeys_.left ? 1.0 : 0.0) - (heldKeys_.right ? 1.0 : 0.0);
  command.turnRate = (heldKeys_.turnRight ? kTeleopTurnRate : 0.0) - (heldKeys_.turnLeft ? kTeleopTurnRate : 0.0);
}

std::string CommandInterpreter::perturbationPayload(const char* action, int bodyId, const mjtNum localPosition[kSpatialDimensions], mjtNum localMass,
                                                    const mjtNum referencePosition[kSpatialDimensions]) {
  std::ostringstream payload;
  payload << std::setprecision(std::numeric_limits<mjtNum>::max_digits10) << action << ' ' << bodyId;
  for (int axis = 0; axis < kSpatialDimensions; ++axis)
    payload << ' ' << localPosition[axis];
  payload << ' ' << localMass;
  for (int axis = 0; axis < kSpatialDimensions; ++axis)
    payload << ' ' << referencePosition[axis];
  return payload.str();
}

void CommandInterpreter::applyPerturbation(mjvPerturb& perturbation, const InputEvent& event) {
  if (event.type != InputEvent::Type::Perturb)
    return;

  std::istringstream payload(event.payload);
  std::string action;
  payload >> action >> perturbation.select;
  for (int axis = 0; axis < kSpatialDimensions; ++axis)
    payload >> perturbation.localpos[axis];
  payload >> perturbation.localmass;
  for (int axis = 0; axis < kSpatialDimensions; ++axis)
    payload >> perturbation.refselpos[axis];
  perturbation.active = action == "stop" ? 0 : mjPERT_TRANSLATE;
}