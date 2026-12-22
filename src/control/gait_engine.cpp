#include "control/gait_engine.hpp"
#include <algorithm>
#include <cmath>
#include <numbers>

namespace {
constexpr double kGaitOffset[3][6] = {{0.0, 0.5, 0.0, 0.5, 0.0, 0.5}, {0.0, 1.0 / 3, 2.0 / 3, 2.0 / 3, 1.0 / 3, 0.0}, {0.0, 1.0 / 6, 2.0 / 6, 3.0 / 6, 4.0 / 6, 5.0 / 6}};

constexpr double kGaitDuty[3] = {0.5, 2.0 / 3, 5.0 / 6};

constexpr double kSwingLift = 0.6; // lower-leg fold at mid-swing (radians)
} // namespace

GaitEngine::GaitEngine(double standFemur, double standTibia) : standFemur_(standFemur), standTibia_(standTibia) {}

void GaitEngine::start(DriveCommand::Gait gait) {
  gaitPhase_ = 0.0;
  activeGait_ = gait;
}

double GaitEngine::phaseAdvancePerStep(double timestep, const GaitParameters& parameters) { return timestep * parameters.frequency * parameters.speed; }

GaitEngine::StepResult GaitEngine::advance(double timestep, const GaitParameters& parameters, const DriveCommand& command, bool manualDrive, const LegModel& legModel,
                                           const std::array<double, kLegCount>& heightScales) {
  StepResult result;

  const int gaitIndex = static_cast<int>(activeGait_);
  const double dutyFactor = kGaitDuty[gaitIndex];

  for (int legId = 0; legId < kLegCount; ++legId) {
    const double legPhase = std::fmod(gaitPhase_ + kGaitOffset[gaitIndex][legId], 1.0);
    const double heightScale = heightScales[legId];
    const double stanceTibia = standTibia_ * heightScale;

    LegTrajectory& trajectory = result.legs[legId];
    trajectory.phase = legPhase;
    trajectory.inStance = legPhase < dutyFactor;
    trajectory.coxa = calculateCoxaTargetAngle(legModel.leg(legId), parameters, command, manualDrive, legPhase, dutyFactor);
    trajectory.femur = standFemur_ * heightScale;
    if (trajectory.inStance) {
      trajectory.tibia = stanceTibia;
    } else {
      const double swingProgress = (legPhase - dutyFactor) / (1.0 - dutyFactor);
      trajectory.tibia = stanceTibia - kSwingLift * std::sin(std::numbers::pi * swingProgress);
    }
  }

  // Gait phase is the engine's own clock accumulated one step at a time,
  // thus a live frequency change bends the trajectory from where it is
  // instead of teleporting it by (new frequency x elapsed time).
  const double previousGaitPhase = gaitPhase_;
  gaitPhase_ += phaseAdvancePerStep(timestep, parameters);

  result.completedCycle = std::floor(gaitPhase_) > std::floor(previousGaitPhase);
  if (result.completedCycle && command.gait != activeGait_) {
    start(command.gait);
    result.adoptedNewGait = true;
  }
  return result;
}

double GaitEngine::calculateCommandedStride(const GaitParameters& parameters, const DriveCommand& command, bool manualDrive, const LegBinding& binding) const {
  if (!manualDrive)
    return parameters.stride;
  double forward = command.forward;
  double lateral = command.lateral;
  const double commandLength = std::hypot(forward, lateral);
  if (commandLength > 1.0) {
    forward /= commandLength;
    lateral /= commandLength;
  }
  return parameters.stride * (forward + lateral * binding.lateralPush);
}

double GaitEngine::calculateCoxaTargetAngle(const LegBinding& binding, const GaitParameters& parameters, const DriveCommand& command, bool manualDrive, double legPhase,
                                            double dutyFactor) const {
  const double turnStride = binding.footReach * command.turnRate / (parameters.frequency * parameters.speed);
  const double commandedStride = calculateCommandedStride(parameters, command, manualDrive, binding);
  const double effectiveStride = commandedStride + binding.sideSign * turnStride;
  const double strideLimit = 2 * binding.footReach * std::sin(binding.coxaLimit);
  const double peakCoxaAngleForStride = std::asin(std::clamp(effectiveStride, -strideLimit, strideLimit) / (2 * binding.footReach));
  const double coxaSweep = binding.sweepSign * peakCoxaAngleForStride;

  if (legPhase < dutyFactor) {
    const double stanceProgress = legPhase / dutyFactor;
    return coxaSweep * std::cos(std::numbers::pi * stanceProgress);
  }
  const double swingProgress = (legPhase - dutyFactor) / (1.0 - dutyFactor);
  return -coxaSweep * std::cos(std::numbers::pi * swingProgress);
}