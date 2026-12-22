#include "control/dance.hpp"
#include "control/blend.hpp"
#include <iterator>

namespace {
struct DanceKeyframe {
  double phase;
  GaitParameters tunables;
  DriveCommand command;
};

constexpr DanceKeyframe kDanceKeyframes[] = {
    {0.0, {.frequency = 1.5, .stride = 0.0, .stanceHeight = 0.16, .speed = 1.0}, {.turnRate = 0.0, .gait = DriveCommand::Gait::Tripod}},
    {2.0, {.frequency = 1.5, .stride = 0.0, .stanceHeight = 0.10, .speed = 1.0}, {.turnRate = 0.0, .gait = DriveCommand::Gait::Tripod}},
    {4.0, {.frequency = 1.5, .stride = 0.0, .stanceHeight = 0.17, .speed = 1.0}, {.turnRate = 0.0, .gait = DriveCommand::Gait::Tripod}},
    {6.0, {.frequency = 1.5, .stride = 0.02, .stanceHeight = 0.14, .speed = 1.0}, {.turnRate = 1.0, .gait = DriveCommand::Gait::Ripple}},
    {10.0, {.frequency = 1.5, .stride = 0.02, .stanceHeight = 0.14, .speed = 1.0}, {.turnRate = 1.0, .gait = DriveCommand::Gait::Ripple}},
    {12.0, {.frequency = 1.5, .stride = 0.02, .stanceHeight = 0.14, .speed = 1.0}, {.turnRate = -1.0, .gait = DriveCommand::Gait::Wave}},
    {16.0, {.frequency = 1.5, .stride = 0.02, .stanceHeight = 0.14, .speed = 1.0}, {.turnRate = -1.0, .gait = DriveCommand::Gait::Wave}},
    {18.0, {.frequency = 1.5, .stride = 0.0, .stanceHeight = 0.16, .speed = 1.0}, {.turnRate = 1.5, .gait = DriveCommand::Gait::Tripod}},
    {21.0, {.frequency = 1.5, .stride = 0.0, .stanceHeight = 0.16, .speed = 1.0}, {.turnRate = -1.5, .gait = DriveCommand::Gait::Tripod}},
    {24.0, {.frequency = 2.0, .stride = 0.12, .stanceHeight = 0.16, .speed = 1.25}, {.turnRate = 0.0, .gait = DriveCommand::Gait::Ripple}},
    {30.0, {.frequency = 2.0, .stride = 0.12, .stanceHeight = 0.16, .speed = 1.25}, {.turnRate = 0.0, .gait = DriveCommand::Gait::Ripple}},
    {32.0, {.frequency = 1.0, .stride = 0.02, .stanceHeight = 0.12, .speed = 0.75}, {.turnRate = 0.5, .gait = DriveCommand::Gait::Wave}},
    {36.0, {.frequency = 1.0, .stride = 0.0, .stanceHeight = 0.16, .speed = 0.75}, {.turnRate = 0.0, .gait = DriveCommand::Gait::Wave}},
};

constexpr int kMinimumDanceSteps = 10000;
} // namespace

Dance::Dance(const GaitParameters& savedTunables, const DriveCommand& savedCommand) : savedTunables_(savedTunables), savedCommand_(savedCommand) {}

Dance::Choreography Dance::keyframe(const GaitParameters& currentTunables) const {
  const double levelingStrength = currentTunables.levelingStrength;
  const DanceKeyframe& finalKeyDanceFrame = kDanceKeyframes[std::size(kDanceKeyframes) - 1];

  const bool hasReachedFinalPhase = phase_ >= finalKeyDanceFrame.phase;
  if (hasReachedFinalPhase) {
    Choreography choreography{finalKeyDanceFrame.tunables, finalKeyDanceFrame.command};
    choreography.tunables.levelingStrength = levelingStrength;
    return choreography;
  }

  int keyFrameIndex = 0;
  while (phase_ >= kDanceKeyframes[keyFrameIndex + 1].phase)
    ++keyFrameIndex;

  const DanceKeyframe& start = kDanceKeyframes[keyFrameIndex];
  const DanceKeyframe& end = kDanceKeyframes[keyFrameIndex + 1];
  const double timeFraction = (phase_ - start.phase) / (end.phase - start.phase);
  const double blendFraction = smoothstepBlendFraction(timeFraction);
  const auto interpolate = [&](double startValue, double endValue) { return startValue + (endValue - startValue) * blendFraction; };

  Choreography choreography{start.tunables, start.command};
  choreography.tunables.levelingStrength = levelingStrength;
  choreography.tunables.frequency = interpolate(start.tunables.frequency, end.tunables.frequency);
  choreography.tunables.stride = interpolate(start.tunables.stride, end.tunables.stride);
  choreography.tunables.stanceHeight = interpolate(start.tunables.stanceHeight, end.tunables.stanceHeight);
  choreography.tunables.speed = interpolate(start.tunables.speed, end.tunables.speed);
  choreography.command.turnRate = interpolate(start.command.turnRate, end.command.turnRate);
  return choreography;
}

bool Dance::advance(double phaseAdvance) {
  phase_ += phaseAdvance;
  ++stepsElapsed_;

  const double finalPhase = kDanceKeyframes[std::size(kDanceKeyframes) - 1].phase;
  const bool hasReachedFinalPhase = phase_ >= finalPhase;
  const bool hasReachedMinimumDuration = stepsElapsed_ >= kMinimumDanceSteps;
  return hasReachedFinalPhase && hasReachedMinimumDuration;
}