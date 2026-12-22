#include "control/dance.hpp"
#include "control/blend.hpp"
#include <iterator>

namespace {
struct DanceKeyframe {
  double phase;
  GaitParameters parameters;
};

constexpr DanceKeyframe kDanceKeyframes[] = {
    {0.0, {.frequency = 1.5, .stride = 0.0, .stanceHeight = 0.16, .speed = 1.0, .turnRate = 0.0, .gait = GaitParameters::Gait::Tripod}},
    {2.0, {.frequency = 1.5, .stride = 0.0, .stanceHeight = 0.10, .speed = 1.0, .turnRate = 0.0, .gait = GaitParameters::Gait::Tripod}},
    {4.0, {.frequency = 1.5, .stride = 0.0, .stanceHeight = 0.17, .speed = 1.0, .turnRate = 0.0, .gait = GaitParameters::Gait::Tripod}},
    {6.0, {.frequency = 1.5, .stride = 0.02, .stanceHeight = 0.14, .speed = 1.0, .turnRate = 1.0, .gait = GaitParameters::Gait::Ripple}},
    {10.0, {.frequency = 1.5, .stride = 0.02, .stanceHeight = 0.14, .speed = 1.0, .turnRate = 1.0, .gait = GaitParameters::Gait::Ripple}},
    {12.0, {.frequency = 1.5, .stride = 0.02, .stanceHeight = 0.14, .speed = 1.0, .turnRate = -1.0, .gait = GaitParameters::Gait::Wave}},
    {16.0, {.frequency = 1.5, .stride = 0.02, .stanceHeight = 0.14, .speed = 1.0, .turnRate = -1.0, .gait = GaitParameters::Gait::Wave}},
    {18.0, {.frequency = 1.5, .stride = 0.0, .stanceHeight = 0.16, .speed = 1.0, .turnRate = 1.5, .gait = GaitParameters::Gait::Tripod}},
    {21.0, {.frequency = 1.5, .stride = 0.0, .stanceHeight = 0.16, .speed = 1.0, .turnRate = -1.5, .gait = GaitParameters::Gait::Tripod}},
    {24.0, {.frequency = 2.0, .stride = 0.12, .stanceHeight = 0.16, .speed = 1.25, .turnRate = 0.0, .gait = GaitParameters::Gait::Ripple}},
    {30.0, {.frequency = 2.0, .stride = 0.12, .stanceHeight = 0.16, .speed = 1.25, .turnRate = 0.0, .gait = GaitParameters::Gait::Ripple}},
    {32.0, {.frequency = 1.0, .stride = 0.02, .stanceHeight = 0.12, .speed = 0.75, .turnRate = 0.5, .gait = GaitParameters::Gait::Wave}},
    {36.0, {.frequency = 1.0, .stride = 0.0, .stanceHeight = 0.16, .speed = 0.75, .turnRate = 0.0, .gait = GaitParameters::Gait::Wave}},
};

constexpr int kMinimumDanceSteps = 10000;
} // namespace

Dance::Dance(const GaitParameters& savedParameters) : savedParameters_(savedParameters) {}

GaitParameters Dance::keyframeParameters(const GaitParameters& current) const {
  const double levelingStrength = current.levelingStrength;
  const DanceKeyframe& finalKeyDanceFrame = kDanceKeyframes[std::size(kDanceKeyframes) - 1];

  const bool hasReachedFinalPhase = phase_ >= finalKeyDanceFrame.phase;
  if (hasReachedFinalPhase) {
    GaitParameters parameters = finalKeyDanceFrame.parameters;
    parameters.levelingStrength = levelingStrength;
    return parameters;
  }

  int keyFrameIndex = 0;
  while (phase_ >= kDanceKeyframes[keyFrameIndex + 1].phase)
    ++keyFrameIndex;

  const DanceKeyframe& start = kDanceKeyframes[keyFrameIndex];
  const DanceKeyframe& end = kDanceKeyframes[keyFrameIndex + 1];
  const double timeFraction = (phase_ - start.phase) / (end.phase - start.phase);
  const double blendFraction = smoothstepBlendFraction(timeFraction);
  const auto interpolate = [&](double startValue, double endValue) { return startValue + (endValue - startValue) * blendFraction; };

  GaitParameters parameters = start.parameters;
  parameters.levelingStrength = levelingStrength;
  parameters.frequency = interpolate(start.parameters.frequency, end.parameters.frequency);
  parameters.stride = interpolate(start.parameters.stride, end.parameters.stride);
  parameters.stanceHeight = interpolate(start.parameters.stanceHeight, end.parameters.stanceHeight);
  parameters.speed = interpolate(start.parameters.speed, end.parameters.speed);
  parameters.turnRate = interpolate(start.parameters.turnRate, end.parameters.turnRate);
  return parameters;
}

bool Dance::advance(double phaseAdvance) {
  phase_ += phaseAdvance;
  ++stepsElapsed_;

  const double finalPhase = kDanceKeyframes[std::size(kDanceKeyframes) - 1].phase;
  const bool hasReachedFinalPhase = phase_ >= finalPhase;
  const bool hasReachedMinimumDuration = stepsElapsed_ >= kMinimumDanceSteps;
  return hasReachedFinalPhase && hasReachedMinimumDuration;
}