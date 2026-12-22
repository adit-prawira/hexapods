#include "control/control.hpp"
#include "control/leg_model.hpp"
#include "world/world.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <numbers>
#include <stdexcept>

namespace {
struct JointTarget {
  const char* joint;
  double target;
};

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

// The neutral stand pose, per joint, in radians. Positive pitch rotates a leg
// segment downward, negative upward: the femur rears up 75 deg, the tibia
// folds down 160 deg to plant the claw — knees high, trunk lifted.
constexpr double kStandCoxa = 0.0;
constexpr double kStandFemur = -1.31;
constexpr double kStandTibia = 2.79;
constexpr JointTarget kStandPose[]{{"coxa", kStandCoxa}, {"femur", kStandFemur}, {"tibia", kStandTibia}};

constexpr double kSitCoxa = 0.0;
constexpr double kSitFemur = -0.45;
constexpr double kSitTibia = 0.84;
constexpr JointTarget kSitPose[]{{"coxa", kSitCoxa}, {"femur", kSitFemur}, {"tibia", kSitTibia}};
constexpr double kPoseTransitionSeconds = 1.0;
} // namespace

Control::Control(World& world) : world_(world), legModel_(world, kStandFemur, kStandTibia), gaitEngine_(kStandFemur, kStandTibia), stanceController_(world, legModel_) {}

void Control::holdStandPose() {
  isWalking_ = false;
  pendingSit_ = false;
  isSitting_ = false;
  poseTransition_.reset();

  stanceController_.clearAnchors();
  updateStaticStandTargets();
}

void Control::startWalking() {
  isWalking_ = true;
  gaitEngine_.start(parameters_.gait);
  pendingSit_ = false;
  isSitting_ = false;
  poseTransition_.reset();

  stanceController_.clearAnchors();
}

void Control::sit() {
  stopDance();

  if (isSitCommanded())
    return;

  if (isInterruptingAnotherTransition()) {
    beginPoseTransition(Pose::Sit);
    return;
  }

  if (isWalking_) {
    pendingSit_ = true;
    return;
  }
  beginPoseTransition(Pose::Sit);
}

void Control::stand() {
  stopDance();

  if (pendingSit_) {
    pendingSit_ = false;
    return;
  }

  if (isTransitioningTo(Pose::Stand))
    return;
  if (isInterruptingAnotherTransition()) {
    beginPoseTransition(Pose::Stand);
    return;
  }
  if (!isSitting_)
    return;
  beginPoseTransition(Pose::Stand);
}

void Control::startDance() {
  if (!isWalking_ || !isAutomatic() || isSitCommanded() || isDancing())
    return;

  dance_ = Dance{.savedParameters = parameters_};
}

void Control::stopDance() {
  if (!isDancing())
    return;

  parameters_ = dance_->savedParameters;
  dance_.reset();
}

bool Control::isDancing() const { return dance_.has_value(); }

bool Control::isSitCommanded() const { return pendingSit_ || isSitting_ || isTransitioningTo(Pose::Sit); }

void Control::useAutomaticDriveMode() {
  stopDance();

  driveMode_ = DriveMode::Automatic;
  parameters_.forward = 0.0;
  parameters_.lateral = 0.0;
  parameters_.turnRate = 0.0;
}

void Control::useManualDriveMode() {
  stopDance();

  driveMode_ = DriveMode::Manual;
  parameters_.forward = 0.0;
  parameters_.lateral = 0.0;
  parameters_.turnRate = 0.0;
}

void Control::resetGaitParameters() {
  if (isDancing())
    dance_.reset();
  parameters_ = GaitParameters{};
}

void Control::resetForNewModel() {
  legModel_.rebind(world_);
  resetGaitParameters();
  startWalking();
}

void Control::update() {
  if (poseTransition_) {
    advancePoseTransition();
    return;
  }

  if (!isWalking_ && !isSitting_)
    updateStaticStandTargets();

  if (!isWalking_)
    return;

  if (isDancing())
    applyDanceKeyframe();

  std::array<double, kLegCount> heightScales;
  for (int legId = 0; legId < kLegCount; ++legId)
    heightScales[legId] = stanceController_.leveledHeightScale(legId, parameters_.stanceHeight, parameters_.levelingStrength);

  const GaitEngine::StepResult gaitStep = gaitEngine_.advance(world_.timestep(), parameters_, isManual(), legModel_, heightScales);

  for (int legId = 0; legId < kLegCount; ++legId) {
    const GaitEngine::LegTrajectory& trajectory = gaitStep.legs[legId];
    if (trajectory.inStance) {
      applyStanceTargets(legId, trajectory.coxa, parameters_.stanceHeight);
      continue;
    }

    stanceController_.releaseAnchor(legId);
    setLegTargetAngles(legId, trajectory.coxa, trajectory.femur, trajectory.tibia);
  }

  if (isDancing())
    advanceDance();

  if (gaitStep.adoptedNewGait)
    stanceController_.clearAnchors();

  if (pendingSit_ && gaitStep.completedCycle) {
    beginPoseTransition(Pose::Sit);
  }
}

void Control::updateStaticStandTargets() {
  for (int legId = 0; legId < kLegCount; ++legId) {
    applyStanceTargets(legId, kStandCoxa, kNominalStandHeight);
  }
}

void Control::applyStanceTargets(int legId, double coxa, double stanceHeight) {
  const std::optional<WorldPosition> footTarget = stanceController_.stanceFootTarget(legId, coxa, stanceHeight, parameters_.levelingStrength);
  if (footTarget) {
    const LegJointTargets jointTargets = solveLegInverseKinematics(legId, *footTarget);
    setLegTargetAngles(legId, jointTargets.coxa, jointTargets.femur, jointTargets.tibia);
    return;
  }

  const double heightScale = stanceController_.leveledHeightScale(legId, stanceHeight, parameters_.levelingStrength);
  setLegTargetAngles(legId, coxa, kStandFemur * heightScale, kStandTibia * heightScale);
}

LegJointTargets Control::solveLegInverseKinematics(int legId, const WorldPosition& worldTargetPosition) const {
  const LegMountObservation mount = world_.observeLegMount(legId);
  const double offsetX = worldTargetPosition.x - mount.position[0];
  const double offsetY = worldTargetPosition.y - mount.position[1];
  const double offsetZ = worldTargetPosition.z - mount.position[2];

  // Mount-local target: project the world offset onto the mount's axes.
  const double localX = offsetX * mount.forward[0] + offsetY * mount.forward[1] + offsetZ * mount.forward[2];
  const double localY = offsetX * mount.left[0] + offsetY * mount.left[1] + offsetZ * mount.left[2];
  const double localZ = offsetX * mount.up[0] + offsetY * mount.up[1] + offsetZ * mount.up[2];

  return leg_ik::solveInverseKinematics(legModel_.leg(legId), localX, localY, localZ);
}

void Control::commandFootTarget(int legId, const WorldPosition& worldTargetPosition) {
  if (legId < 0 || legId >= kLegCount)
    throw std::runtime_error("leg id out of range: " + std::to_string(legId));
  const LegJointTargets jointTargets = solveLegInverseKinematics(legId, worldTargetPosition);
  setLegTargetAngles(legId, jointTargets.coxa, jointTargets.femur, jointTargets.tibia);
}

bool Control::isTransitioningTo(Pose target) const { return poseTransition_.has_value() && poseTransition_->destination == target; }

bool Control::isInterruptingAnotherTransition() const { return poseTransition_.has_value(); }

void Control::beginPoseTransition(Pose destination) {
  static_assert(std::size(kStandPose) == kLegJointCount, "stand pose must cover every leg joint");
  static_assert(std::size(kSitPose) == kLegJointCount, "sit pose must cover every leg joint");
  pendingSit_ = false;
  const JointTarget* destinationPose = (destination == Pose::Sit) ? kSitPose : kStandPose;
  PoseTransition transition;
  transition.destination = destination;
  transition.stepsTotal = static_cast<int>(kPoseTransitionSeconds / world_.timestep());
  captureCurrentTargets(transition.startTargets);

  for (int legId = 0; legId < kLegCount; ++legId) {
    for (int jointIndex = 0; jointIndex < kLegJointCount; ++jointIndex) {
      transition.endTargets[legId * kLegJointCount + jointIndex] = destinationPose[jointIndex].target;
    }
  }
  isWalking_ = false;
  isSitting_ = false;
  stanceController_.clearAnchors();
  poseTransition_ = transition;
}

void Control::advancePoseTransition() {
  PoseTransition& transition = *poseTransition_;
  ++transition.stepsElapsed;

  const double timeFraction = static_cast<double>(transition.stepsElapsed) / transition.stepsTotal;
  const double poseBlendFraction = calculateSmoothstepBlendFraction(timeFraction);

  for (int legId = 0; legId < kLegCount; ++legId) {
    const auto interpolate = [&](int jointIndex) {
      const int index = legId * kLegJointCount + jointIndex;
      return transition.startTargets[index] + (transition.endTargets[index] - transition.startTargets[index]) * poseBlendFraction;
    };
    setLegTargetAngles(legId, interpolate(0), interpolate(1), interpolate(2));
  }

  const bool hasFinishedPoseTransition = transition.stepsElapsed >= transition.stepsTotal;
  if (hasFinishedPoseTransition) {
    const Pose destination = transition.destination;
    poseTransition_.reset();
    if (destination == Pose::Stand)
      startWalking();
    else
      isSitting_ = true;
  }
}

void Control::captureCurrentTargets(std::array<double, kLegCount * kLegJointCount>& targets) const {
  for (int legId = 0; legId < kLegCount; ++legId) {
    const LegBinding& binding = legModel_.leg(legId);
    for (int jointIndex = 0; jointIndex < kLegJointCount; ++jointIndex) {
      targets[legId * kLegJointCount + jointIndex] = world_.data().ctrl[binding.actuatorIds[jointIndex]];
    }
  }
}

double Control::calculateSmoothstepBlendFraction(const double& timeFraction) const {
  // smoothstep polynomial ->  3t² − 2t³ = t²(3 − 2t)
  return timeFraction * timeFraction * (3.0 - 2.0 * timeFraction);
}

void Control::setLegTargetAngles(int legId, double coxa, double femur, double tibia) {
  const std::array<double, kLegJointCount> requestedTargets{coxa, femur, tibia};
  const LegBinding& binding = legModel_.leg(legId);
  for (int jointIndex = 0; jointIndex < kLegJointCount; ++jointIndex) {
    const double target = std::clamp(requestedTargets[jointIndex], binding.minimumTargetAngles[jointIndex], binding.maximumTargetAngles[jointIndex]);
    world_.setActuatorTarget(binding.actuatorIds[jointIndex], target);
  }
}

void Control::applyDanceKeyframe() {
  const double levelingStrength = parameters_.levelingStrength;
  const double phase = dance_->phase;
  const DanceKeyframe& finalKeyDanceFrame = kDanceKeyframes[std::size(kDanceKeyframes) - 1];

  const bool hasReachedFinalPhase = phase >= finalKeyDanceFrame.phase;
  if (hasReachedFinalPhase) {
    parameters_ = finalKeyDanceFrame.parameters;
    parameters_.levelingStrength = levelingStrength;
    return;
  }

  int keyFrameIndex = 0;
  while (phase >= kDanceKeyframes[keyFrameIndex + 1].phase)
    ++keyFrameIndex;

  const DanceKeyframe& start = kDanceKeyframes[keyFrameIndex];
  const DanceKeyframe& end = kDanceKeyframes[keyFrameIndex + 1];
  const double timeFraction = (phase - start.phase) / (end.phase - start.phase);
  const double blendFraction = calculateSmoothstepBlendFraction(timeFraction);
  const auto interpolate = [&](double startValue, double endValue) { return startValue + (endValue - startValue) * blendFraction; };

  parameters_ = start.parameters;
  parameters_.levelingStrength = levelingStrength;
  parameters_.frequency = interpolate(start.parameters.frequency, end.parameters.frequency);
  parameters_.stride = interpolate(start.parameters.stride, end.parameters.stride);
  parameters_.stanceHeight = interpolate(start.parameters.stanceHeight, end.parameters.stanceHeight);
  parameters_.speed = interpolate(start.parameters.speed, end.parameters.speed);
  parameters_.turnRate = interpolate(start.parameters.turnRate, end.parameters.turnRate);
}

void Control::advanceDance() {
  Dance& dance = *dance_;
  dance.phase += GaitEngine::phaseAdvancePerStep(world_.timestep(), parameters_);

  ++dance.stepsElapsed;

  const double finalPhase = kDanceKeyframes[std::size(kDanceKeyframes) - 1].phase;
  const bool hasReachedFinalPhase = dance.phase >= finalPhase;
  const bool hasReachedMinimumDuration = dance.stepsElapsed >= kMinimumDanceSteps;
  const bool shouldStopDance = hasReachedFinalPhase && hasReachedMinimumDuration;

  if (shouldStopDance)
    stopDance();
}
