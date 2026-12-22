#include "control/pose_machine.hpp"
#include "control/blend.hpp"
#include <iterator>

namespace {
struct JointTarget {
  const char* joint;
  double target;
};

constexpr JointTarget kStandPose[]{{"coxa", kStandCoxa}, {"femur", kStandFemur}, {"tibia", kStandTibia}};

constexpr double kSitCoxa = 0.0;
constexpr double kSitFemur = -0.45;
constexpr double kSitTibia = 0.84;
constexpr JointTarget kSitPose[]{{"coxa", kSitCoxa}, {"femur", kSitFemur}, {"tibia", kSitTibia}};

constexpr double kPoseTransitionSeconds = 1.0;
} // namespace

PoseMachine::PoseMachine(World& world, const LegModel& legModel, StanceController& stanceController) : world_(world), legModel_(legModel), stanceController_(stanceController) {}

bool PoseMachine::isSitCommanded() const { return pendingSit_ || isSitting_ || isTransitioningTo(Pose::Sit); }

void PoseMachine::holdStandPose() {
  isWalking_ = false;
  pendingSit_ = false;
  isSitting_ = false;
  poseTransition_.reset();
}

void PoseMachine::startWalking() {
  isWalking_ = true;
  pendingSit_ = false;
  isSitting_ = false;
  poseTransition_.reset();
}

void PoseMachine::commandSit() {
  if (isSitCommanded())
    return;

  if (poseTransition_.has_value()) {
    beginTransition(Pose::Sit);
    return;
  }

  if (isWalking_) {
    pendingSit_ = true;
    return;
  }
  beginTransition(Pose::Sit);
}

void PoseMachine::commandStand() {
  if (pendingSit_) {
    pendingSit_ = false;
    return;
  }

  if (isTransitioningTo(Pose::Stand))
    return;
  if (poseTransition_.has_value()) {
    beginTransition(Pose::Stand);
    return;
  }
  if (!isSitting_)
    return;
  beginTransition(Pose::Stand);
}

void PoseMachine::completePendingSit() {
  if (pendingSit_)
    beginTransition(Pose::Sit);
}

bool PoseMachine::isTransitioningTo(Pose target) const { return poseTransition_.has_value() && poseTransition_->destination == target; }

void PoseMachine::beginTransition(Pose destination) {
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

PoseMachine::PoseFrame PoseMachine::advanceTransition() {
  PoseTransition& transition = *poseTransition_;
  ++transition.stepsElapsed;

  const double timeFraction = static_cast<double>(transition.stepsElapsed) / transition.stepsTotal;
  const double poseBlendFraction = smoothstepBlendFraction(timeFraction);

  PoseFrame frame;
  frame.destination = transition.destination;
  for (int legId = 0; legId < kLegCount; ++legId) {
    const auto interpolate = [&](int jointIndex) {
      const int index = legId * kLegJointCount + jointIndex;
      return transition.startTargets[index] + (transition.endTargets[index] - transition.startTargets[index]) * poseBlendFraction;
    };
    frame.legTargets[legId] = LegJointTargets{interpolate(0), interpolate(1), interpolate(2)};
  }

  frame.finished = transition.stepsElapsed >= transition.stepsTotal;
  if (frame.finished) {
    poseTransition_.reset();
    if (frame.destination == Pose::Sit)
      isSitting_ = true;
  }
  return frame;
}

void PoseMachine::captureCurrentTargets(std::array<double, kLegCount * kLegJointCount>& targets) const {
  for (int legId = 0; legId < kLegCount; ++legId) {
    const LegBinding& binding = legModel_.leg(legId);
    for (int jointIndex = 0; jointIndex < kLegJointCount; ++jointIndex) {
      targets[legId * kLegJointCount + jointIndex] = world_.actuatorTarget(binding.actuatorIds[jointIndex]);
    }
  }
}