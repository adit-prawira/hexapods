#pragma once
#include "control/leg_ik.hpp"
#include "control/leg_model.hpp"
#include "control/stance_controller.hpp"
#include "world/morphology.hpp"
#include "world/world.hpp"
#include <array>
#include <optional>

// The neutral stand pose, per joint, in radians. Positive pitch rotates a leg
// segment downward, negative upward: the femur rears up 75 deg, the tibia
// folds down 160 deg to plant the claw — knees high, trunk lifted.
inline constexpr double kStandCoxa = 0.0;
inline constexpr double kStandFemur = -1.31;
inline constexpr double kStandTibia = 2.79;

// The posture mode machine: walking, static stand, sitting, and the blended
// transitions between sit and stand. Owns the mode flags and the transition;
// Control writes the blended targets and restarts the gait when a stand
// transition finishes.
class PoseMachine {
public:
  enum class Pose { Sit, Stand };

  struct PoseFrame {
    std::array<LegJointTargets, kLegCount> legTargets{};
    bool finished = false;
    Pose destination = Pose::Sit;
  };

  PoseMachine(World& world, const LegModel& legModel, StanceController& stanceController);

  bool isWalking() const { return isWalking_; }
  bool isSitting() const { return isSitting_; }
  bool isTransitioning() const { return poseTransition_.has_value(); }
  bool isSitCommanded() const;

  void holdStandPose();
  void startWalking();

  void commandSit();
  void commandStand();
  void completePendingSit();

  // One blend step of the active transition. On the final step the transition
  // ends; a finished Stand transition is Control's cue to restart walking.
  PoseFrame advanceTransition();

private:
  struct PoseTransition {
    Pose destination = Pose::Sit;
    std::array<double, kLegCount * kLegJointCount> startTargets{};
    std::array<double, kLegCount * kLegJointCount> endTargets{};
    int stepsElapsed = 0;
    int stepsTotal = 0;
  };

  void beginTransition(Pose destination);
  void captureCurrentTargets(std::array<double, kLegCount * kLegJointCount>& targets) const;
  bool isTransitioningTo(Pose target) const;

  World& world_;
  const LegModel& legModel_;
  StanceController& stanceController_;

  bool isWalking_ = false;
  bool pendingSit_ = false;
  bool isSitting_ = false;
  std::optional<PoseTransition> poseTransition_;
};