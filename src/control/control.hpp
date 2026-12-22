#pragma once
#include "control/dance.hpp"
#include "control/gait_engine.hpp"
#include "control/leg_ik.hpp"
#include "control/leg_model.hpp"
#include "control/pose_machine.hpp"
#include "control/stance_controller.hpp"
#include "world/morphology.hpp"
#include "world/world.hpp"
#include <array>
#include <optional>

class Control {
public:
  struct DriveMode {
    enum Enum { Automatic, Manual };

    Enum value = Automatic;
    constexpr DriveMode() = default;
    constexpr DriveMode(Enum v) noexcept : value(v) {}
    constexpr operator Enum() const noexcept { return value; }

    const char* toString() const noexcept {
      switch (value) {
      case Automatic:
        return "automatic";
      case Manual:
        return "manual";
      }
      return "unknown";
    }
  };

  explicit Control(World& world);

  Control(const Control&) = delete;
  Control& operator=(const Control&) = delete;

  void holdStandPose();
  void startWalking();
  void sit();
  void stand();

  void startDance();
  void stopDance();
  bool isDancing() const;

  bool isSitCommanded() const;

  DriveMode driveMode() const { return driveMode_; }

  bool isManual() const { return driveMode_ == DriveMode::Manual; }
  bool isAutomatic() const { return driveMode_ == DriveMode::Automatic; }
  void useAutomaticDriveMode();
  void useManualDriveMode();

  GaitParameters& gaitParameters() { return parameters_; }
  DriveCommand& driveCommand() { return command_; }

  void update();
  void resetGaitParameters();
  void resetForNewModel();

  // Command a foot-tip target in world frame for one leg. The target is
  // projected into the leg's feasible workspace before solving, so the
  // written joint targets are always achievable. Immediate target write;
  // the gait update overrides it while walking.
  void commandFootTarget(int legId, const WorldPosition& worldTargetPosition);

private:
  void updateStaticStandTargets();
  void applyStanceTargets(int legId, double coxa, double stanceHeight);

  LegJointTargets solveLegInverseKinematics(int legId, const WorldPosition& worldTargetPosition) const;

  void setLegTargetAngles(int legId, double coxa, double femur, double tibia);

  World& world_;
  LegModel legModel_;
  GaitEngine gaitEngine_;
  StanceController stanceController_;
  PoseMachine poseMachine_;
  GaitParameters parameters_;
  DriveCommand command_;
  DriveMode driveMode_ = DriveMode::Automatic;

  std::optional<Dance> dance_;
};
