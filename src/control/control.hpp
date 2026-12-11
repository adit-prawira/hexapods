#pragma once
#include "world/morphology.hpp"
#include "world/world.hpp"
#include <array>
#include <mujoco/mjmodel.h>
#include <optional>

struct GaitParameters {
  enum class Gait { Tripod, Ripple, Wave };

  double frequency = 1.5;        // gait cycles per second
  double stride = 0.10;          // foot sweep per cycle, meters
  double stanceHeight = 0.16;    // trunk height while walking, meters
  double speed = 1.0;            // frequency multiplier; 1.0 = nominal
  double turnRate = 0.0;         // rad/s
  double forward = 0.0;          // manual drive, +1 forward, -1 backward (this will be ignored when automatic is on)
  double lateral = 0.0;          // manual drive, +1 left, -1 right (this will be ignored when automatic is on)
  Gait gait = Gait::Tripod;      // Ripple/Wave back to Tripod
  double levelingStrength = 1.0; // normalized pitch correction; 0.0 will disable levelling
};

struct HorizontalPosition {
  double x = 0.0;
  double y = 0.0;
};

struct WorldPosition {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
};

struct LegPlanePoint {
  double radial = 0.0;
  double downward = 0.0;
};

struct LegJointTargets {
  double coxa = 0.0;
  double femur = 0.0;
  double tibia = 0.0;
};

class Control {
public:
  enum class Pose { Sit, Stand };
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

  void update();
  void resetGaitParameters();
  void resetForNewModel();

  // Command a foot-tip target in world frame for one leg. The target is
  // projected into the leg's feasible workspace before solving, so the
  // written joint targets are always achievable. Immediate target write;
  // the gait update overrides it while walking.
  void commandFootTarget(int legId, const WorldPosition& worldTargetPosition);

private:
  struct PoseTransition {
    Pose destination = Pose::Sit;
    std::array<double, kLegCount * kLegJointCount> startTargets{};
    std::array<double, kLegCount * kLegJointCount> endTargets{};
    int stepsElapsed = 0;
    int stepsTotal = 0;
  };

  struct Dance {
    GaitParameters savedParameters;
    double phase = 0.0;
    int stepsElapsed = 0;
  };

  struct LegKinematics {
    double coxaOffset = 0.0;
    double femurLength = 0.0;
    double tibiaLength = 0.0;
  };

  struct StanceTarget {
    bool active = false;
    double x = 0.0;
    double y = 0.0;
    double terrainHeight = 0.0;
  };

  void rebindModel();
  void updateStaticStandTargets();
  void clearStanceTargets();
  void setTerrainAwareStanceTarget(int legId, double coxa, double stanceHeight);
  std::optional<WorldPosition> inclinedStanceWorldTarget(int legId, double x, double y, double stanceHeight) const;

  HorizontalPosition calculateNominalFootPosition(int legId, double coxa) const;
  LegJointTargets solveLegInverseKinematics(int legId, const WorldPosition& worldTargetPosition) const;
  LegPlanePoint projectIntoLegWorkspace(int legId, LegPlanePoint target) const;

  int findLegBodyIdBy(const mjModel& model, int legId) const;
  int findFemurBodyIdBy(const mjModel& model, int legId) const;
  int findTibiaBodyIdBy(const mjModel& model, int legId) const;
  int findFootGeometryIdBy(const mjModel& model, int legId) const;
  int findCoxaActuatorIdBy(const mjModel& model, int legId) const;
  int findFootSiteIdBy(const mjModel& model, int legId) const;

  void adoptNewGait();
  void setLegTargetAngles(int legId, double coxa, double femur, double tibia);

  void applyDanceKeyframe();
  void advanceDance();

  double calculateSmoothstepBlendFraction(const double& timeFraction) const;
  double calculatePhaseAdvancePerStep() const;
  double calculateLeveledHeightScale(int legId, double stanceHeight) const;
  double calculateCoxaTargetAngle(int legId, const double& legPhase, const double& dutyFactor) const;
  double calculateFemurTargetAngle(const double& heightScale) const;
  double calculateTibiaTargetAngle(const double& legPhase, const double& heightScale, const double& dutyFactor) const;
  double calculateCommandedStride(int legId) const;
  double calculateLeveledHeighCorrection(int legId) const;

  void beginPoseTransition(Pose destination);
  void advancePoseTransition();
  void captureCurrentTargets(std::array<double, kLegCount * kLegJointCount>& targets) const;
  bool isTransitioningTo(Pose target) const;
  bool isInterruptingAnotherTransition() const;

  World& world_;
  GaitParameters parameters_;
  DriveMode driveMode_ = DriveMode::Automatic;

  bool isWalking_ = false;
  double gaitPhase_ = 0.0;

  GaitParameters::Gait activeGait_ = GaitParameters::Gait::Tripod;

  bool pendingSit_ = false;
  bool isSitting_ = false;
  std::optional<PoseTransition> poseTransition_;
  std::optional<Dance> dance_;

  std::array<double, kLegCount> sweepSign_;
  std::array<double, kLegCount> sideSign_;
  std::array<double, kLegCount> coxaLimit_;
  std::array<double, kLegCount> footReach_;
  std::array<double, kLegCount> lateralPush_;
  std::array<double, kLegCount> foreAftLegPosition_;
  std::array<int, kLegCount> legMountBodyIds_{};
  std::array<LegKinematics, kLegCount> legKinematics_{};
  std::array<StanceTarget, kLegCount> stanceTargets_{};

  std::array<std::array<double, kLegJointCount>, kLegCount> minimumTargetAngles_;
  std::array<std::array<double, kLegJointCount>, kLegCount> maximumTargetAngles_;
};
