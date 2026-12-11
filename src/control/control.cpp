#include "control/control.hpp"
#include "world/world.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <mujoco/mjmodel.h>
#include <mujoco/mjtype.h>
#include <mujoco/mujoco.h>
#include <numbers>
#include <stdexcept>
#include <sys/types.h>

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

constexpr double kSwingLift = 0.6;           // lower-leg fold at mid-swing (radians)
constexpr double kNominalStandHeight = 0.16; // trunk height of the stand pose

constexpr double kGaitOffset[3][6] = {{0.0, 0.5, 0.0, 0.5, 0.0, 0.5}, {0.0, 1.0 / 3, 2.0 / 3, 2.0 / 3, 1.0 / 3, 0.0}, {0.0, 1.0 / 6, 2.0 / 6, 3.0 / 6, 4.0 / 6, 5.0 / 6}};

constexpr double kGaitDuty[3] = {0.5, 2.0 / 3, 5.0 / 6};

constexpr double kMaximumLevelingStrength = 2.0;
constexpr double kLevelingHeightGain = 0.4;
constexpr double kMaximumLevelingHeightCorrection = 0.06;

struct LegWorkspace {
  double femurLength = 0.0;
  double tibiaLength = 0.0;
  double minimumFemur = 0.0;
  double maximumFemur = 0.0;
  double minimumTibia = 0.0;
  double maximumTibia = 0.0;
  double minimumReach = 0.0;
  double maximumReach = 0.0;
  double femurSweep = 0.0;
  double tibiaSweep = 0.0;
};

double reachAtTibia(const LegWorkspace& workspace, double tibia) {
  return std::sqrt(workspace.femurLength * workspace.femurLength + workspace.tibiaLength * workspace.tibiaLength +
                   2.0 * workspace.femurLength * workspace.tibiaLength * std::cos(tibia));
}

double tibiaOffsetAngle(const LegWorkspace& workspace, double tibia) {
  return std::atan2(workspace.tibiaLength * std::sin(tibia), workspace.femurLength + workspace.tibiaLength * std::cos(tibia));
}

LegWorkspace makeLegWorkspace(double femurLength, double tibiaLength, double minimumFemur, double maximumFemur, double minimumTibia, double maximumTibia) {
  LegWorkspace workspace;
  workspace.femurLength = femurLength;
  workspace.tibiaLength = tibiaLength;
  workspace.minimumFemur = minimumFemur;
  workspace.maximumFemur = maximumFemur;
  workspace.minimumTibia = minimumTibia;
  workspace.maximumTibia = maximumTibia;
  workspace.minimumReach = reachAtTibia(workspace, maximumTibia);
  workspace.maximumReach = reachAtTibia(workspace, minimumTibia);
  workspace.femurSweep = maximumFemur - minimumFemur;
  workspace.tibiaSweep = maximumTibia - minimumTibia;
  return workspace;
}

double clampAngleIntoSector(double angle, double sectorStart, double sectorSweep) {
  double relativeAngle = std::fmod(angle - sectorStart, 2.0 * std::numbers::pi);
  if (relativeAngle < 0.0)
    relativeAngle += 2.0 * std::numbers::pi;
  return sectorStart + std::min(relativeAngle, sectorSweep);
}

LegPlanePoint nearestPointOnArc(LegPlanePoint center, double radius, double startAngle, double sweep, LegPlanePoint target) {
  const double bearing = std::atan2(target.downward - center.downward, target.radial - center.radial);
  const double arcAngle = clampAngleIntoSector(bearing, startAngle, sweep);
  return {center.radial + radius * std::cos(arcAngle), center.downward + radius * std::sin(arcAngle)};
}

// Reach violations keep the foot's bearing toward the target: the gait relies
// on direction-preserving reach adjustment.
LegPlanePoint restoreReachAlongBearing(const LegWorkspace& workspace, double reach, double tibiaAtReach, LegPlanePoint target) {
  const double bearing = std::atan2(target.downward, target.radial);
  const double sectorStart = tibiaOffsetAngle(workspace, tibiaAtReach) + workspace.minimumFemur;
  const double projectedBearing = clampAngleIntoSector(bearing, sectorStart, workspace.femurSweep);
  return {reach * std::cos(projectedBearing), reach * std::sin(projectedBearing)};
}

bool workspaceContains(const LegWorkspace& workspace, LegPlanePoint target) {
  const double distance = std::hypot(target.radial, target.downward);
  if (distance < workspace.minimumReach || distance > workspace.maximumReach)
    return false;
  const double tibiaCosine =
      (distance * distance - workspace.femurLength * workspace.femurLength - workspace.tibiaLength * workspace.tibiaLength) / (2.0 * workspace.femurLength * workspace.tibiaLength);
  const double tibia = std::acos(std::clamp(tibiaCosine, -1.0, 1.0));
  const double femur = std::atan2(target.downward, target.radial) - tibiaOffsetAngle(workspace, tibia);
  return femur >= workspace.minimumFemur && femur <= workspace.maximumFemur;
}

LegPlanePoint nearestBoundaryPoint(const LegWorkspace& workspace, LegPlanePoint target) {
  const LegPlanePoint femurOrigin{0.0, 0.0};
  const LegPlanePoint minimumFemurCenter{workspace.femurLength * std::cos(workspace.minimumFemur), workspace.femurLength * std::sin(workspace.minimumFemur)};
  const LegPlanePoint maximumFemurCenter{workspace.femurLength * std::cos(workspace.maximumFemur), workspace.femurLength * std::sin(workspace.maximumFemur)};
  const double outerArcStart = tibiaOffsetAngle(workspace, workspace.minimumTibia) + workspace.minimumFemur;
  const double innerArcStart = tibiaOffsetAngle(workspace, workspace.maximumTibia) + workspace.minimumFemur;

  const std::array<LegPlanePoint, 4> boundaryPoints{
      nearestPointOnArc(femurOrigin, workspace.maximumReach, outerArcStart, workspace.femurSweep, target),
      nearestPointOnArc(femurOrigin, workspace.minimumReach, innerArcStart, workspace.femurSweep, target),
      nearestPointOnArc(minimumFemurCenter, workspace.tibiaLength, workspace.minimumFemur + workspace.minimumTibia, workspace.tibiaSweep, target),
      nearestPointOnArc(maximumFemurCenter, workspace.tibiaLength, workspace.maximumFemur + workspace.minimumTibia, workspace.tibiaSweep, target)};

  const auto distanceSquared = [&](LegPlanePoint point) {
    const double radialDelta = point.radial - target.radial;
    const double downwardDelta = point.downward - target.downward;
    return radialDelta * radialDelta + downwardDelta * downwardDelta;
  };
  return *std::min_element(boundaryPoints.begin(), boundaryPoints.end(), [&](LegPlanePoint left, LegPlanePoint right) { return distanceSquared(left) < distanceSquared(right); });
}
} // namespace

Control::Control(World& world) : world_(world) { rebindModel(); }

void Control::holdStandPose() {
  isWalking_ = false;
  pendingSit_ = false;
  isSitting_ = false;
  poseTransition_.reset();

  clearStanceTargets();
  updateStaticStandTargets();
}

void Control::startWalking() {
  isWalking_ = true;
  gaitPhase_ = 0.0;
  activeGait_ = parameters_.gait;
  pendingSit_ = false;
  isSitting_ = false;
  poseTransition_.reset();

  clearStanceTargets();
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
  rebindModel();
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

  // Gait phase is Control's own clock accumulated one step at time
  // thus live frequency change bends the trajectory from where it is instead of teleporting it by (new frequency x elapsed time)
  const double cycles = gaitPhase_;
  const int gaitIndex = static_cast<int>(activeGait_);
  const double dutyFactor = kGaitDuty[gaitIndex];

  for (int legId = 0; legId < kLegCount; ++legId) {
    const double legPhase = std::fmod(cycles + kGaitOffset[gaitIndex][legId], 1.0);
    const double heightScale = calculateLeveledHeightScale(legId, parameters_.stanceHeight);
    const double coxaTargetAngle = calculateCoxaTargetAngle(legId, legPhase, dutyFactor);
    const double femurTargetAngle = calculateFemurTargetAngle(heightScale);
    const double tibiaTargetAngle = calculateTibiaTargetAngle(legPhase, heightScale, dutyFactor);

    const bool legIsInStancePhase = legPhase < dutyFactor;
    if (legIsInStancePhase) {
      setTerrainAwareStanceTarget(legId, coxaTargetAngle, parameters_.stanceHeight);
      continue;
    }

    stanceTargets_[legId].active = false;
    setLegTargetAngles(legId, coxaTargetAngle, femurTargetAngle, tibiaTargetAngle);
  }

  const double previousGaitPhase = gaitPhase_;
  gaitPhase_ += calculatePhaseAdvancePerStep();

  if (isDancing())
    advanceDance();

  const bool justFinishedFullGaitCycle = std::floor(gaitPhase_) > std::floor(previousGaitPhase);
  const bool hasNewGaitToSwitch = parameters_.gait != activeGait_;
  const bool shouldAdoptNewGait = justFinishedFullGaitCycle && hasNewGaitToSwitch;

  if (shouldAdoptNewGait) {
    adoptNewGait();
  }

  if (pendingSit_ && justFinishedFullGaitCycle) {
    beginPoseTransition(Pose::Sit);
  }
}

void Control::rebindModel() {
  for (int legId = 0; legId < kLegCount; ++legId) {
    const int legBodyId = findLegBodyIdBy(world_.model(), legId);
    const int femurBodyId = findFemurBodyIdBy(world_.model(), legId);
    const int tibiaBodyId = findTibiaBodyIdBy(world_.model(), legId);
    const int footGeometryId = findFootGeometryIdBy(world_.model(), legId);
    const int footSiteId = findFootSiteIdBy(world_.model(), legId);
    bool isMissingBodyComponent = legBodyId < 0 || femurBodyId < 0 || tibiaBodyId < 0 || footGeometryId < 0 || footSiteId < 0;
    if (isMissingBodyComponent)
      throw std::runtime_error("model is missing some leg bodies or feet component");

    legMountBodyIds_[legId] = legBodyId;
    const int coxaActuator = findCoxaActuatorIdBy(world_.model(), legId);
    if (coxaActuator < 0)
      throw std::runtime_error("model is missing a coxa actuator");
    coxaLimit_[legId] = world_.model().actuator_ctrlrange[2 * coxaActuator + 1];
    foreAftLegPosition_[legId] = world_.model().body_pos[kSpatialDimensions * legBodyId];
    sideSign_[legId] = world_.model().body_pos[kSpatialDimensions * legBodyId + 1] > 0.0 ? 1.0 : -1.0;

    // mount direction at spawn;
    const mjtNum mountForward[kSpatialDimensions] = {1, 0, 0};
    mjtNum mountForwardWorld[kSpatialDimensions] = {0, 0, 0};
    mju_rotVecQuat(mountForwardWorld, mountForward, &world_.data().xquat[4 * legBodyId]);
    sweepSign_[legId] = mountForwardWorld[1] > 0.0 ? -1.0 : 1.0;
    lateralPush_[legId] = sweepSign_[legId] * mountForwardWorld[0];

    // stance reach: horizontal coxa-axis-to-foot distance in the stand pose.
    const double coxaLength = world_.model().body_pos[kSpatialDimensions * femurBodyId];
    const double femurLength = world_.model().body_pos[kSpatialDimensions * tibiaBodyId];
    const double tibiaLength = world_.model().site_pos[kSpatialDimensions * footSiteId];

    legKinematics_[legId] = {coxaLength, femurLength, tibiaLength};
    footReach_[legId] = coxaLength + femurLength * std::cos(kStandFemur) + tibiaLength * std::cos(kStandFemur + kStandTibia);

    for (int jointIndex = 0; jointIndex < kLegJointCount; ++jointIndex) {
      char actuatorName[32];
      std::snprintf(actuatorName, sizeof(actuatorName), "leg%d_%s", legId, kStandPose[jointIndex].joint);

      const int actuatorId = mj_name2id(&world_.model(), mjOBJ_ACTUATOR, actuatorName);
      if (actuatorId < 0)
        throw std::runtime_error(std::string("model is missing actuator '") + actuatorName + "'");

      const int jointId = world_.model().actuator_trnid[2 * actuatorId];
      double minimum = -std::numeric_limits<double>::infinity();
      double maximum = std::numeric_limits<double>::infinity();

      if (world_.model().actuator_ctrllimited[actuatorId]) {
        minimum = world_.model().actuator_ctrlrange[2 * actuatorId];
        maximum = world_.model().actuator_ctrlrange[2 * actuatorId + 1];
      }

      if (world_.model().jnt_limited[jointId]) {
        minimum = std::max(minimum, static_cast<double>(world_.model().jnt_range[2 * jointId]));
        maximum = std::min(maximum, static_cast<double>(world_.model().jnt_range[2 * jointId + 1]));
      }

      minimumTargetAngles_[legId][jointIndex] = minimum;
      maximumTargetAngles_[legId][jointIndex] = maximum;
    }
  }
}

void Control::updateStaticStandTargets() {
  for (int legId = 0; legId < kLegCount; ++legId) {
    setTerrainAwareStanceTarget(legId, kStandCoxa, kNominalStandHeight);
  }
}

void Control::clearStanceTargets() {
  for (StanceTarget& target : stanceTargets_)
    target.active = false;
}

std::optional<WorldPosition> Control::inclinedStanceWorldTarget(int legId, double x, double y, double stanceHeight) const {
  const std::optional<TerrainObservation> terrain = world_.observeTerrain(x, y);
  if (!terrain || terrain->normal[2] > 0.999)
    return std::nullopt;
  const int mountBodyId = legMountBodyIds_[legId];
  const double mountX = world_.data().xpos[kSpatialDimensions * mountBodyId];
  const double mountY = world_.data().xpos[kSpatialDimensions * mountBodyId + 1];
  const double mountZ = world_.data().xpos[kSpatialDimensions * mountBodyId + 2];
  const std::optional<TerrainObservation> mountTerrain = world_.observeTerrain(mountX, mountY);
  if (!mountTerrain)
    return std::nullopt;
  const double terrainRelativeHeight = terrain->position[2] - mountTerrain->position[2];
  const double levelingCorrection = calculateLeveledHeighCorrection(legId);
  return WorldPosition{x, y, mountZ - stanceHeight + terrainRelativeHeight + levelingCorrection};
}

void Control::setTerrainAwareStanceTarget(int legId, double coxa, double stanceHeight) {
  const auto useFlatGroundStanceTarget = [&] {
    stanceTargets_[legId].active = false;
    const double heightScale = calculateLeveledHeightScale(legId, stanceHeight);
    setLegTargetAngles(legId, coxa, calculateFemurTargetAngle(heightScale), kStandTibia * heightScale);
  };

  if (parameters_.levelingStrength == 0.0) {
    useFlatGroundStanceTarget();
    return;
  }

  StanceTarget& anchor = stanceTargets_[legId];
  const FootObservation foot = world_.observeFoot(legId);
  const bool footOnTerrain = !foot.terrainContacts.empty();

  if (!anchor.active) {
    const HorizontalPosition aim = footOnTerrain ? HorizontalPosition{foot.tipPosition[0], foot.tipPosition[1]} : calculateNominalFootPosition(legId, coxa);
    const std::optional<WorldPosition> worldTarget = inclinedStanceWorldTarget(legId, aim.x, aim.y, stanceHeight);
    if (!worldTarget) {
      useFlatGroundStanceTarget();
      return;
    }
    const LegJointTargets jointTargets = solveLegInverseKinematics(legId, *worldTarget);
    if (footOnTerrain)
      anchor = {true, foot.tipPosition[0], foot.tipPosition[1], worldTarget->z};
    setLegTargetAngles(legId, jointTargets.coxa, jointTargets.femur, jointTargets.tibia);
    return;
  }

  const std::optional<TerrainObservation> anchorTerrain = world_.observeTerrain(anchor.x, anchor.y);
  if (!anchorTerrain) {
    useFlatGroundStanceTarget();
    return;
  }
  const WorldPosition worldTarget{anchor.x, anchor.y, anchorTerrain->position[2] + calculateLeveledHeighCorrection(legId)};
  const LegJointTargets jointTargets = solveLegInverseKinematics(legId, worldTarget);
  setLegTargetAngles(legId, jointTargets.coxa, jointTargets.femur, jointTargets.tibia);
}

HorizontalPosition Control::calculateNominalFootPosition(int legId, double coxa) const {
  const int mountBodyId = legMountBodyIds_[legId];
  const mjtNum localFootPosition[kSpatialDimensions] = {footReach_[legId] * std::cos(coxa), footReach_[legId] * std::sin(coxa), 0.0};

  mjtNum rotatedFootPosition[kSpatialDimensions] = {};
  mju_rotVecQuat(rotatedFootPosition, localFootPosition, &world_.data().xquat[4 * mountBodyId]);

  return HorizontalPosition{world_.data().xpos[kSpatialDimensions * mountBodyId] + rotatedFootPosition[0],
                            world_.data().xpos[kSpatialDimensions * mountBodyId + 1] + rotatedFootPosition[1]};
}

LegJointTargets Control::solveLegInverseKinematics(int legId, const WorldPosition& worldTargetPosition) const {
  const int mountBodyId = legMountBodyIds_[legId];
  const WorldPosition worldOffsetPosition = {
      worldTargetPosition.x - world_.data().xpos[kSpatialDimensions * mountBodyId],
      worldTargetPosition.y - world_.data().xpos[kSpatialDimensions * mountBodyId + 1],
      worldTargetPosition.z - world_.data().xpos[kSpatialDimensions * mountBodyId + 2],
  };

  mjtNum inverseMountRotation[4];
  mju_negQuat(inverseMountRotation, &world_.data().xquat[4 * mountBodyId]);
  mjtNum localTargetPositionValues[kSpatialDimensions] = {};
  mjtNum worldOffsetPositionValues[kSpatialDimensions] = {worldOffsetPosition.x, worldOffsetPosition.y, worldOffsetPosition.z};
  mju_rotVecQuat(localTargetPositionValues, worldOffsetPositionValues, inverseMountRotation);

  const WorldPosition localTargetPosition = {localTargetPositionValues[0], localTargetPositionValues[1], localTargetPositionValues[2]};

  const double coxa = std::clamp(std::atan2(localTargetPosition.y, localTargetPosition.x), minimumTargetAngles_[legId][0], maximumTargetAngles_[legId][0]);

  const LegPlanePoint target{std::hypot(localTargetPosition.x, localTargetPosition.y) - legKinematics_[legId].coxaOffset, -localTargetPosition.z};
  const LegPlanePoint projected = projectIntoLegWorkspace(legId, target);

  const LegKinematics& kinematics = legKinematics_[legId];
  const double projectedDistanceSquared = projected.radial * projected.radial + projected.downward * projected.downward;
  const double femurLengthSquared = kinematics.femurLength * kinematics.femurLength;
  const double tibiaLengthSquared = kinematics.tibiaLength * kinematics.tibiaLength;
  const double cosineDenominator = 2.0 * kinematics.femurLength * kinematics.tibiaLength;
  const double tibiaCosine = std::clamp((projectedDistanceSquared - femurLengthSquared - tibiaLengthSquared) / cosineDenominator, -1.0, 1.0);
  const double tibia = std::acos(tibiaCosine);

  const double targetDirectionAngle = std::atan2(projected.downward, projected.radial);
  const double tibiaHorizontalReach = kinematics.femurLength + kinematics.tibiaLength * std::cos(tibia);
  const double tibiaVerticalReach = kinematics.tibiaLength * std::sin(tibia);
  const double tibiaOffset = std::atan2(tibiaVerticalReach, tibiaHorizontalReach);
  const double femur = targetDirectionAngle - tibiaOffset;

  return LegJointTargets{coxa, femur, tibia};
}

LegPlanePoint Control::projectIntoLegWorkspace(int legId, LegPlanePoint target) const {
  const LegKinematics& kinematics = legKinematics_[legId];
  const LegWorkspace workspace = makeLegWorkspace(kinematics.femurLength, kinematics.tibiaLength, minimumTargetAngles_[legId][1], maximumTargetAngles_[legId][1],
                                                  minimumTargetAngles_[legId][2], maximumTargetAngles_[legId][2]);
  const double distance = std::hypot(target.radial, target.downward);
  if (distance < workspace.minimumReach)
    return restoreReachAlongBearing(workspace, workspace.minimumReach, workspace.maximumTibia, target);
  if (distance > workspace.maximumReach)
    return restoreReachAlongBearing(workspace, workspace.maximumReach, workspace.minimumTibia, target);
  if (workspaceContains(workspace, target))
    return target;
  return nearestBoundaryPoint(workspace, target);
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
  clearStanceTargets();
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
    for (int jointIndex = 0; jointIndex < kLegJointCount; ++jointIndex) {
      char actuatorName[32];
      std::snprintf(actuatorName, sizeof(actuatorName), "leg%d_%s", legId, kStandPose[jointIndex].joint);
      const int actuatorId = mj_name2id(&world_.model(), mjOBJ_ACTUATOR, actuatorName);
      targets[legId * kLegJointCount + jointIndex] = world_.data().ctrl[actuatorId];
    }
  }
}

int Control::findLegBodyIdBy(const mjModel& model, int legId) const {
  char legName[16];
  std::snprintf(legName, sizeof(legName), "leg%d", legId);
  return mj_name2id(&model, mjOBJ_BODY, legName);
}

int Control::findFemurBodyIdBy(const mjModel& model, int legId) const {
  char femurName[16];
  std::snprintf(femurName, sizeof(femurName), "leg%d_femur", legId);
  return mj_name2id(&model, mjOBJ_BODY, femurName);
}

int Control::findTibiaBodyIdBy(const mjModel& model, int legId) const {
  char tibiaName[16];
  std::snprintf(tibiaName, sizeof(tibiaName), "leg%d_tibia", legId);
  return mj_name2id(&model, mjOBJ_BODY, tibiaName);
}

int Control::findFootGeometryIdBy(const mjModel& model, int legId) const {
  char footName[16];
  std::snprintf(footName, sizeof(footName), "leg%d_foot", legId);
  return mj_name2id(&model, mjOBJ_GEOM, footName);
}

int Control::findCoxaActuatorIdBy(const mjModel& model, int legId) const {
  char coxaActuatorName[32];
  std::snprintf(coxaActuatorName, sizeof(coxaActuatorName), "leg%d_coxa", legId);
  return mj_name2id(&model, mjOBJ_ACTUATOR, coxaActuatorName);
}

int Control::findFootSiteIdBy(const mjModel& model, int legId) const {
  char footName[32];
  std::snprintf(footName, sizeof(footName), "leg%d_foot_tip", legId);
  return mj_name2id(&model, mjOBJ_SITE, footName);
}

void Control::adoptNewGait() {
  activeGait_ = parameters_.gait;
  gaitPhase_ = 0.0;
  clearStanceTargets();
}

double Control::calculateSmoothstepBlendFraction(const double& timeFraction) const {
  // smoothstep polynomial ->  3t² − 2t³ = t²(3 − 2t)
  return timeFraction * timeFraction * (3.0 - 2.0 * timeFraction);
}

double Control::calculatePhaseAdvancePerStep() const { return world_.timestep() * parameters_.frequency * parameters_.speed; }

double Control::calculateLeveledHeighCorrection(int legId) const {
  const double strength = std::clamp(parameters_.levelingStrength, 0.0, kMaximumLevelingStrength);

  const double requestedCorrection = kLevelingHeightGain * strength * world_.trunkPitch() * foreAftLegPosition_[legId];
  return std::clamp(requestedCorrection, -kMaximumLevelingHeightCorrection, kMaximumLevelingHeightCorrection);
}

double Control::calculateLeveledHeightScale(int legId, double stanceHeight) const { return (stanceHeight + calculateLeveledHeighCorrection(legId)) / kNominalStandHeight; }

double Control::calculateCoxaTargetAngle(int legId, const double& legPhase, const double& dutyFactor) const {
  const double turnStride = footReach_[legId] * parameters_.turnRate / (parameters_.frequency * parameters_.speed);
  const double commandedStride = calculateCommandedStride(legId);
  const double effectiveStride = commandedStride + sideSign_[legId] * turnStride;
  const double strideLimit = 2 * footReach_[legId] * std::sin(coxaLimit_[legId]);
  const double peakCoxaAngleForStride = std::asin(std::clamp(effectiveStride, -strideLimit, strideLimit) / (2 * footReach_[legId]));
  const double coxaSweep = sweepSign_[legId] * peakCoxaAngleForStride;

  if (legPhase < dutyFactor) {
    const double stanceProgress = legPhase / dutyFactor;
    return coxaSweep * std::cos(std::numbers::pi * stanceProgress);
  };
  const double swingProgress = (legPhase - dutyFactor) / (1.0 - dutyFactor);
  return -coxaSweep * std::cos(std::numbers::pi * swingProgress);
}

double Control::calculateCommandedStride(int legId) const {
  if (isAutomatic())
    return parameters_.stride;
  double forward = parameters_.forward;
  double lateral = parameters_.lateral;
  const double commandLength = std::hypot(forward, lateral);
  if (commandLength > 1.0) {
    forward /= commandLength;
    lateral /= commandLength;
  }
  return parameters_.stride * (forward + lateral * lateralPush_[legId]);
}

double Control::calculateFemurTargetAngle(const double& heightScale) const { return kStandFemur * heightScale; }

double Control::calculateTibiaTargetAngle(const double& legPhase, const double& heightScale, const double& dutyFactor) const {
  const double tibia = kStandTibia * heightScale;
  if (legPhase < dutyFactor)
    return tibia;

  const double swingProgress = (legPhase - dutyFactor) / (1.0 - dutyFactor);
  return tibia - kSwingLift * std::sin(std::numbers::pi * swingProgress);
}

void Control::setLegTargetAngles(int legId, double coxa, double femur, double tibia) {
  const std::array<double, kLegJointCount> requestedTargets{coxa, femur, tibia};
  for (int jointIndex = 0; jointIndex < kLegJointCount; ++jointIndex) {
    char actuatorName[32];
    std::snprintf(actuatorName, sizeof(actuatorName), "leg%d_%s", legId, kStandPose[jointIndex].joint);

    const double target = std::clamp(requestedTargets[jointIndex], minimumTargetAngles_[legId][jointIndex], maximumTargetAngles_[legId][jointIndex]);

    world_.setActuatorTarget(actuatorName, target);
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
  dance.phase += calculatePhaseAdvancePerStep();

  ++dance.stepsElapsed;

  const double finalPhase = kDanceKeyframes[std::size(kDanceKeyframes) - 1].phase;
  const bool hasReachedFinalPhase = dance.phase >= finalPhase;
  const bool hasReachedMinimumDuration = dance.stepsElapsed >= kMinimumDanceSteps;
  const bool shouldStopDance = hasReachedFinalPhase && hasReachedMinimumDuration;

  if (shouldStopDance)
    stopDance();
}
