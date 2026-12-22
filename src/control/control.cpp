#include "control/control.hpp"
#include "control/leg_model.hpp"
#include "world/world.hpp"
#include <algorithm>
#include <array>
#include <stdexcept>

Control::Control(World& world)
    : world_(world), legModel_(world, kStandFemur, kStandTibia), gaitEngine_(kStandFemur, kStandTibia), stanceController_(world, legModel_),
      poseMachine_(world, legModel_, stanceController_) {}

void Control::holdStandPose() {
  poseMachine_.holdStandPose();
  stanceController_.clearAnchors();
  updateStaticStandTargets();
}

void Control::startWalking() {
  poseMachine_.startWalking();
  gaitEngine_.start(command_.gait);
  stanceController_.clearAnchors();
}

void Control::sit() {
  stopDance();
  poseMachine_.commandSit();
}

void Control::stand() {
  stopDance();
  poseMachine_.commandStand();
}

void Control::startDance() {
  if (!poseMachine_.isWalking() || !isAutomatic() || poseMachine_.isSitCommanded() || isDancing())
    return;

  dance_.emplace(parameters_, command_);
}

void Control::stopDance() {
  if (!isDancing())
    return;

  parameters_ = dance_->savedTunables();
  command_ = dance_->savedCommand();
  dance_.reset();
}

bool Control::isDancing() const { return dance_.has_value(); }

bool Control::isSitCommanded() const { return poseMachine_.isSitCommanded(); }

void Control::useAutomaticDriveMode() {
  stopDance();

  driveMode_ = DriveMode::Automatic;
  command_.forward = 0.0;
  command_.lateral = 0.0;
  command_.turnRate = 0.0;
}

void Control::useManualDriveMode() {
  stopDance();

  driveMode_ = DriveMode::Manual;
  command_.forward = 0.0;
  command_.lateral = 0.0;
  command_.turnRate = 0.0;
}

void Control::resetGaitParameters() {
  if (isDancing())
    dance_.reset();
  parameters_ = GaitParameters{};
  command_ = DriveCommand{};
}

void Control::resetForNewModel() {
  legModel_.rebind(world_);
  resetGaitParameters();
  startWalking();
}

void Control::update() {
  if (poseMachine_.isTransitioning()) {
    const PoseMachine::PoseFrame frame = poseMachine_.advanceTransition();
    for (int legId = 0; legId < kLegCount; ++legId) {
      const LegJointTargets& targets = frame.legTargets[legId];
      setLegTargetAngles(legId, targets.coxa, targets.femur, targets.tibia);
    }
    if (frame.finished && frame.destination == PoseMachine::Pose::Stand)
      startWalking();
    return;
  }

  if (!poseMachine_.isWalking() && !poseMachine_.isSitting())
    updateStaticStandTargets();

  if (!poseMachine_.isWalking())
    return;

  if (isDancing()) {
    const Dance::Choreography choreography = dance_->keyframe(parameters_);
    parameters_ = choreography.tunables;
    command_ = choreography.command;
  }

  std::array<double, kLegCount> heightScales;
  for (int legId = 0; legId < kLegCount; ++legId)
    heightScales[legId] = stanceController_.leveledHeightScale(legId, parameters_.stanceHeight, parameters_.levelingStrength);

  const GaitEngine::StepResult gaitStep = gaitEngine_.advance(world_.timestep(), parameters_, command_, isManual(), legModel_, heightScales);

  for (int legId = 0; legId < kLegCount; ++legId) {
    const GaitEngine::LegTrajectory& trajectory = gaitStep.legs[legId];
    if (trajectory.inStance) {
      applyStanceTargets(legId, trajectory.coxa, parameters_.stanceHeight);
      continue;
    }

    stanceController_.releaseAnchor(legId);
    setLegTargetAngles(legId, trajectory.coxa, trajectory.femur, trajectory.tibia);
  }

  if (isDancing() && dance_->advance(GaitEngine::phaseAdvancePerStep(world_.timestep(), parameters_)))
    stopDance();

  if (gaitStep.adoptedNewGait)
    stanceController_.clearAnchors();

  if (gaitStep.completedCycle)
    poseMachine_.completePendingSit();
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

void Control::setLegTargetAngles(int legId, double coxa, double femur, double tibia) {
  const std::array<double, kLegJointCount> requestedTargets{coxa, femur, tibia};
  const LegBinding& binding = legModel_.leg(legId);
  for (int jointIndex = 0; jointIndex < kLegJointCount; ++jointIndex) {
    const double target = std::clamp(requestedTargets[jointIndex], binding.minimumTargetAngles[jointIndex], binding.maximumTargetAngles[jointIndex]);
    world_.setActuatorTarget(binding.actuatorIds[jointIndex], target);
  }
}