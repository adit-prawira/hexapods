#include "world/world.hpp"
#include "mujoco/mujoco.h"
#include "world/morphology.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <mujoco/mjtype.h>
#include <mujoco/mjvisualize.h>
#include <optional>
#include <stdexcept>
#include <string>
#include <type_traits>

World::World(const std::string& modelPath) : terrain_(modelPath), model_(terrain_.model()) {
  data_ = mj_makeData(model_);
  // Compute derived quantities (body positions, etc.) so the world is in a
  // consistent, observable state from construction — before any step.
  mj_forward(model_, data_);

  // Trunk is the robot central body, and needed to be resolved once. Models without
  // a trunk simply cannot be resolved
  trunkBodyId_ = mj_name2id(model_, mjOBJ_BODY, "trunk");
  if (trunkBodyId_ >= 0)
    startTrunkXPosition_ = data_->xpos[kSpatialDimensions * trunkBodyId_];
  rebindLegIds();
}

World::~World() { mj_deleteData(data_); }

void World::applyPertubationForce(const mjvPerturb& perturb) {
  mju_zero(data_->xfrc_applied, kSpatialForceDimensions * model_->nbody);
  mjv_applyPerturbForce(model_, data_, &perturb);
}

void World::step() {
  mj_step(model_, data_);
  ++stepIndex_;
}

void World::reset() {
  mj_resetData(model_, data_);
  // Recompute derived quantities (xpos, xquat) so the world is observable
  // immediately after reset — same contract as construction. Without this,
  // the HUD reads one frame of stale pre-reset state after R.
  mj_forward(model_, data_);
  stepIndex_ = 0;
  if (trunkBodyId_ >= 0)
    startTrunkXPosition_ = data_->xpos[kSpatialDimensions * trunkBodyId_];
}

void World::loadTerrain(const std::string& modelPath) {
  Terrain replacementTerrain(modelPath);

  mjData* replacementTerrainData = mj_makeData(replacementTerrain.model());
  if (!replacementTerrainData)
    throw std::runtime_error("mj_makeData failed for '" + modelPath + "'");

  mj_forward(replacementTerrain.model(), replacementTerrainData);
  const int replacementTrunkBodyId = mj_name2id(replacementTerrain.model(), mjOBJ_BODY, "trunk");

  const double replacementStartTrunkXPosition = replacementTrunkBodyId >= 0 ? replacementTerrainData->xpos[kSpatialDimensions * replacementTrunkBodyId] : 0.0;

  const bool actuationWasEnabled = isActuationEnabled();

  terrain_.swap(replacementTerrain);
  mj_deleteData(data_);

  model_ = terrain_.model();
  data_ = replacementTerrainData;
  trunkBodyId_ = replacementTrunkBodyId;
  startTrunkXPosition_ = replacementStartTrunkXPosition;
  stepIndex_ = 0;
  rebindLegIds();

  if (actuationWasEnabled)
    enableActuation();
  else
    disabledActuation();
}

void World::enableActuation() { model_->opt.disableflags &= ~mjDSBL_ACTUATION; }

void World::disabledActuation() { model_->opt.disableflags |= mjDSBL_ACTUATION; }

bool World::isActuationEnabled() const { return (model_->opt.disableflags & mjDSBL_ACTUATION) == 0; }

void World::setActuatorTarget(int actuatorId, double target) {
  const bool isWithinActuatorRange = actuatorId >= 0 && actuatorId < model_->nu;
  if (!isWithinActuatorRange)
    throw std::runtime_error("actuator id is out of range: " + std::to_string(actuatorId));

  data_->ctrl[actuatorId] = target;
}

double World::maxJointTrackingError() const {
  double worst = 0.0;
  auto totalActuators = model_->nu;
  for (int actuator = 0; actuator < totalActuators; ++actuator) {
    const int joint = model_->actuator_trnid[2 * actuator];
    const int qpositionAddress = model_->jnt_qposadr[joint];
    const double error = std::abs(data_->qpos[qpositionAddress] - data_->ctrl[actuator]);
    worst = std::max(worst, error);
  }
  return worst;
}

double World::trunkPitch() const {
  checkTrunkRequirement();
  const mjtNum forward[kSpatialDimensions] = {1, 0, 0};
  mjtNum forwardWorld[kSpatialDimensions] = {0, 0, 0};
  mju_rotVecQuat(forwardWorld, forward, &data_->xquat[4 * trunkBodyId_]);
  return std::asin(std::clamp(forwardWorld[2], -1.0, 1.0));
}

double World::trunkHeight() const {
  checkTrunkRequirement();
  return data_->xpos[kSpatialDimensions * trunkBodyId_ + 2];
}

double World::traveledDistance() const {
  checkTrunkRequirement();
  return data_->xpos[kSpatialDimensions * trunkBodyId_] - startTrunkXPosition_;
}

FootObservation World::observeFoot(int legId) const {
  const bool modelHasCompleteFootDefinition = legId >= 0 && legId < kLegCount && footGeometryIds_[legId] >= 0 && footSiteIds_[legId] >= 0;

  if (!modelHasCompleteFootDefinition)
    throw std::runtime_error("model has no complete foot definitions for leg " + std::to_string(legId));

  const int footGeometryId = footGeometryIds_[legId];
  const int footSiteId = footSiteIds_[legId];

  FootObservation observation;

  for (int axis = 0; axis < kSpatialDimensions; ++axis)
    observation.tipPosition[axis] = data_->site_xpos[kSpatialDimensions * footSiteId + axis];

  for (int contactIndex = 0; contactIndex < data_->ncon; ++contactIndex) {
    const mjContact& contact = data_->contact[contactIndex];
    const bool shouldSkipInactiveContact = contact.exclude != 0;
    if (shouldSkipInactiveContact)
      continue;

    const bool footIsFirstObjectInContact = contact.geom[0] == footGeometryId;
    const bool footIsSecondObjectInContact = contact.geom[1] == footGeometryId;
    const bool isContactRelevantToObservedFoot = footIsFirstObjectInContact || footIsSecondObjectInContact;

    if (!isContactRelevantToObservedFoot)
      continue;

    const int terrainGeometryId = footIsFirstObjectInContact ? contact.geom[1] : contact.geom[0];
    const int contactInvolveValidTerrain = terrainGeometryId >= 0 && model_->geom_group[terrainGeometryId] == 0;

    if (!contactInvolveValidTerrain)
      continue;

    const double normalDirection = footIsFirstObjectInContact ? -1.0 : 1.0;
    TerrainContactObservation terrainContact;
    terrainContact.geometryId = terrainGeometryId;
    terrainContact.signedDistance = contact.dist;

    for (int axis = 0; axis < kSpatialDimensions; ++axis) {
      terrainContact.position[axis] = contact.pos[axis];
      terrainContact.normal[axis] = normalDirection * contact.frame[axis];
    }

    observation.terrainContacts.push_back(terrainContact);
  }

  return observation;
}

std::optional<TerrainObservation> World::observeTerrain(double x, double y) const {
  const double z = model_->stat.center[2] + 2.0 * model_->stat.extent;
  const mjtNum origin[kSpatialDimensions] = {x, y, z};

  const mjtNum downward[kSpatialDimensions] = {0.0, 0.0, -1.0};
  mjtByte includedGeometryGroups[mjNGROUP] = {};

  includedGeometryGroups[0] = 1;

  int geometryId = -1;
  mjtNum normal[kSpatialDimensions] = {};

  const mjtNum distance = mj_ray(model_, data_, origin, downward, includedGeometryGroups, 1, -1, &geometryId, normal);
  const bool terrainSurfaceWasFound = distance >= 0.0 && geometryId >= 0;
  if (!terrainSurfaceWasFound)
    return std::nullopt;

  const double normalDirection = normal[2] < 0.0 ? -1.0 : 1.0;
  TerrainObservation observation;
  observation.geometryId = geometryId;
  observation.position = {x, y, origin[2] - distance};

  for (int axis = 0; axis < kSpatialDimensions; ++axis)
    observation.normal[axis] = normalDirection * normal[axis];

  return observation;
}

void World::rebindLegIds() {
  for (int legId = 0; legId < kLegCount; ++legId) {
    char legMountName[16];
    char footGeometryName[32];
    char footSiteName[32];

    std::snprintf(legMountName, sizeof(legMountName), "leg%d", legId);
    std::snprintf(footGeometryName, sizeof(footGeometryName), "leg%d_foot", legId);
    std::snprintf(footSiteName, sizeof(footSiteName), "leg%d_foot_tip", legId);
    legMountBodyIds_[legId] = mj_name2id(model_, mjOBJ_BODY, legMountName);
    footGeometryIds_[legId] = mj_name2id(model_, mjOBJ_GEOM, footGeometryName);
    footSiteIds_[legId] = mj_name2id(model_, mjOBJ_SITE, footSiteName);
  }
}

LegMountObservation World::observeLegMount(int legId) const {
  const bool modelHasLegMount = legId >= 0 && legId < kLegCount && legMountBodyIds_[legId] >= 0;
  if (!modelHasLegMount)
    throw std::runtime_error("model has no leg mount for leg " + std::to_string(legId));

  const int mountBodyId = legMountBodyIds_[legId];
  const int mountPositionOffset = kSpatialDimensions * mountBodyId;
  const int mountMatrixOffset = kSpatialDimensions * kSpatialDimensions * mountBodyId;

  LegMountObservation observation;
  for (int axis = 0; axis < kSpatialDimensions; ++axis) {
    observation.position[axis] = data_->xpos[mountPositionOffset + axis];
    // xmat stores the mount rotation row-major; its columns are the mount's
    // local axes expressed in world coordinates.
    observation.forward[axis] = data_->xmat[mountMatrixOffset + kSpatialDimensions * axis];
    observation.left[axis] = data_->xmat[mountMatrixOffset + kSpatialDimensions * axis + 1];
    observation.up[axis] = data_->xmat[mountMatrixOffset + kSpatialDimensions * axis + 2];
  }
  return observation;
}

void World::checkTrunkRequirement() const {
  if (trunkBodyId_ < 0)
    throw std::runtime_error("model has no body 'trunk'");
}
