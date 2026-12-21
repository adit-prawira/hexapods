#include "control/leg_model.hpp"
#include "world/morphology.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <mujoco/mujoco.h>
#include <stdexcept>
#include <string>

namespace {
constexpr const char* kJointNames[kLegJointCount] = {"coxa", "femur", "tibia"};
int findLegBodyIdBy(const mjModel& model, int legId) {
  char legName[16];
  std::snprintf(legName, sizeof(legName), "leg%d", legId);
  return mj_name2id(&model, mjOBJ_BODY, legName);
};

int findFemurBodyIdBy(const mjModel& model, int legId) {
  char femurName[16];
  std::snprintf(femurName, sizeof(femurName), "leg%d_femur", legId);
  return mj_name2id(&model, mjOBJ_BODY, femurName);
};

int findTibiaBodyIdBy(const mjModel& model, int legId) {
  char tibiaName[16];
  std::snprintf(tibiaName, sizeof(tibiaName), "leg%d_tibia", legId);
  return mj_name2id(&model, mjOBJ_BODY, tibiaName);
};

int findFootGeometryIdBy(const mjModel& model, int legId) {
  char footName[16];
  std::snprintf(footName, sizeof(footName), "leg%d_foot", legId);
  return mj_name2id(&model, mjOBJ_GEOM, footName);
};

int findCoxaActuatorIdBy(const mjModel& model, int legId) {
  char coxaActuatorName[32];
  std::snprintf(coxaActuatorName, sizeof(coxaActuatorName), "leg%d_coxa", legId);
  return mj_name2id(&model, mjOBJ_ACTUATOR, coxaActuatorName);
};

int findFootSiteIdBy(const mjModel& model, int legId) {
  char footName[32];
  std::snprintf(footName, sizeof(footName), "leg%d_foot_tip", legId);
  return mj_name2id(&model, mjOBJ_SITE, footName);
};
} // namespace

LegModel::LegModel(World& world, double standFemur, double standTibia) : standFemur_(standFemur), standTibia_(standTibia) { bind(world); }

void LegModel::rebind(World& world) { bind(world); }

void LegModel::bind(World& world) {
  const mjModel& model = world.model();
  const mjData& data = world.data();

  for (int legId = 0; legId < kLegCount; ++legId) {
    LegBinding& binding = legs_[legId];
    const int legBodyId = findLegBodyIdBy(model, legId);
    const int femurBodyId = findFemurBodyIdBy(model, legId);
    const int tibiaBodyId = findTibiaBodyIdBy(model, legId);
    const int footGeometryId = findFootGeometryIdBy(model, legId);
    const int footSiteId = findFootSiteIdBy(model, legId);
    bool isMissingBodyComponent = legBodyId < 0 || femurBodyId < 0 || tibiaBodyId < 0 || footGeometryId < 0 || footSiteId < 0;
    if (isMissingBodyComponent)
      throw std::runtime_error("model is missing some leg bodies or feet component");

    binding.mountBodyId = legBodyId;
    const int coxaActuator = findCoxaActuatorIdBy(model, legId);
    if (coxaActuator < 0)
      throw std::runtime_error("model is missing a coxa actuator");

    binding.coxaLimit = model.actuator_ctrlrange[2 * coxaActuator + 1];
    binding.foreAftPosition = model.body_pos[kSpatialDimensions * legBodyId];
    binding.sideSign = model.body_pos[kSpatialDimensions * legBodyId + 1] > 0.0 ? 1.0 : -1.0;

    // mount direction at spawn;
    const mjtNum mountForward[kSpatialDimensions] = {1, 0, 0};
    mjtNum mountForwardWorld[kSpatialDimensions] = {0, 0, 0};
    mju_rotVecQuat(mountForwardWorld, mountForward, &data.xquat[4 * legBodyId]);
    binding.sweepSign = mountForwardWorld[1] > 0.0 ? -1.0 : 1.0;
    binding.lateralPush = binding.sweepSign * mountForwardWorld[0];

    // stance reach: horizontal coxa-axis-to-foot distance in the stand pose.
    const double coxaLength = model.body_pos[kSpatialDimensions * femurBodyId];
    const double femurLength = model.body_pos[kSpatialDimensions * tibiaBodyId];
    const double tibiaLength = model.site_pos[kSpatialDimensions * footSiteId];

    binding.kinematics = {coxaLength, femurLength, tibiaLength};
    binding.footReach = coxaLength + femurLength * std::cos(standFemur_) + tibiaLength * std::cos(standFemur_ + standTibia_);

    for (int jointIndex = 0; jointIndex < kLegJointCount; ++jointIndex) {
      char actuatorName[32];
      std::snprintf(actuatorName, sizeof(actuatorName), "leg%d_%s", legId, kJointNames[jointIndex]);

      const int actuatorId = mj_name2id(&model, mjOBJ_ACTUATOR, actuatorName);
      if (actuatorId < 0)
        throw std::runtime_error(std::string("model is missing actuator '") + actuatorName + "'");
      binding.actuatorIds[jointIndex] = actuatorId;

      const int jointId = model.actuator_trnid[2 * actuatorId];
      double minimum = -std::numeric_limits<double>::infinity();
      double maximum = std::numeric_limits<double>::infinity();

      if (model.actuator_ctrllimited[actuatorId]) {
        minimum = model.actuator_ctrlrange[2 * actuatorId];
        maximum = model.actuator_ctrlrange[2 * actuatorId + 1];
      }

      if (model.jnt_limited[jointId]) {
        minimum = std::max(minimum, static_cast<double>(model.jnt_range[2 * jointId]));
        maximum = std::min(maximum, static_cast<double>(model.jnt_range[2 * jointId + 1]));
      }

      binding.minimumTargetAngles[jointIndex] = minimum;
      binding.maximumTargetAngles[jointIndex] = maximum;
    }
  }
}
