// Behavioral gates for the hexapods scenario harness. Each gate is a claim:
// "given [scenario], then [expectation]". Gates self-register with the
// Verification harness at startup; `make test` runs them.
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iterator>
#include <limits>
#include <map>
#include <numbers>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "control/control.hpp"
#include "events/command_interpreter.hpp"
#include "events/input_event.hpp"
#include "events/journal.hpp"
#include "session/terrain_switch.hpp"
#include "verification/scenario.hpp"
#include "world/terrain.hpp"
#include "world/world.hpp"

#include "scenario_helpers.hpp"

namespace {

using scenario_helpers::near;

// ---------------------------------------------------------------------------
// ik-workspace (issue #38): independent forward kinematics and workspace
// geometry, derived from MJCF only — no controller internals. The leg plane
// uses (radial, downward) measured from the femur origin (the coxa offset
// point); radial = hypot(localX, localY) - coxaOffset, downward = -localZ.
// ---------------------------------------------------------------------------

struct GateLegGeometry {
  double coxaOffset = 0.0;
  double femurLength = 0.0;
  double tibiaLength = 0.0;
  double coxaMinimum = 0.0;
  double coxaMaximum = 0.0;
  double femurMinimum = 0.0;
  double femurMaximum = 0.0;
  double tibiaMinimum = 0.0;
  double tibiaMaximum = 0.0;
  double minimumReach = 0.0;
  double maximumReach = 0.0;
};

double gateReachAtTibia(const GateLegGeometry& geometry, double tibia) {
  return std::sqrt(geometry.femurLength * geometry.femurLength + geometry.tibiaLength * geometry.tibiaLength + 2.0 * geometry.femurLength * geometry.tibiaLength * std::cos(tibia));
}

double gateOffsetAtTibia(const GateLegGeometry& geometry, double tibia) {
  return std::atan2(geometry.tibiaLength * std::sin(tibia), geometry.femurLength + geometry.tibiaLength * std::cos(tibia));
}

GateLegGeometry deriveGateLegGeometry(const World& world, int leg) {
  const mjModel& model = world.model();
  GateLegGeometry geometry;
  char name[32];
  std::snprintf(name, sizeof(name), "leg%d_femur", leg);
  const int femurBody = mj_name2id(&model, mjOBJ_BODY, name);
  std::snprintf(name, sizeof(name), "leg%d_tibia", leg);
  const int tibiaBody = mj_name2id(&model, mjOBJ_BODY, name);
  std::snprintf(name, sizeof(name), "leg%d_foot_tip", leg);
  const int footSite = mj_name2id(&model, mjOBJ_SITE, name);
  geometry.coxaOffset = model.body_pos[kSpatialDimensions * femurBody];
  geometry.femurLength = model.body_pos[kSpatialDimensions * tibiaBody];
  geometry.tibiaLength = model.site_pos[kSpatialDimensions * footSite];

  const std::array<const char*, 3> jointSuffix{"coxa", "femur", "tibia"};
  std::array<double, 3> minimum{};
  std::array<double, 3> maximum{};
  for (int jointIndex = 0; jointIndex < kLegJointCount; ++jointIndex) {
    std::snprintf(name, sizeof(name), "leg%d_%s", leg, jointSuffix[jointIndex]);
    const int actuator = mj_name2id(&model, mjOBJ_ACTUATOR, name);
    const int joint = model.actuator_trnid[2 * actuator];
    double lower = -std::numeric_limits<double>::infinity();
    double upper = std::numeric_limits<double>::infinity();
    if (model.actuator_ctrllimited[actuator]) {
      lower = model.actuator_ctrlrange[2 * actuator];
      upper = model.actuator_ctrlrange[2 * actuator + 1];
    }
    if (model.jnt_limited[joint]) {
      lower = std::max(lower, static_cast<double>(model.jnt_range[2 * joint]));
      upper = std::min(upper, static_cast<double>(model.jnt_range[2 * joint + 1]));
    }
    minimum[jointIndex] = lower;
    maximum[jointIndex] = upper;
  }
  geometry.coxaMinimum = minimum[0];
  geometry.coxaMaximum = maximum[0];
  geometry.femurMinimum = minimum[1];
  geometry.femurMaximum = maximum[1];
  geometry.tibiaMinimum = minimum[2];
  geometry.tibiaMaximum = maximum[2];
  geometry.minimumReach = gateReachAtTibia(geometry, geometry.tibiaMaximum);
  geometry.maximumReach = gateReachAtTibia(geometry, geometry.tibiaMinimum);
  return geometry;
}

// Independent planar forward kinematics: tip relative to the femur origin.
std::array<double, 2> gateForwardKinematicsPlane(const GateLegGeometry& geometry, double femur, double tibia) {
  return {geometry.femurLength * std::cos(femur) + geometry.tibiaLength * std::cos(femur + tibia),
          geometry.femurLength * std::sin(femur) + geometry.tibiaLength * std::sin(femur + tibia)};
}

bool gatePointIsFeasible(const GateLegGeometry& geometry, double radial, double downward) {
  const double distance = std::hypot(radial, downward);
  if (distance < geometry.minimumReach - 1e-9 || distance > geometry.maximumReach + 1e-9)
    return false;
  const double tibiaCosine =
      (distance * distance - geometry.femurLength * geometry.femurLength - geometry.tibiaLength * geometry.tibiaLength) / (2.0 * geometry.femurLength * geometry.tibiaLength);
  const double tibia = std::acos(std::clamp(tibiaCosine, -1.0, 1.0));
  const double femur = std::atan2(downward, radial) - gateOffsetAtTibia(geometry, tibia);
  return femur >= geometry.femurMinimum - 1e-9 && femur <= geometry.femurMaximum + 1e-9;
}

// Nearest feasible point sampled by an independent forward-kinematics grid —
// the ground truth for the projection's nearest-point claim, computed without
// the controller's projection code.
double gateCloudMinimumDistance(const GateLegGeometry& geometry, double radialTarget, double downwardTarget) {
  constexpr int gridSize = 80;
  double best = std::numeric_limits<double>::infinity();
  for (int femurIndex = 0; femurIndex <= gridSize; ++femurIndex) {
    const double femur = geometry.femurMinimum + (geometry.femurMaximum - geometry.femurMinimum) * femurIndex / gridSize;
    for (int tibiaIndex = 0; tibiaIndex <= gridSize; ++tibiaIndex) {
      const double tibia = geometry.tibiaMinimum + (geometry.tibiaMaximum - geometry.tibiaMinimum) * tibiaIndex / gridSize;
      const std::array<double, 2> point = gateForwardKinematicsPlane(geometry, femur, tibia);
      const double distance = std::hypot(point[0] - radialTarget, point[1] - downwardTarget);
      best = std::min(best, distance);
    }
  }
  return best;
}

// The old output-clamping behavior, reproduced independently: clamp reach,
// then clamp the direction into the feasible sector at that reach. Used as
// the sabotage baseline the projection must beat on angular violations.
std::array<double, 3> gateRawOutputClamp(const GateLegGeometry& geometry, double azimuth, double radial, double downward) {
  const double coxa = std::clamp(azimuth, geometry.coxaMinimum, geometry.coxaMaximum);
  const double distance = std::clamp(std::hypot(radial, downward), geometry.minimumReach, geometry.maximumReach);
  const double tibiaCosine =
      (distance * distance - geometry.femurLength * geometry.femurLength - geometry.tibiaLength * geometry.tibiaLength) / (2.0 * geometry.femurLength * geometry.tibiaLength);
  const double tibia = std::acos(std::clamp(tibiaCosine, -1.0, 1.0));
  const double sectorStart = gateOffsetAtTibia(geometry, tibia) + geometry.femurMinimum;
  const double sectorSweep = geometry.femurMaximum - geometry.femurMinimum;
  double relative = std::fmod(std::atan2(downward, radial) - sectorStart, 2.0 * std::numbers::pi);
  if (relative < 0.0)
    relative += 2.0 * std::numbers::pi;
  const double direction = sectorStart + std::min(relative, sectorSweep);
  const double femur = direction - gateOffsetAtTibia(geometry, tibia);
  return {coxa, femur, tibia};
}

// Given the hexapod standing, then for every leg the public foot-target
// command solves reachable targets exactly, projects unreachable targets into
// the feasible workspace before solving (never merely clamping output angles),
// keeps commanded and achieved joints inside model limits, survives zero
// distance / full extension / joint boundaries without NaNs, and beats raw
// output clamping on angular violations. Independent MJCF forward kinematics
// is the ground truth; a sampled feasible point cloud verifies nearest-point
// projection; the raw-clamp baseline is the internal sabotage control.
bool scenarioIkWorkspace(const std::string& /*modelPath*/, uint64_t /*seed*/) {
  World world("models/hexapod.xml");
  Control control(world);
  control.holdStandPose();
  constexpr int standUpSteps = 2000;
  for (int step = 0; step < standUpSteps; ++step)
    world.step();

  const mjModel& model = world.model();
  const mjData& data = world.data();
  bool passed = true;
  int casesChecked = 0;
  int angularImprovements = 0;
  double worstReachableError = 0.0;
  bool rawClampWouldFailNearest = false;

  // Cross-check the gate's forward kinematics against World's observation at
  // the settled pose: FK(qpos) must equal the observed foot tip.
  for (int leg = 0; leg < kLegCount; ++leg) {
    const GateLegGeometry geometry = deriveGateLegGeometry(world, leg);
    char name[32];
    std::snprintf(name, sizeof(name), "leg%d", leg);
    const int mountBody = mj_name2id(&model, mjOBJ_BODY, name);
    std::array<double, 3> qpos{};
    const std::array<const char*, 3> jointSuffix{"coxa", "femur", "tibia"};
    for (int jointIndex = 0; jointIndex < kLegJointCount; ++jointIndex) {
      std::snprintf(name, sizeof(name), "leg%d_%s", leg, jointSuffix[jointIndex]);
      const int joint = mj_name2id(&model, mjOBJ_JOINT, name);
      qpos[jointIndex] = data.qpos[model.jnt_qposadr[joint]];
    }
    const std::array<double, 2> plane = gateForwardKinematicsPlane(geometry, qpos[1], qpos[2]);
    const double localRadial = geometry.coxaOffset + plane[0];
    const mjtNum localTip[kSpatialDimensions] = {localRadial * std::cos(qpos[0]), localRadial * std::sin(qpos[0]), -plane[1]};
    mjtNum worldTip[kSpatialDimensions];
    mju_rotVecQuat(worldTip, localTip, &data.xquat[4 * mountBody]);
    for (int axis = 0; axis < kSpatialDimensions; ++axis)
      worldTip[axis] += data.xpos[kSpatialDimensions * mountBody + axis];
    const FootObservation foot = world.observeFoot(leg);
    for (int axis = 0; axis < kSpatialDimensions; ++axis)
      passed = passed && near(foot.tipPosition[axis], worldTip[axis]);
  }

  constexpr double cloudTolerance = 0.02;
  for (int leg = 0; leg < kLegCount; ++leg) {
    const GateLegGeometry geometry = deriveGateLegGeometry(world, leg);
    char name[32];
    std::snprintf(name, sizeof(name), "leg%d", leg);
    const int mountBody = mj_name2id(&model, mjOBJ_BODY, name);
    std::array<int, kLegJointCount> actuatorIds{};
    std::array<int, kLegJointCount> jointIds{};
    std::array<int, kLegJointCount> jointQposAddresses{};
    const std::array<const char*, 3> jointSuffix{"coxa", "femur", "tibia"};
    for (int jointIndex = 0; jointIndex < kLegJointCount; ++jointIndex) {
      std::snprintf(name, sizeof(name), "leg%d_%s", leg, jointSuffix[jointIndex]);
      actuatorIds[jointIndex] = mj_name2id(&model, mjOBJ_ACTUATOR, name);
      jointIds[jointIndex] = mj_name2id(&model, mjOBJ_JOINT, name);
      jointQposAddresses[jointIndex] = model.jnt_qposadr[jointIds[jointIndex]];
    }

    const auto worldFromLocal = [&](double azimuth, double radial, double downward) {
      const double planarRadius = radial + geometry.coxaOffset;
      const mjtNum local[kSpatialDimensions] = {planarRadius * std::cos(azimuth), planarRadius * std::sin(azimuth), -downward};
      mjtNum rotated[kSpatialDimensions];
      mju_rotVecQuat(rotated, local, &data.xquat[4 * mountBody]);
      return WorldPosition{data.xpos[kSpatialDimensions * mountBody] + rotated[0], data.xpos[kSpatialDimensions * mountBody + 1] + rotated[1],
                           data.xpos[kSpatialDimensions * mountBody + 2] + rotated[2]};
    };
    const auto readCommand = [&]() { return std::array<double, 3>{data.ctrl[actuatorIds[0]], data.ctrl[actuatorIds[1]], data.ctrl[actuatorIds[2]]}; };
    const auto commandAndCheck = [&](double azimuth, double radial, double downward, bool expectReachable, bool expectAngular) {
      const WorldPosition target = worldFromLocal(azimuth, radial, downward);
      control.commandFootTarget(leg, target);
      const std::array<double, 3> command = readCommand();
      ++casesChecked;

      bool finiteAndLimited = true;
      for (int jointIndex = 0; jointIndex < kLegJointCount; ++jointIndex) {
        const double value = command[jointIndex];
        finiteAndLimited = finiteAndLimited && std::isfinite(value);
        finiteAndLimited =
            finiteAndLimited && value >= model.actuator_ctrlrange[2 * actuatorIds[jointIndex]] - 1e-9 && value <= model.actuator_ctrlrange[2 * actuatorIds[jointIndex] + 1] + 1e-9;
      }

      const std::array<double, 2> tip = gateForwardKinematicsPlane(geometry, command[1], command[2]);
      // The solver's radial chart is hypot(localX, localY) - coxaOffset, which
      // cannot represent a tip behind the coxa axis (planar radius <= 0). Targets
      // and projections that cross that circle are singular: require finite,
      // limited, boundary joints there, but not chart-dependent feasibility or
      // idempotence. Non-singular cases carry the full claims.
      const bool singular = (radial + geometry.coxaOffset) <= 1e-9 || (geometry.coxaOffset + tip[0]) <= 1e-9;
      const bool feasible = singular || gatePointIsFeasible(geometry, tip[0], tip[1]);

      bool reachableOrBoundary = true;
      if (expectReachable) {
        const double error = std::hypot(tip[0] - radial, tip[1] - downward);
        worstReachableError = std::max(worstReachableError, error);
        reachableOrBoundary = error < 1e-6;
      } else {
        reachableOrBoundary = std::abs(command[1] - geometry.femurMinimum) < 1e-6 || std::abs(command[1] - geometry.femurMaximum) < 1e-6 ||
                              std::abs(command[2] - geometry.tibiaMinimum) < 1e-6 || std::abs(command[2] - geometry.tibiaMaximum) < 1e-6;
      }

      const double achievedAzimuth = command[0];
      const WorldPosition achievedTarget = worldFromLocal(achievedAzimuth, tip[0], tip[1]);
      control.commandFootTarget(leg, achievedTarget);
      const std::array<double, 3> recomputed = readCommand();
      const std::array<double, 2> recomputedTip = gateForwardKinematicsPlane(geometry, recomputed[1], recomputed[2]);
      const bool idempotent = singular || std::hypot(recomputedTip[0] - tip[0], recomputedTip[1] - tip[1]) < 1e-4;
      control.commandFootTarget(leg, target);

      bool nearestOk = true;
      if (expectAngular && !singular) {
        const double projectedDistance = std::hypot(tip[0] - radial, tip[1] - downward);
        const double cloudMinimum = gateCloudMinimumDistance(geometry, radial, downward);
        nearestOk = projectedDistance <= cloudMinimum + cloudTolerance;
        const std::array<double, 3> rawClamp = gateRawOutputClamp(geometry, azimuth, radial, downward);
        const std::array<double, 2> rawTip = gateForwardKinematicsPlane(geometry, rawClamp[1], rawClamp[2]);
        const double rawDistance = std::hypot(rawTip[0] - radial, rawTip[1] - downward);
        if (rawDistance > cloudMinimum + cloudTolerance)
          rawClampWouldFailNearest = true;
        if (projectedDistance + 1e-6 < rawDistance)
          ++angularImprovements;
      }

      passed = passed && finiteAndLimited && feasible && reachableOrBoundary && idempotent && nearestOk;
    };

    // Reachable interior target from mid-range angles.
    const std::array<double, 2> reachablePlane = gateForwardKinematicsPlane(geometry, -0.8, 1.8);
    commandAndCheck(0.2, reachablePlane[0], reachablePlane[1], true, false);
    // Beyond maximum reach along a feasible direction.
    commandAndCheck(0.0, geometry.maximumReach + 0.2, 0.1, false, false);
    // Inside minimum reach.
    commandAndCheck(0.0, 0.02, 0.02, false, false);
    // Reachable distance, unfeasible direction (angular violation).
    commandAndCheck(0.0, 0.2, -0.2, false, true);
    // Azimuth beyond the coxa sector.
    commandAndCheck(1.2, 0.1, 0.15, false, false);
    // Zero distance (mount origin).
    commandAndCheck(0.0, -geometry.coxaOffset, 0.0, false, false);
    // Full extension beyond the outer arc.
    commandAndCheck(0.0, 1.3 * geometry.maximumReach * std::cos(0.3), 1.3 * geometry.maximumReach * std::sin(0.3), false, false);

    // Achieved joints through the real loop: a reachable target tracks, and
    // an unreachable command still leaves achieved joints inside limits.
    const WorldPosition reachableTarget = worldFromLocal(0.2, reachablePlane[0], reachablePlane[1]);
    control.commandFootTarget(leg, reachableTarget);
    for (int step = 0; step < 500; ++step)
      world.step();
    for (int jointIndex = 0; jointIndex < kLegJointCount; ++jointIndex) {
      const double achieved = data.qpos[jointQposAddresses[jointIndex]];
      passed = passed && std::isfinite(achieved);
      passed = passed && achieved >= model.jnt_range[2 * jointIds[jointIndex]] - 1e-6 && achieved <= model.jnt_range[2 * jointIds[jointIndex] + 1] + 1e-6;
    }
    const std::array<double, 3> command = readCommand();
    const std::array<double, 2> commandedTip = gateForwardKinematicsPlane(geometry, command[1], command[2]);
    const std::array<double, 2> achievedTip = gateForwardKinematicsPlane(geometry, data.qpos[jointQposAddresses[1]], data.qpos[jointQposAddresses[2]]);
    const double trackingError = std::hypot(commandedTip[0] - achievedTip[0], commandedTip[1] - achievedTip[1]);
    passed = passed && trackingError < 0.02;

    control.holdStandPose();
    for (int step = 0; step < 1000; ++step)
      world.step();
  }

  passed = passed && angularImprovements > 0 && rawClampWouldFailNearest;
  std::printf("ik-workspace: given reachable and unreachable foot targets for all six legs, then %d cases checked, worst reachable error %.2e m, "
              "angular improvements over raw clamping %d, raw-clamp sabotage would fail nearest %s: %s\n",
              casesChecked, worstReachableError, angularImprovements, rawClampWouldFailNearest ? "yes" : "no", passed ? "PASS" : "FAIL");
  return passed;
}

// Self-registration: this initializer runs at startup, before main.
const bool registered = [] {
  verification::registerScenario("ik-workspace", &scenarioIkWorkspace);
  return true;
}();

} // namespace
