#include "control/leg_ik.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>

namespace {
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

LegPlanePoint leg_ik::projectIntoLegWorkspace(const LegBinding& binding, LegPlanePoint target) {
  const LegKinematics& kinematics = binding.kinematics;
  const LegWorkspace workspace = makeLegWorkspace(kinematics.femurLength, kinematics.tibiaLength, binding.minimumTargetAngles[1], binding.maximumTargetAngles[1],
                                                  binding.minimumTargetAngles[2], binding.maximumTargetAngles[2]);
  const double distance = std::hypot(target.radial, target.downward);
  if (distance < workspace.minimumReach)
    return restoreReachAlongBearing(workspace, workspace.minimumReach, workspace.maximumTibia, target);
  if (distance > workspace.maximumReach)
    return restoreReachAlongBearing(workspace, workspace.maximumReach, workspace.minimumTibia, target);
  if (workspaceContains(workspace, target))
    return target;
  return nearestBoundaryPoint(workspace, target);
}

LegJointTargets leg_ik::solveInverseKinematics(const LegBinding& binding, double localX, double localY, double localZ) {
  const double coxa = std::clamp(std::atan2(localY, localX), binding.minimumTargetAngles[0], binding.maximumTargetAngles[0]);

  const LegKinematics& kinematics = binding.kinematics;
  const LegPlanePoint target{std::hypot(localX, localY) - kinematics.coxaOffset, -localZ};
  const LegPlanePoint projected = projectIntoLegWorkspace(binding, target);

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