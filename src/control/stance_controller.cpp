#include "control/stance_controller.hpp"
#include <algorithm>
#include <cmath>

namespace {
constexpr double kMaximumLevelingStrength = 2.0;
constexpr double kLevelingHeightGain = 0.4;
constexpr double kMaximumLevelingHeightCorrection = 0.06;
} // namespace

StanceController::StanceController(World& world, const LegModel& legModel) : world_(world), legModel_(legModel) {}

void StanceController::clearAnchors() {
  for (StanceAnchor& anchor : anchors_)
    anchor.active = false;
}

void StanceController::releaseAnchor(int legId) { anchors_[legId].active = false; }

double StanceController::leveledHeightCorrection(int legId, double levelingStrength) const {
  const double strength = std::clamp(levelingStrength, 0.0, kMaximumLevelingStrength);

  const double requestedCorrection = kLevelingHeightGain * strength * world_.trunkPitch() * legModel_.leg(legId).foreAftPosition;
  return std::clamp(requestedCorrection, -kMaximumLevelingHeightCorrection, kMaximumLevelingHeightCorrection);
}

double StanceController::leveledHeightScale(int legId, double stanceHeight, double levelingStrength) const {
  return (stanceHeight + leveledHeightCorrection(legId, levelingStrength)) / kNominalStandHeight;
}

HorizontalPosition StanceController::nominalFootPosition(int legId, double coxa) const {
  const LegMountObservation mount = world_.observeLegMount(legId);
  const double footReach = legModel_.leg(legId).footReach;
  const double localForward = footReach * std::cos(coxa);
  const double localLeft = footReach * std::sin(coxa);

  return HorizontalPosition{mount.position[0] + localForward * mount.forward[0] + localLeft * mount.left[0],
                            mount.position[1] + localForward * mount.forward[1] + localLeft * mount.left[1]};
}

std::optional<WorldPosition> StanceController::inclinedStanceWorldTarget(int legId, double x, double y, double stanceHeight, double levelingStrength) const {
  const std::optional<TerrainObservation> terrain = world_.observeTerrain(x, y);
  if (!terrain || terrain->normal[2] > 0.999)
    return std::nullopt;
  const LegMountObservation mount = world_.observeLegMount(legId);
  const std::optional<TerrainObservation> mountTerrain = world_.observeTerrain(mount.position[0], mount.position[1]);
  if (!mountTerrain)
    return std::nullopt;
  const double terrainRelativeHeight = terrain->position[2] - mountTerrain->position[2];
  const double levelingCorrection = leveledHeightCorrection(legId, levelingStrength);
  return WorldPosition{x, y, mount.position[2] - stanceHeight + terrainRelativeHeight + levelingCorrection};
}

std::optional<WorldPosition> StanceController::stanceFootTarget(int legId, double coxa, double stanceHeight, double levelingStrength) {
  if (levelingStrength == 0.0) {
    releaseAnchor(legId);
    return std::nullopt;
  }

  StanceAnchor& anchor = anchors_[legId];
  const FootObservation foot = world_.observeFoot(legId);
  const bool footOnTerrain = !foot.terrainContacts.empty();

  if (!anchor.active) {
    const HorizontalPosition aim = footOnTerrain ? HorizontalPosition{foot.tipPosition[0], foot.tipPosition[1]} : nominalFootPosition(legId, coxa);
    const std::optional<WorldPosition> worldTarget = inclinedStanceWorldTarget(legId, aim.x, aim.y, stanceHeight, levelingStrength);
    if (!worldTarget) {
      releaseAnchor(legId);
      return std::nullopt;
    }
    if (footOnTerrain)
      anchor = {true, foot.tipPosition[0], foot.tipPosition[1], worldTarget->z};
    return worldTarget;
  }

  const std::optional<TerrainObservation> anchorTerrain = world_.observeTerrain(anchor.x, anchor.y);
  if (!anchorTerrain) {
    releaseAnchor(legId);
    return std::nullopt;
  }
  return WorldPosition{anchor.x, anchor.y, anchorTerrain->position[2] + leveledHeightCorrection(legId, levelingStrength)};
}