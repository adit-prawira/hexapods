#pragma once
#include "control/leg_model.hpp"
#include "world/morphology.hpp"
#include "world/world.hpp"
#include <array>
#include <optional>

struct HorizontalPosition {
  double x = 0.0;
  double y = 0.0;
};

struct WorldPosition {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
};

inline constexpr double kNominalStandHeight = 0.16; // trunk height of the stand pose

// Terrain-aware stance: keeps supported feet planted where they landed and
// aims unsupported feet at the terrain below. Owns the per-leg foot anchors
// and the trunk-pitch leveling correction. Joint solving and actuator writes
// stay with Control; this module decides where a stance foot should go.
class StanceController {
public:
  StanceController(World& world, const LegModel& legModel);

  void clearAnchors();
  void releaseAnchor(int legId);

  // Per-leg stance height scale from trunk-pitch leveling.
  double leveledHeightScale(int legId, double stanceHeight, double levelingStrength) const;

  // World-frame foot-tip target for a stance leg, or nullopt when no terrain
  // support is found and the caller should fall back to the flat stand pose.
  // Anchors or releases the leg's foot as part of the decision.
  std::optional<WorldPosition> stanceFootTarget(int legId, double coxa, double stanceHeight, double levelingStrength);

private:
  struct StanceAnchor {
    bool active = false;
    double x = 0.0;
    double y = 0.0;
    double terrainHeight = 0.0;
  };

  double leveledHeightCorrection(int legId, double levelingStrength) const;
  HorizontalPosition nominalFootPosition(int legId, double coxa) const;
  std::optional<WorldPosition> inclinedStanceWorldTarget(int legId, double x, double y, double stanceHeight, double levelingStrength) const;

  World& world_;
  const LegModel& legModel_;
  std::array<StanceAnchor, kLegCount> anchors_{};
};