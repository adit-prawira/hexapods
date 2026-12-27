#pragma once
#include "world/morphology.hpp"
#include "world/terrain.hpp"
#include <array>
#include <cstdint>
#include <mujoco/mujoco.h>
#include <optional>
#include <string>
#include <vector>

struct TerrainContactObservation {
  int geometryId = -1;
  std::array<double, kSpatialDimensions> position{};
  std::array<double, kSpatialDimensions> normal{};
  double signedDistance = 0.0;
};

struct FootObservation {
  std::array<double, kSpatialDimensions> tipPosition{};
  std::vector<TerrainContactObservation> terrainContacts;
};

struct TerrainObservation {
  int geometryId = -1;
  std::array<double, kSpatialDimensions> position{};
  std::array<double, kSpatialDimensions> normal{};
};

// Where a leg's mount is and how it is oriented, in world coordinates.
// forward/left/up are the mount's local axes expressed in world frame —
// an orthonormal basis, so callers convert between frames with dot products
// and linear combinations instead of quaternion math.
struct LegMountObservation {
  std::array<double, kSpatialDimensions> position{};
  std::array<double, kSpatialDimensions> forward{};
  std::array<double, kSpatialDimensions> left{};
  std::array<double, kSpatialDimensions> up{};
};

class World {
public:
  explicit World(const std::string& modelPath);
  ~World();

  World(const World&) = delete;
  World& operator=(const World&) = delete;

  void applyPertubationForce(const mjvPerturb& perturb);
  void step();
  void reset();
  void loadTerrain(const std::string& modelPath);

  // Adopt another world's model, state, and bindings, leaving the other world
  // holding this one's previous resources (freed when it goes out of scope).
  void swap(World& other) noexcept;

  const mjModel& model() const { return *model_; }
  const Terrain& terrain() const { return terrain_; }
  const mjData& data() const { return *data_; }

  mjData& renderData() { return *data_; }

  double timestep() const { return model_->opt.timestep; }
  uint64_t stepIndex() const { return stepIndex_; }

  // Apply all forces (mjDSBL_ACTUATION)
  void enableActuation();

  // Removes all forces, so the robot answers only to gravity and contact
  void disabledActuation();

  bool isActuationEnabled() const;

  // Control writes intent by actuator id, resolved once at bind time
  // Throws when the id is outside the model's actuator range
  void setActuatorTarget(int actuatorId, double target);

  // Current target written to an actuator, by id.
  double actuatorTarget(int actuatorId) const { return data_->ctrl[actuatorId]; }

  // Facts observation about what is physically true currently.
  // The HUD will display them
  double maxJointTrackingError() const; // worst |qpos - ctrl|, radians (value for safety metric and evaluation)
  double trunkPitch() const;            // leg-0-side elevation, radians
  double trunkHeight() const;           // trunk center above the floor, meters
  double traveledDistance() const;      // trunk displacement along the +x-axis since spawn/reset (meters)

  FootObservation observeFoot(int legId) const;
  std::optional<TerrainObservation> observeTerrain(double x, double y) const;
  LegMountObservation observeLegMount(int legId) const;

private:
  // Throws when model has no trunk. Trunk observation can only be asked
  // of a world that has one
  void checkTrunkRequirement() const;
  void rebindLegIds();

  Terrain terrain_;
  mjModel* model_ = nullptr;
  mjData* data_ = nullptr;

  uint64_t stepIndex_ = 0;
  int trunkBodyId_ = -1;
  double startTrunkXPosition_ = 0.0;

  std::array<int, kLegCount> legMountBodyIds_{};
  std::array<int, kLegCount> footGeometryIds_{};
  std::array<int, kLegCount> footSiteIds_{};
};
