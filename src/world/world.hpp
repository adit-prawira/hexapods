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

  // Control writes intent by targeting actuator name
  // this will throw exception if actuator name does not exist
  void setActuatorTarget(const std::string& actuatorName, double target);

  // Facts observation about what is physically true currently.
  // The HUD will display them
  double maxJointTrackingError() const; // worst |qpos - ctrl|, radians (value for safety metric and evaluation)
  double trunkPitch() const;            // leg-0-side elevation, radians
  double trunkHeight() const;           // trunk center above the floor, meters
  double traveledDistance() const;      // trunk displacement along the +x-axis since spawn/reset (meters)

  FootObservation observeFoot(int legId) const;
  std::optional<TerrainObservation> observeTerrain(double x, double y) const;

private:
  // Throws when model has no trunk. Trunk observation can only be asked
  // of a world that has one
  void checkTrunkRequirement() const;
  void rebindFootIds();

  Terrain terrain_;
  mjModel* model_ = nullptr;
  mjData* data_ = nullptr;

  uint64_t stepIndex_ = 0;
  int trunkBodyId_ = -1;
  double startTrunkXPosition_ = 0.0;

  std::array<int, kLegCount> footGeometryIds_{};
  std::array<int, kLegCount> footSiteIds_{};
};
