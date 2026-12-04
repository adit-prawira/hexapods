#pragma once
#include <mujoco/mujoco.h>
#include <string>
#include <vector>

class Terrain {
public:
  explicit Terrain(const std::string& modelPath);
  ~Terrain();

  Terrain(const Terrain&) = delete;
  Terrain& operator=(const Terrain&) = delete;

  mjModel* model() const { return model_; }

  const std::vector<std::string>& dependencies() const { return dependencies_; }
  const std::string& modelPath() const { return modelPath_; }

private:
  // giving special access to world so that it can modify terrain instance directly
  friend class World;

  void swap(Terrain& otherTerrain) noexcept;

  std::string modelPath_;
  mjModel* model_ = nullptr;
  std::vector<std::string> dependencies_;
};
