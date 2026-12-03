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

private:
  mjModel* model_ = nullptr;
  std::vector<std::string> dependencies_;
};
