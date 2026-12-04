#include "world/terrain.hpp"
#include <mujoco/mujoco.h>
#include <stdexcept>

Terrain::Terrain(const std::string& modelPath) : modelPath_(modelPath) {
  char error[1024] = "";
  model_ = mj_loadXML(modelPath.c_str(), nullptr, error, sizeof(error));
  if (!model_)
    throw std::runtime_error("mj_loadXML failed for '" + modelPath + "': " + error);

  mjStringVec dependencies;
  mju_getXMLDependencies(modelPath.c_str(), &dependencies);
  dependencies_ = std::move(dependencies);
}

Terrain::~Terrain() { mj_deleteModel(model_); }

void Terrain::swap(Terrain& otherTerrain) noexcept {
  std::swap(modelPath_, otherTerrain.modelPath_);
  std::swap(model_, otherTerrain.model_);
  std::swap(dependencies_, otherTerrain.dependencies_);
}
