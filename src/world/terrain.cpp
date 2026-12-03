#include "world/terrain.hpp"
#include <mujoco/mujoco.h>
#include <stdexcept>

Terrain::Terrain(const std::string& modelPath) {
  char error[1024] = "";
  model_ = mj_loadXML(modelPath.c_str(), nullptr, error, sizeof(error));
  if (!model_)
    throw std::runtime_error("mj_loadXML failed for '" + modelPath + "': " + error);

  mjStringVec dependencies;
  mju_getXMLDependencies(modelPath.c_str(), &dependencies);
  dependencies_ = std::move(dependencies);
}

Terrain::~Terrain() { mj_deleteModel(model_); }
