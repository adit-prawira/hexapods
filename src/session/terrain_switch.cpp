#include "session/terrain_switch.hpp"
#include <cstdint>
#include <sstream>

TerrainSwitch::TerrainSwitch(World& world, Control& control, Clock& clock, Journal& journal) : world_(world), control_(control), clock_(clock), journal_(journal) {}

void TerrainSwitch::select(const std::string& modelPath) {
  const bool isSameModel = world_.terrain().modelPath() == modelPath;
  if (isSameModel)
    return;

  const uint64_t fingerprint = Journal::modelFingerprint(modelPath);

  World replacementWorld(modelPath);
  Control replacementControl(replacementWorld);

  world_.loadTerrain(modelPath);
  control_.resetForNewModel();
  clock_.startEpoch();

  std::ostringstream payload;
  payload << modelPath << ' ' << std::hex << fingerprint;
  journal_.append({0, InputEvent::Type::TerrainSelection, payload.str()});
}
