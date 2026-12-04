#pragma once

#include "control/control.hpp"
#include "events/journal.hpp"
#include "session/clock.hpp"
#include "world/world.hpp"

class TerrainSwitch {
public:
  TerrainSwitch(World& world, Control& control, Clock& clock, Journal& journal);

  void select(const std::string& modelPath);

private:
  World& world_;
  Control& control_;
  Clock& clock_;
  Journal& journal_;
};
