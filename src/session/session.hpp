#pragma once
#include "control/control.hpp"
#include "events/journal.hpp"
#include "session/clock.hpp"
#include "world/world.hpp"
#include <cstdint>
#include <mujoco/mujoco.h>

// One run of the binary, launch to exit. Owns the ordered-step policy —
// control intent, applied forces, world advance — and the reset epoch
// boundary. The viewer feeds wall time through advance(); the recipe lives
// here once so stepping order is not re-derived in the front-end.
class Session {
public:
  Session(World& world, Control& control, Clock& clock, Journal& journal);

  // One ordered physics step: control intent, applied forces, world advance.
  void step(const mjvPerturb& perturbation);

  // Convert wall time into ordered steps through the clock; returns steps run.
  uint64_t advance(double frameSeconds, const mjvPerturb& perturbation);

  // Reset epoch: fresh world state, default parameters, walking, a new clock
  // epoch, and a journaled reset. The viewer's R key.
  void resetEpoch();

private:
  World& world_;
  Control& control_;
  Clock& clock_;
  Journal& journal_;
};