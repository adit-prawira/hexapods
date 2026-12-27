#include "session/session.hpp"

Session::Session(World& world, Control& control, Clock& clock, Journal& journal) : world_(world), control_(control), clock_(clock), journal_(journal) {}

void Session::step(const mjvPerturb& perturbation) {
  control_.update();
  world_.applyPerturbationForce(perturbation);
  world_.step();
}

uint64_t Session::advance(double frameSeconds, const mjvPerturb& perturbation) {
  const uint64_t stepsDue = clock_.advance(frameSeconds);
  for (uint64_t index = 0; index < stepsDue; ++index)
    step(perturbation);
  return stepsDue;
}

void Session::resetEpoch() {
  world_.reset();
  control_.resetGaitParameters();
  control_.startWalking();
  clock_.startEpoch();
  journal_.append({0, InputEvent::Type::Reset, "reset"});
}