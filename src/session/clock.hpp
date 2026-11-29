#pragma once
#include <cstdint>

class Clock {
public:
  explicit Clock(double timestep) : timestep_(timestep) {}
  void togglePause() { isPaused_ = !isPaused_; }

  bool isPaused() const { return isPaused_; }

  // Feed real elapsed seconds, returning how many steps are due.
  // Stalls are clamped so a frozen frame can never fast-forward physics.
  uint64_t advance(double seconds);

  void startEpoch() { unsimulatedTime_ = 0.0; }
  double timestep() const { return timestep_; }

private:
  double timestep_;
  bool isPaused_ = false;

  double unsimulatedTime_ = 0.0;
};
