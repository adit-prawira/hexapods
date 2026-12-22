#pragma once
#include "control/gait_engine.hpp"

// A dance performance: the parameter surface saved at start and restored on
// stop, and a keyframe choreography that drives the parameters while playing.
// Leveling strength is never choreographed — it stays whatever the user set.
class Dance {
public:
  explicit Dance(const GaitParameters& savedParameters);

  const GaitParameters& savedParameters() const { return savedParameters_; }

  // The choreographed parameter surface for the current phase, preserving
  // the caller's leveling strength.
  GaitParameters keyframeParameters(const GaitParameters& current) const;

  // Advance the performance clock; returns true when the choreography has
  // finished and the minimum duration has elapsed.
  bool advance(double phaseAdvance);

private:
  GaitParameters savedParameters_;
  double phase_ = 0.0;
  int stepsElapsed_ = 0;
};