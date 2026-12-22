#pragma once
#include "control/gait_engine.hpp"

// A dance performance: the tunables and drive command saved at start and
// restored on stop, and a keyframe choreography that drives both while
// playing. Leveling strength is never choreographed — it stays whatever the
// user set.
class Dance {
public:
  struct Choreography {
    GaitParameters tunables;
    DriveCommand command;
  };

  Dance(const GaitParameters& savedTunables, const DriveCommand& savedCommand);

  const GaitParameters& savedTunables() const { return savedTunables_; }
  const DriveCommand& savedCommand() const { return savedCommand_; }

  // The choreographed surface for the current phase, preserving the caller's
  // leveling strength.
  Choreography keyframe(const GaitParameters& currentTunables) const;

  // Advance the performance clock; returns true when the choreography has
  // finished and the minimum duration has elapsed.
  bool advance(double phaseAdvance);

private:
  GaitParameters savedTunables_;
  DriveCommand savedCommand_;
  double phase_ = 0.0;
  int stepsElapsed_ = 0;
};