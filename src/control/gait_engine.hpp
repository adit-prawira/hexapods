#pragma once
#include "control/leg_model.hpp"
#include "world/morphology.hpp"
#include <array>

struct GaitParameters {
  enum class Gait { Tripod, Ripple, Wave };

  double frequency = 1.5;        // gait cycles per second
  double stride = 0.10;          // foot sweep per cycle, meters
  double stanceHeight = 0.16;    // trunk height while walking, meters
  double speed = 1.0;            // frequency multiplier; 1.0 = nominal
  double turnRate = 0.0;         // rad/s
  double forward = 0.0;          // manual drive, +1 forward, -1 backward (this will be ignored when automatic is on)
  double lateral = 0.0;          // manual drive, +1 left, -1 right (this will be ignored when automatic is on)
  Gait gait = Gait::Tripod;      // Ripple/Wave back to Tripod
  double levelingStrength = 1.0; // normalized pitch correction; 0.0 will disable levelling
};

// The gait phase clock and per-leg trajectory math. Owns the phase and the
// active gait; tripod/ripple/wave are offset and duty tables over one engine.
// Leveling and stance anchoring stay outside: per-leg height scales come in,
// joint-space trajectories come out.
class GaitEngine {
public:
  struct LegTrajectory {
    double phase = 0.0;
    bool inStance = false;
    double coxa = 0.0;
    double femur = 0.0;
    double tibia = 0.0;
  };

  struct StepResult {
    std::array<LegTrajectory, kLegCount> legs{};
    bool completedCycle = false;
    bool adoptedNewGait = false;
  };

  GaitEngine(double standFemur, double standTibia);

  // Reset the phase clock and adopt a gait.
  void start(GaitParameters::Gait gait);

  // Per-step phase advance: timestep x frequency x speed. Dance rides the
  // same clock rate, so the formula lives here once.
  static double phaseAdvancePerStep(double timestep, const GaitParameters& parameters);

  // Compute every leg's trajectory at the current phase, then advance the
  // clock one step. A commanded gait is adopted only at a full-cycle boundary.
  StepResult advance(double timestep, const GaitParameters& parameters, bool manualDrive, const LegModel& legModel, const std::array<double, kLegCount>& heightScales);

private:
  double calculateCommandedStride(const GaitParameters& parameters, bool manualDrive, const LegBinding& binding) const;
  double calculateCoxaTargetAngle(const LegBinding& binding, const GaitParameters& parameters, bool manualDrive, double legPhase, double dutyFactor) const;

  double standFemur_;
  double standTibia_;
  double gaitPhase_ = 0.0;
  GaitParameters::Gait activeGait_ = GaitParameters::Gait::Tripod;
};