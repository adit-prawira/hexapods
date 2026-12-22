// Behavioral gates for the hexapods scenario harness. Each gate is a claim:
// "given [scenario], then [expectation]". Gates self-register with the
// Verification harness at startup; `make test` runs them.
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iterator>
#include <limits>
#include <map>
#include <numbers>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "control/control.hpp"
#include "events/input_event.hpp"
#include "events/journal.hpp"
#include "session/terrain_switch.hpp"
#include "verification/scenario.hpp"
#include "world/terrain.hpp"
#include "world/world.hpp"

namespace {

// The teleop interpreter shared by the gates: it turns journaled Key and
// DriveMode events into the same commands the viewer produces. Key payloads
// are "<key> press"/"<key> release" and DriveMode payloads are "manual"/
// "automatic" — the exact tokens the viewer journals. Q turns left (negative
// turnRate), E turns right; a mode switch clears the held set because the
// viewer re-edges held keys as fresh presses on every switch.
struct TeleopHeldKeys {
  bool forward = false;
  bool backward = false;
  bool left = false;
  bool right = false;
  bool turnLeft = false;
  bool turnRight = false;
};

constexpr double kTeleopTurnRate = 1.5; // rad/s while Q or E is held, the viewer's command

void recomputeTeleopCommands(Control& control, const TeleopHeldKeys& heldKeys) {
  DriveCommand& command = control.driveCommand();
  command.forward = (heldKeys.forward ? 1.0 : 0.0) - (heldKeys.backward ? 1.0 : 0.0);
  command.lateral = (heldKeys.left ? 1.0 : 0.0) - (heldKeys.right ? 1.0 : 0.0);
  command.turnRate = (heldKeys.turnRight ? kTeleopTurnRate : 0.0) - (heldKeys.turnLeft ? kTeleopTurnRate : 0.0);
}

void applyTeleopEvent(Control& control, TeleopHeldKeys& heldKeys, const InputEvent& event) {
  if (event.type == InputEvent::Type::DriveMode) {
    if (event.payload == "manual")
      control.useManualDriveMode();
    else if (event.payload == "automatic")
      control.useAutomaticDriveMode();
    heldKeys = TeleopHeldKeys{};
    return;
  }
  if (event.type != InputEvent::Type::Key)
    return;

  std::istringstream payload(event.payload);
  std::string key;
  std::string action;
  payload >> key >> action;
  if (action != "press" && action != "release")
    return;

  const bool isPress = action == "press";
  if (key == "w")
    heldKeys.forward = isPress;
  else if (key == "s")
    heldKeys.backward = isPress;
  else if (key == "a")
    heldKeys.left = isPress;
  else if (key == "d")
    heldKeys.right = isPress;
  else if (key == "q")
    heldKeys.turnLeft = isPress;
  else if (key == "e")
    heldKeys.turnRight = isPress;

  if (control.isManual())
    recomputeTeleopCommands(control, heldKeys);
}

void applyDanceEvent(Control& control, const InputEvent& event) {
  if (event.type != InputEvent::Type::Dance)
    return;
  if (event.payload == "start")
    control.startDance();
  else if (event.payload == "stop")
    control.stopDance();
}

void applySliderEvent(Control& control, const InputEvent& event) {
  if (event.type != InputEvent::Type::Slider)
    return;

  control.stopDance();
  GaitParameters& parameters = control.gaitParameters();
  const auto separator = event.payload.find(' ');
  const std::string key = event.payload.substr(0, separator);
  const double value = std::stod(event.payload.substr(separator + 1));
  if (key == "frequency")
    parameters.frequency = value;
  else if (key == "stride")
    parameters.stride = value;
  else if (key == "stanceHeight")
    parameters.stanceHeight = value;
  else if (key == "turnRate")
    control.driveCommand().turnRate = value;
  else if (key == "speed")
    parameters.speed = value;
  else if (key == "levelingStrength")
    parameters.levelingStrength = value;
}

std::string perturbationPayload(const char* action, int bodyId, const mjtNum localPosition[kSpatialDimensions], mjtNum localMass,
                                const mjtNum referencePosition[kSpatialDimensions]) {
  std::ostringstream payload;
  payload << std::setprecision(std::numeric_limits<mjtNum>::max_digits10) << action << ' ' << bodyId;
  for (int axis = 0; axis < kSpatialDimensions; ++axis)
    payload << ' ' << localPosition[axis];
  payload << ' ' << localMass;
  for (int axis = 0; axis < kSpatialDimensions; ++axis)
    payload << ' ' << referencePosition[axis];
  return payload.str();
}

void applyPerturbationEvent(mjvPerturb& perturbation, const InputEvent& event) {
  if (event.type != InputEvent::Type::Perturb)
    return;

  std::istringstream payload(event.payload);
  std::string action;
  payload >> action >> perturbation.select;
  for (int axis = 0; axis < kSpatialDimensions; ++axis)
    payload >> perturbation.localpos[axis];
  payload >> perturbation.localmass;
  for (int axis = 0; axis < kSpatialDimensions; ++axis)
    payload >> perturbation.refselpos[axis];
  perturbation.active = action == "stop" ? 0 : mjPERT_TRANSLATE;
}

// Given the dev scene and 500 steps of gravity, then drop_box falls from its
// 1.2 m start to below 0.3 m. The threshold comes from physics first
// principles, not from the code: free fall covers the 1.08 m gap in ~0.47 s,
// resting height is 0.12 m — 0.3 m sits far from both.
bool scenarioSmoke(const std::string& modelPath, uint64_t /*seed*/) {
  World world(modelPath);
  const mjModel& model = world.model();
  const int dropBoxBody = mj_name2id(&model, mjOBJ_BODY, "drop_box");
  if (dropBoxBody < 0) {
    std::printf("smoke: FAIL - body 'drop_box' not found in model\n");
    return false;
  }

  const double startZ = world.data().xpos[kSpatialDimensions * dropBoxBody + 2];
  constexpr int stepCount = 500; // 1.0 s of simulated time at dt = 0.002
  for (int step = 0; step < stepCount; ++step) {
    world.step();
  }
  const double endZ = world.data().xpos[kSpatialDimensions * dropBoxBody + 2];

  const bool passed = endZ < startZ && endZ < 0.3;
  std::printf("smoke: given the dev scene and %d steps of gravity, "
              "then drop_box falls %.3f -> %.3f: %s\n",
              stepCount, startZ, endZ, passed ? "PASS" : "FAIL");
  return passed;
}

// Given the same journaled grab, upward move, and release applied to two
// independent copies of the reference box, then the box rises at least 0.20 m
// toward its +0.50 m target, both state streams remain bit-identical, release
// clears every applied spatial force, and the trajectory differs from a
// no-perturbation baseline. A free box cannot rise without external force, so
// ignoring the events or dropping force application fails the physical claim.
bool scenarioPerturb(const std::string& modelPath, uint64_t /*seed*/) {
  World firstWorld(modelPath);
  World secondWorld(modelPath);
  World baselineWorld(modelPath);

  const int dropBoxBody = mj_name2id(&firstWorld.model(), mjOBJ_BODY, "drop_box");
  if (dropBoxBody < 0) {
    std::printf("perturb: FAIL - body 'drop_box' not found in model\n");
    return false;
  }

  const mjtNum localPosition[kSpatialDimensions] = {0.0, 0.0, 0.0};
  const mjtNum localMass = firstWorld.model().body_mass[dropBoxBody];
  const mjtNum initialReferencePosition[kSpatialDimensions] = {
      firstWorld.data().xpos[kSpatialDimensions * dropBoxBody],
      firstWorld.data().xpos[kSpatialDimensions * dropBoxBody + 1],
      firstWorld.data().xpos[kSpatialDimensions * dropBoxBody + 2],
  };
  const mjtNum raisedReferencePosition[kSpatialDimensions] = {
      initialReferencePosition[0],
      initialReferencePosition[1],
      initialReferencePosition[2] + 0.50,
  };
  const std::vector<InputEvent> perturbationSession{
      {0, InputEvent::Type::Perturb, perturbationPayload("start", dropBoxBody, localPosition, localMass, initialReferencePosition)},
      {100, InputEvent::Type::Perturb, perturbationPayload("move", dropBoxBody, localPosition, localMass, raisedReferencePosition)},
      {400, InputEvent::Type::Perturb, perturbationPayload("stop", dropBoxBody, localPosition, localMass, raisedReferencePosition)},
  };

  mjvPerturb firstPerturbation{};
  mjvPerturb secondPerturbation{};
  mjv_defaultPerturb(&firstPerturbation);
  mjv_defaultPerturb(&secondPerturbation);

  constexpr int stepCount = 600;
  double highestBoxHeight = 0.0;
  for (int step = 0; step < stepCount; ++step) {
    for (const InputEvent& event : perturbationSession) {
      if (event.stepIndex != static_cast<uint64_t>(step))
        continue;
      applyPerturbationEvent(firstPerturbation, event);
      applyPerturbationEvent(secondPerturbation, event);
    }

    firstWorld.applyPertubationForce(firstPerturbation);
    secondWorld.applyPertubationForce(secondPerturbation);
    firstWorld.step();
    secondWorld.step();
    baselineWorld.step();

    highestBoxHeight = std::max(highestBoxHeight, firstWorld.data().xpos[kSpatialDimensions * dropBoxBody + 2]);
    if (verification::hashState(firstWorld.model(), firstWorld.data()) != verification::hashState(secondWorld.model(), secondWorld.data())) {
      std::printf("perturb: FAIL - replay state streams diverged at step %d\n", step);
      return false;
    }
  }

  bool appliedForcesCleared = true;
  for (int bodyId = 0; bodyId < firstWorld.model().nbody; ++bodyId) {
    for (int component = 0; component < kSpatialForceDimensions; ++component) {
      if (firstWorld.data().xfrc_applied[kSpatialForceDimensions * bodyId + component] != 0.0)
        appliedForcesCleared = false;
    }
  }

  const double requiredHeight = initialReferencePosition[2] + 0.20;
  const bool physicalLiftPassed = highestBoxHeight >= requiredHeight;
  const bool baselineHashDiffers = verification::hashState(firstWorld.model(), firstWorld.data()) != verification::hashState(baselineWorld.model(), baselineWorld.data());
  const bool passed = physicalLiftPassed && appliedForcesCleared && baselineHashDiffers;
  std::printf("perturb: given a journaled grab, +0.50 m move, and release on drop_box, then peak height %.3f m "
              "(need >= %.3f), release forces cleared %s, bit-exact twin replay and different no-perturbation hash: %s\n",
              highestBoxHeight, requiredHeight, appliedForcesCleared ? "yes" : "no", passed ? "PASS" : "FAIL");
  return passed;
}

// Given two identical worlds walking in lockstep, then their state streams
// are bit-identical. Two independently constructed Worlds, gait active from
// launch — the comparison can never see a value next to itself, and the gait
// engine's ctrl-writing path is inside the claim.
bool scenarioDeterminism(const std::string& modelPath, uint64_t /*seed*/) {
  World firstWorld(modelPath);
  World secondWorld(modelPath);
  Control firstControl(firstWorld);
  Control secondControl(secondWorld);
  firstControl.startWalking();
  secondControl.startWalking();
  constexpr int stepCount = 500;

  for (int step = 0; step < stepCount; ++step) {
    firstControl.update();
    secondControl.update();
    firstWorld.step();
    secondWorld.step();
    if (verification::hashState(firstWorld.model(), firstWorld.data()) != verification::hashState(secondWorld.model(), secondWorld.data())) {
      std::printf("determinism: FAIL - state streams diverged at step %d\n", step);
      return false;
    }
  }

  std::printf("determinism: given two identical worlds walking %dx in lockstep, "
              "then state streams are bit-identical: PASS\n",
              stepCount);
  return true;
}

// Given the hexapod launched with the stand pose commanded, then it stands
// up and holds: across the final 60 s of a 64 s run (the first 4 s absorbs
// the stand-up transient), the worst joint tracking error stays below
// 0.05 rad and the trunk never sinks below 0.10 m. The thresholds are
// independent of the code: 0.05 rad is the story #10 acceptance number, and
// the height band comes from geometry — standing is 0.16 m (0.32 m of tibia
// drop less 0.16 m of femur rise), belly rest is 0.055 m; 0.10 m sits far
// from both.
bool scenarioStand(const std::string& modelPath, uint64_t /*seed*/) {
  World world(modelPath);
  Control control(world);
  control.holdStandPose();

  constexpr int standUpSteps = 2000; // 4.0 s for the stand-up transient
  constexpr int holdSteps = 30000;   // 60.0 s the story requires held
  for (int step = 0; step < standUpSteps; ++step) {
    world.step();
  }

  double worstTrackingError = 0.0;
  double lowestTrunkHeight = 2.0;
  for (int step = 0; step < holdSteps; ++step) {
    world.step();
    worstTrackingError = std::max(worstTrackingError, world.maxJointTrackingError());
    lowestTrunkHeight = std::min(lowestTrunkHeight, world.trunkHeight());
  }

  const bool passed = worstTrackingError < 0.05 && lowestTrunkHeight >= 0.10;
  std::printf("stand: given the stand pose commanded from launch, then over "
              "the last 60 s the worst tracking error is %.3f rad (need < 0.050) "
              "and the lowest trunk height is %.3f m (need >= 0.100): %s\n",
              worstTrackingError, lowestTrunkHeight, passed ? "PASS" : "FAIL");
  return passed;
}

// Given the hexapod launched with actuation disabled, then gravity wins:
// within 3 s the trunk rests below 0.08 m. Thresholds are independent of
// the code: free fall from the 0.30 m spawn takes ~0.25 s, the belly rest
// is 0.055 m (half the trunk) and the active stand is 0.16 m — 0.08 m sits
// far from both. The permanent honest-physics check: no hidden force can
// hold the robot up.
bool scenarioSanity(const std::string& modelPath, uint64_t /*seed*/) {
  World world(modelPath);
  Control control(world);
  control.holdStandPose(); // targets parked; the breaker stays open
  world.disabledActuation();

  constexpr int collapseSteps = 1500; // 3.0 s of pure gravity and contact
  for (int step = 0; step < collapseSteps; ++step) {
    world.step();
  }

  const double trunkHeight = world.trunkHeight();
  const bool passed = trunkHeight < 0.08;
  std::printf("sanity: given actuation disabled from launch, then after 3.0 s of "
              "gravity the trunk rests at %.3f m (need < 0.080): %s\n",
              trunkHeight, passed ? "PASS" : "FAIL");
  return passed;
}

// Given the hexapod standing, then commanded to walk, it covers 5 m of
// forward displacement within 60 s of walking, straight (lateral drift
// <= 0.25 m) with the trunk never near the ground (>= 0.10 m — the stand
// gate's geometric band: standing 0.16 m, belly rest 0.055 m). The 4 s
// stand-up transient is excluded from the clock, as in the stand gate.
// Thresholds are the story #11 acceptance numbers and geometry, not code
// outputs. Stops early at 5 m so the time-to-distance is the honest number.
bool scenarioWalk5m(const std::string& modelPath, uint64_t /*seed*/) {
  World world(modelPath);
  Control control(world);
  control.holdStandPose();

  constexpr int standUpSteps = 2000; // 4.0 s for the stand-up transient
  for (int step = 0; step < standUpSteps; ++step) {
    world.step();
  }

  const int trunkBody = mj_name2id(&world.model(), mjOBJ_BODY, "trunk");
  const double startLateral = world.data().xpos[kSpatialDimensions * trunkBody + 1];
  const double startDistance = world.traveledDistance();

  control.startWalking();

  constexpr int walkBudgetSteps = 30000; // 60.0 s at dt = 0.002
  constexpr double targetDistance = 5.0;
  constexpr double maxLateralDrift = 0.25;
  constexpr double minTrunkHeight = 0.10;

  double distanceCovered = 0.0;
  double worstLateralDrift = 0.0;
  double lowestTrunkHeight = 2.0;
  int stepsWalked = 0;

  const auto walkStartWall = std::chrono::steady_clock::now();
  for (int step = 0; step < walkBudgetSteps; ++step) {
    control.update();
    world.step();
    ++stepsWalked;

    distanceCovered = world.traveledDistance() - startDistance;
    worstLateralDrift = std::max(worstLateralDrift, std::abs(world.data().xpos[kSpatialDimensions * trunkBody + 1] - startLateral));
    lowestTrunkHeight = std::min(lowestTrunkHeight, world.trunkHeight());

    if (distanceCovered >= targetDistance)
      break;
  }
  const double walkWallSeconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - walkStartWall).count();

  const bool passed = distanceCovered >= targetDistance && worstLateralDrift <= maxLateralDrift && lowestTrunkHeight >= minTrunkHeight;
  std::printf("walk-5m: given the walk commanded after stand-up, then %.2f m covered "
              "in %.1f s (need >= 5.0 m in <= 60.0 s), lateral drift %.3f m "
              "(need <= 0.250), lowest trunk %.3f m (need >= 0.100), "
              "%.0f steps/s: %s\n",
              distanceCovered, stepsWalked * world.timestep(), worstLateralDrift, lowestTrunkHeight, stepsWalked / walkWallSeconds, passed ? "PASS" : "FAIL");
  return passed;
}

// Given the hexapod walking headless, then physics steps at >= 2000 steps/s
// (the PRD performance budget for ~30 DOF). The floor sits far below what the
// model actually achieves, so machine variance cannot flip the verdict.
bool scenarioThroughput(const std::string& modelPath, uint64_t /*seed*/) {
  World world(modelPath);
  Control control(world);
  control.startWalking();

  constexpr int measuredSteps = 5000; // 10.0 s of simulated time
  const auto startWall = std::chrono::steady_clock::now();
  for (int step = 0; step < measuredSteps; ++step) {
    control.update();
    world.step();
  }
  const double wallSeconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - startWall).count();
  const double stepsPerSecond = measuredSteps / wallSeconds;

  constexpr double minStepsPerSecond = 2000.0;
  const bool passed = stepsPerSecond >= minStepsPerSecond;
  std::printf("throughput: given %d headless walking steps on the hexapod, then "
              "%.0f steps/s (need >= 2000): %s\n",
              measuredSteps, stepsPerSecond, passed ? "PASS" : "FAIL");
  return passed;
}

// Given the same scripted input session — InputEvents stamped by effect-step,
// payloads in the exact format the viewer journals ("key value" for sliders,
// gait token for Gait events, sit/stand token for Pose events) — applied into
// two independently constructed worlds walking in lockstep, then their state
// streams are bit-identical. A third, no-events baseline must end at a
// DIFFERENT hash: that leg kills the false positive where ignored events leave
// both worlds identical (a pure lockstep gate cannot tell the inputs did
// nothing). Values sit inside the slider ranges; same-stamp events exercise
// last-wins. The session includes a turnRate change, a gait switch, a speed
// change, a sit/stand cycle, a manual teleop segment (drive mode switch,
// forward/strafe/turn keys), and dance start/stop/interruption events so every
// viewer input is proven replay-exact.
// The run is long enough for the boundary switch to land AND for both pose
// transitions to complete: sit at 200 adopts at a cycle boundary <= 400 and
// settles <= 900; stand at 1200 settles <= 1700, leaving 800 steps of resumed
// walking inside the run. No threshold is recomputed from code — the claim is
// bit equality.
bool scenarioSliderDeterminism(const std::string& modelPath, uint64_t /*seed*/) {
  const std::vector<InputEvent> sliderSession{
      {100, InputEvent::Type::Slider, "frequency 2.5"},
      {100, InputEvent::Type::Slider, "stride 0.14"},
      {200, InputEvent::Type::Pose, "sit"},
      {300, InputEvent::Type::Slider, "stanceHeight 0.12"},
      {500, InputEvent::Type::Slider, "frequency 1.0"},
      {600, InputEvent::Type::Gait, "ripple"},
      {700, InputEvent::Type::Slider, "stride 0.05"},
      {700, InputEvent::Type::Slider, "frequency 2.0"},
      {800, InputEvent::Type::Slider, "turnRate 1.0"},
      {900, InputEvent::Type::Slider, "speed 2.0"},
      {1200, InputEvent::Type::Pose, "stand"},
      {1800, InputEvent::Type::DriveMode, "manual"},
      {1850, InputEvent::Type::Key, "w press"},
      {2000, InputEvent::Type::Key, "w release"},
      {2050, InputEvent::Type::Key, "a press"},
      {2200, InputEvent::Type::Key, "a release"},
      {2250, InputEvent::Type::Key, "q press"},
      {2400, InputEvent::Type::Key, "q release"},
      {2450, InputEvent::Type::DriveMode, "automatic"},
      {2600, InputEvent::Type::Dance, "start"},
      {3000, InputEvent::Type::Dance, "stop"},
      {3200, InputEvent::Type::Dance, "start"},
      {3300, InputEvent::Type::Gait, "wave"},
      {3400, InputEvent::Type::Dance, "start"},
      {3500, InputEvent::Type::Slider, "stanceHeight 0.13"},
      {3500, InputEvent::Type::Slider, "levelingStrength 0.0"},
  };
  constexpr int stepCount = 3600;

  World firstWorld(modelPath);
  World secondWorld(modelPath);
  World baselineWorld(modelPath);
  Control firstControl(firstWorld);
  Control secondControl(secondWorld);
  Control baselineControl(baselineWorld);
  firstControl.startWalking();
  secondControl.startWalking();
  baselineControl.startWalking();

  // Apply the session at the effect-step: when stepIndex() == stamp, before
  // the update() that consumes it — the same convention the viewer stamps by.
  // Held-key state is per-world: each world interprets its own key stream.
  TeleopHeldKeys firstHeldKeys;
  TeleopHeldKeys secondHeldKeys;
  const auto applySession = [&](Control& control, TeleopHeldKeys& heldKeys, int step) {
    for (const InputEvent& event : sliderSession) {
      if (event.stepIndex != static_cast<uint64_t>(step))
        continue;
      if (event.type == InputEvent::Type::Dance) {
        applyDanceEvent(control, event);
        continue;
      }
      if (event.type == InputEvent::Type::Gait) {
        control.stopDance();
        DriveCommand& command = control.driveCommand();
        if (event.payload == "tripod")
          command.gait = DriveCommand::Gait::Tripod;
        else if (event.payload == "ripple")
          command.gait = DriveCommand::Gait::Ripple;
        else if (event.payload == "wave")
          command.gait = DriveCommand::Gait::Wave;
        continue;
      }
      // Pose payloads are bare tokens like Gait — branch before the
      // "key value" parse, which would find no space.
      if (event.type == InputEvent::Type::Pose) {
        if (event.payload == "sit")
          control.sit();
        else if (event.payload == "stand")
          control.stand();
        continue;
      }
      // Key and DriveMode payloads are space-less tokens too — interpret
      // them with the shared teleop interpreter before the "key value" parse.
      if (event.type == InputEvent::Type::Key || event.type == InputEvent::Type::DriveMode) {
        applyTeleopEvent(control, heldKeys, event);
        continue;
      }
      applySliderEvent(control, event);
    }
  };

  for (int step = 0; step < stepCount; ++step) {
    applySession(firstControl, firstHeldKeys, step);
    applySession(secondControl, secondHeldKeys, step);
    firstControl.update();
    secondControl.update();
    baselineControl.update();
    firstWorld.step();
    secondWorld.step();
    baselineWorld.step();
    if (verification::hashState(firstWorld.model(), firstWorld.data()) != verification::hashState(secondWorld.model(), secondWorld.data())) {
      std::printf("slider-determinism: FAIL - state streams diverged at step %d\n", step);
      return false;
    }
  }

  const uint64_t sessionHash = verification::hashState(firstWorld.model(), firstWorld.data());
  const uint64_t baselineHash = verification::hashState(baselineWorld.model(), baselineWorld.data());
  if (sessionHash == baselineHash) {
    std::printf("slider-determinism: FAIL - input session left the trajectory unchanged (events ignored?)\n");
    return false;
  }

  const bool levelingStrengthApplied = firstControl.gaitParameters().levelingStrength == 0.0 && secondControl.gaitParameters().levelingStrength == 0.0;
  if (!levelingStrengthApplied) {
    std::printf("slider-determinism: FAIL - levelingStrength slider event was not applied\n");
    return false;
  }

  std::printf("slider-determinism: given the same scripted input session (sliders, turn rate, gait switch, speed, sit/stand, "
              "teleop keys, drive mode, dance) applied at effect-steps into two worlds walking %dx in lockstep, then state streams are "
              "bit-identical and differ from the no-events baseline: PASS\n",
              stepCount);
  return true;
}

// Given the hexapod walking, when gaits switch tripod -> ripple -> wave ->
// tripod mid-walk (2 s in each, driven by scripted Gait events in the exact
// format the viewer journals), then it never falls (trunk >= 0.10 m every
// step — the stand gate's geometric band: standing 0.16 m, belly rest
// 0.055 m), keeps walking (>= 0.5 m forward; every gait covers roughly
// 0.15 m/s at defaults, so 8 s gives ~1.2 m — 0.5 is a wide margin), and the
// final state hash DIFFERS from a tripod-only baseline world. That last leg
// kills the false positive where ignored gait events let the robot walk
// tripod forever and pass the first two claims. Thresholds are geometry and
// story numbers, not code outputs.
bool scenarioGaitSwitch(const std::string& modelPath, uint64_t /*seed*/) {
  const std::vector<InputEvent> gaitSession{
      {3000, InputEvent::Type::Gait, "ripple"},
      {4000, InputEvent::Type::Gait, "wave"},
      {5000, InputEvent::Type::Gait, "tripod"},
  };

  World world(modelPath);
  World baselineWorld(modelPath);
  Control control(world);
  Control baselineControl(baselineWorld);
  control.holdStandPose();
  baselineControl.holdStandPose();

  constexpr int standUpSteps = 2000; // 4.0 s stand-up transient, stand-gate precedent
  for (int step = 0; step < standUpSteps; ++step) {
    world.step();
    baselineWorld.step();
  }

  control.startWalking();
  baselineControl.startWalking();
  const double startDistance = world.traveledDistance();

  // Apply each event at its effect-stamp, before the update() that consumes
  // it — the same convention the viewer stamps by. Stamps are absolute world
  // steps: walk starts at step 2000, switches land 2 s apart.
  const auto applySession = [&](uint64_t stepIndex) {
    for (const InputEvent& event : gaitSession) {
      if (event.stepIndex != stepIndex)
        continue;
      DriveCommand& command = control.driveCommand();
      if (event.payload == "tripod")
        command.gait = DriveCommand::Gait::Tripod;
      else if (event.payload == "ripple")
        command.gait = DriveCommand::Gait::Ripple;
      else if (event.payload == "wave")
        command.gait = DriveCommand::Gait::Wave;
    }
  };

  constexpr int walkSteps = 4000; // 8.0 s: two seconds in each gait
  constexpr double minTrunkHeight = 0.10;
  constexpr double minForwardDistance = 0.5;
  double lowestTrunkHeight = 2.0;

  for (int step = 0; step < walkSteps; ++step) {
    applySession(world.stepIndex());
    control.update();
    baselineControl.update();
    world.step();
    baselineWorld.step();
    lowestTrunkHeight = std::min(lowestTrunkHeight, world.trunkHeight());
  }

  const double forwardDistance = world.traveledDistance() - startDistance;
  const uint64_t switchedHash = verification::hashState(world.model(), world.data());
  const uint64_t baselineHash = verification::hashState(baselineWorld.model(), baselineWorld.data());

  const bool passed = lowestTrunkHeight >= minTrunkHeight && forwardDistance >= minForwardDistance && switchedHash != baselineHash;
  std::printf("gait-switch: given tripod->ripple->wave->tripod switched mid-walk, then "
              "lowest trunk %.3f m (need >= 0.100), %.2f m forward (need >= 0.50), "
              "state hash differs from tripod-only baseline: %s\n",
              lowestTrunkHeight, forwardDistance, passed ? "PASS" : "FAIL");
  return passed;
}

// Given the hexapod commanded to spin in place (stride 0, turnRate 1.5 rad/s
// commanded), then it yaws a full 360 degrees within 30 s
// (at the commanded rate a full turn takes ~4.2 s — a wide margin), never
// falls (trunk >= 0.10 m, the stand gate's geometric band), and stays in
// place (never wanders more than 0.25 m from the turn-start point — the
// walk-5m lateral-drift allowance). Yaw is unwrapped from the trunk
// quaternion so the full turn accumulates across the +/-pi seam. If the turn
// math were broken the yaw would never reach 360 and the gate fails on its
// own — no baseline leg needed.
bool scenarioTurn360(const std::string& modelPath, uint64_t /*seed*/) {
  World world(modelPath);
  Control control(world);
  control.holdStandPose();

  constexpr int standUpSteps = 2000; // 4.0 s stand-up transient
  for (int step = 0; step < standUpSteps; ++step) {
    world.step();
  }

  control.startWalking();
  control.gaitParameters().stride = 0.0; // spin in place: no forward stride
  control.driveCommand().turnRate = 1.5; // rad/s, the full slider range

  const int trunkBody = mj_name2id(&world.model(), mjOBJ_BODY, "trunk");
  const double startX = world.data().xpos[kSpatialDimensions * trunkBody];
  const double startY = world.data().xpos[kSpatialDimensions * trunkBody + 1];

  const auto trunkYaw = [&]() {
    const mjtNum* quaternion = &world.data().xquat[4 * trunkBody];
    const double qw = quaternion[0];
    const double qx = quaternion[1];
    const double qy = quaternion[2];
    const double qz = quaternion[3];
    return std::atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz));
  };

  constexpr int turnBudgetSteps = 15000; // 30.0 s at dt = 0.002
  constexpr double fullTurn = 2.0 * std::numbers::pi;
  constexpr double minTrunkHeight = 0.10;
  constexpr double maxDisplacement = 0.25;

  double accumulatedYaw = 0.0;
  double previousYaw = trunkYaw();
  double lowestTrunkHeight = 2.0;
  double worstDisplacement = 0.0;
  int stepsTurned = 0;

  for (int step = 0; step < turnBudgetSteps; ++step) {
    control.update();
    world.step();
    ++stepsTurned;

    const double yaw = trunkYaw();
    double yawDelta = yaw - previousYaw;
    if (yawDelta > std::numbers::pi)
      yawDelta -= 2.0 * std::numbers::pi;
    if (yawDelta < -std::numbers::pi)
      yawDelta += 2.0 * std::numbers::pi;
    accumulatedYaw += yawDelta;
    previousYaw = yaw;

    lowestTrunkHeight = std::min(lowestTrunkHeight, world.trunkHeight());
    const double deltaX = world.data().xpos[kSpatialDimensions * trunkBody] - startX;
    const double deltaY = world.data().xpos[kSpatialDimensions * trunkBody + 1] - startY;
    worstDisplacement = std::max(worstDisplacement, std::hypot(deltaX, deltaY));

    if (std::abs(accumulatedYaw) >= fullTurn)
      break;
  }

  const bool passed = std::abs(accumulatedYaw) >= fullTurn && lowestTrunkHeight >= minTrunkHeight && worstDisplacement <= maxDisplacement;
  std::printf("turn-360: given stride 0 and turnRate 1.5 rad/s, then %.0f degrees yawed "
              "in %.1f s (need >= 360 in <= 30.0), lowest trunk %.3f m (need >= 0.100), "
              "worst displacement %.3f m (need <= 0.250): %s\n",
              std::abs(accumulatedYaw) * 180.0 / std::numbers::pi, stepsTurned * world.timestep(), lowestTrunkHeight, worstDisplacement, passed ? "PASS" : "FAIL");
  return passed;
}

// Given the hexapod walking through the full speed slider range — 0.25x for
// 2 s, 3.0x for 2 s, 1.0x for 2 s, driven by scripted Slider events in the
// exact format the viewer journals — then it never falls (trunk >= 0.10 m
// every step, the stand gate's geometric band: standing 0.16 m, belly rest
// 0.055 m), keeps moving (>= 0.5 m forward; the three segments theoretically
// cover ~1.3 m, so 0.5 is a wide margin), the fast segment covers >= 3x the
// slow segment's distance (the commanded speed ratio is 12x; 3x is a wide
// floor — this leg proves speed actually modulates the walk, which survival
// alone cannot), and the final state hash DIFFERS from a speed-1-only
// baseline world (the false-positive leg: ignored speed events would leave
// both worlds identical). Thresholds are geometry and commanded ratios, not
// code outputs.
bool scenarioSpeedRange(const std::string& modelPath, uint64_t /*seed*/) {
  const std::vector<InputEvent> speedSession{
      {2000, InputEvent::Type::Slider, "speed 0.25"},
      {3000, InputEvent::Type::Slider, "speed 3.0"},
      {4000, InputEvent::Type::Slider, "speed 1.0"},
  };

  World world(modelPath);
  World baselineWorld(modelPath);
  Control control(world);
  Control baselineControl(baselineWorld);
  control.holdStandPose();
  baselineControl.holdStandPose();

  constexpr int standUpSteps = 2000; // 4.0 s stand-up transient, stand-gate precedent
  for (int step = 0; step < standUpSteps; ++step) {
    world.step();
    baselineWorld.step();
  }

  control.startWalking();
  baselineControl.startWalking();
  const double startDistance = world.traveledDistance();

  // Apply each event at its effect-stamp, before the update() that consumes
  // it — the same convention the viewer stamps by.
  const auto applySession = [&](uint64_t stepIndex) {
    for (const InputEvent& event : speedSession) {
      if (event.stepIndex != stepIndex)
        continue;
      const auto separator = event.payload.find(' ');
      const double value = std::stod(event.payload.substr(separator + 1));
      control.gaitParameters().speed = value;
    }
  };

  constexpr int walkSteps = 3000; // 6.0 s: two seconds at each speed
  constexpr double minTrunkHeight = 0.10;
  constexpr double minForwardDistance = 0.5;
  constexpr double minFastToSlowRatio = 3.0;

  double lowestTrunkHeight = 2.0;
  double distanceAtSlowEnd = 0.0;
  double distanceAtFastEnd = 0.0;

  for (int step = 0; step < walkSteps; ++step) {
    const uint64_t stepIndex = world.stepIndex();
    // Snapshot segment boundaries before the boundary step's event lands.
    if (stepIndex == 3000)
      distanceAtSlowEnd = world.traveledDistance();
    if (stepIndex == 4000)
      distanceAtFastEnd = world.traveledDistance();
    applySession(stepIndex);
    control.update();
    baselineControl.update();
    world.step();
    baselineWorld.step();
    lowestTrunkHeight = std::min(lowestTrunkHeight, world.trunkHeight());
  }

  const double forwardDistance = world.traveledDistance() - startDistance;
  const double slowSegmentDistance = distanceAtSlowEnd - startDistance;
  const double fastSegmentDistance = distanceAtFastEnd - distanceAtSlowEnd;
  const uint64_t sessionHash = verification::hashState(world.model(), world.data());
  const uint64_t baselineHash = verification::hashState(baselineWorld.model(), baselineWorld.data());

  const bool passed = lowestTrunkHeight >= minTrunkHeight && forwardDistance >= minForwardDistance && fastSegmentDistance >= minFastToSlowRatio * slowSegmentDistance &&
                      sessionHash != baselineHash;
  std::printf("speed-range: given speed 0.25x/3.0x/1.0x driven mid-walk, then lowest trunk %.3f m "
              "(need >= 0.100), %.2f m forward (need >= 0.50), fast/slow distance ratio %.1f "
              "(need >= 3.0), state hash differs from speed-1 baseline: %s\n",
              lowestTrunkHeight, forwardDistance, fastSegmentDistance / slowSegmentDistance, passed ? "PASS" : "FAIL");
  return passed;
}

// Given the hexapod walking, then commanded to sit mid-walk, hold, and stand
// again (Pose events in the exact format the viewer journals), then the
// descent is controlled (trunk >= 0.04 m every step — below the 0.055 m belly
// rest with margin — and |trunk pitch| <= 30 degrees every step; walking
// oscillates a few degrees, 30 is a wide tumble margin), the sit actually
// happens (trunk <= 0.09 m throughout the sit-hold window; the sit pose
// targets ~0.08 m, standing is 0.16 m — 0.09 sits far from both, and ignored
// sit events would fail this leg), the pose is held with tight tracking
// (worst joint tracking error < 0.05 rad in the sit-hold window — story #10's
// static-hold number, checked while the pose is still; a walking robot's
// swing legs always lag, so the number only means something at rest), the
// stand recovers (trunk >= 0.10 m over the recovery window — the stand gate's
// geometric band), walking resumes (>= 0.1 m forward in the final 2 s window;
// nominal walking covers ~0.3 m — proves stand returns to the gait rather
// than stranding the robot idle), and the final hash DIFFERS from a no-events
// baseline. Windows start after the worst-case adoption + 500-step transition
// so they measure settled behavior, not the transient. Thresholds are
// geometry and story numbers, not code outputs.
bool scenarioSitStand(const std::string& modelPath, uint64_t /*seed*/) {
  const std::vector<InputEvent> poseSession{
      {3000, InputEvent::Type::Pose, "sit"},
      {5000, InputEvent::Type::Pose, "stand"},
  };

  World world(modelPath);
  World baselineWorld(modelPath);
  Control control(world);
  Control baselineControl(baselineWorld);
  control.holdStandPose();
  baselineControl.holdStandPose();

  constexpr int standUpSteps = 2000; // 4.0 s stand-up transient, stand-gate precedent
  for (int step = 0; step < standUpSteps; ++step) {
    world.step();
    baselineWorld.step();
  }

  control.startWalking();
  baselineControl.startWalking();

  const auto applySession = [&](uint64_t stepIndex) {
    for (const InputEvent& event : poseSession) {
      if (event.stepIndex != stepIndex)
        continue;
      if (event.payload == "sit")
        control.sit();
      else if (event.payload == "stand")
        control.stand();
    }
  };

  constexpr int walkSteps = 5000;          // steps 2000..6999: walk, sit, hold, stand, walk
  constexpr uint64_t sitHoldStart = 4000;  // sit at 3000: boundary <= 3333 + 500 transition < 4000
  constexpr uint64_t sitHoldEnd = 5000;    // stand commanded at 5000
  constexpr uint64_t recoveryStart = 6000; // stand at 5000 + 500 transition < 6000
  constexpr double minTrunkHeight = 0.04;
  constexpr double maxAbsPitchRadians = 30.0 * std::numbers::pi / 180.0;
  constexpr double maxSitTrunkHeight = 0.09;
  constexpr double maxSitHoldTrackingError = 0.05;
  constexpr double minRecoveryTrunkHeight = 0.10;
  constexpr double minResumeDistance = 0.1;

  double lowestTrunkHeight = 2.0;
  double worstAbsPitch = 0.0;
  double highestSitTrunk = 0.0;
  double worstSitHoldTracking = 0.0;
  double lowestRecoveryTrunk = 2.0;
  double distanceAtRecoveryStart = 0.0;

  for (int step = 0; step < walkSteps; ++step) {
    const uint64_t stepIndex = world.stepIndex();
    if (stepIndex == recoveryStart)
      distanceAtRecoveryStart = world.traveledDistance();
    applySession(stepIndex);
    control.update();
    baselineControl.update();
    world.step();
    baselineWorld.step();

    lowestTrunkHeight = std::min(lowestTrunkHeight, world.trunkHeight());
    worstAbsPitch = std::max(worstAbsPitch, std::abs(world.trunkPitch()));
    if (stepIndex >= sitHoldStart && stepIndex < sitHoldEnd) {
      highestSitTrunk = std::max(highestSitTrunk, world.trunkHeight());
      worstSitHoldTracking = std::max(worstSitHoldTracking, world.maxJointTrackingError());
    }
    if (stepIndex >= recoveryStart)
      lowestRecoveryTrunk = std::min(lowestRecoveryTrunk, world.trunkHeight());
  }

  const double resumeDistance = world.traveledDistance() - distanceAtRecoveryStart;
  const uint64_t sessionHash = verification::hashState(world.model(), world.data());
  const uint64_t baselineHash = verification::hashState(baselineWorld.model(), baselineWorld.data());

  const bool passed = lowestTrunkHeight >= minTrunkHeight && worstAbsPitch <= maxAbsPitchRadians && highestSitTrunk <= maxSitTrunkHeight &&
                      worstSitHoldTracking < maxSitHoldTrackingError && lowestRecoveryTrunk >= minRecoveryTrunkHeight && resumeDistance >= minResumeDistance &&
                      sessionHash != baselineHash;
  std::printf("sit-stand: given sit mid-walk, hold, stand, then lowest trunk %.3f m (need >= 0.040), "
              "worst pitch %.1f deg (need <= 30.0), sit-hold trunk %.3f m (need <= 0.090), "
              "sit-hold tracking %.3f rad (need < 0.050), recovery trunk %.3f m (need >= 0.100), "
              "%.2f m after stand (need >= 0.10), state hash differs from no-events baseline: %s\n",
              lowestTrunkHeight, worstAbsPitch * 180.0 / std::numbers::pi, highestSitTrunk, worstSitHoldTracking, lowestRecoveryTrunk, resumeDistance, passed ? "PASS" : "FAIL");
  return passed;
}

// Given the hexapod driven through a square course in manual mode — four
// forward legs with left turns between them, then a strafe out-and-back, a
// reverse leg, and a final left turn at speed 2.0 (scripted DriveMode/Key/
// Slider events in the exact format the viewer journals) — then it never
// falls (trunk >= 0.10 m every step, the stand gate's geometric band), the
// square actually happens (the four forward legs total >= 1.5 m; nominal
// walking covers ~0.55 m per 2 s leg, so theory is ~2.2 m and 1.5 is a wide
// margin; each turn yaws 60..120 degrees around the commanded 90), it returns
// near its start (final displacement <= 1.0 m; open-loop headings and leg
// lengths drift, a closed square is still roughly a closed square), strafing
// works both ways (the left leg gains >= 0.10 m lateral, the right leg loses
// >= 0.10 m; projection theory gives ~0.28 m per 2 s leg and scuffing eats
// roughly half, so the 3 s legs clear 0.10 with room), reverse works
// (>= 0.10 m backward), the speed-2 turn still yaws 40..130 degrees over its
// 2.6 s window (the decoupled-turn claim: commanded is ~220 degrees over the
// window and foot slip at double cadence costs most of it, but the turn must
// still happen; a speed-coupled regression yaws ~330 degrees here, a
// dead turn 0 — both outside the band), and the final hash DIFFERS
// from a key-less manual baseline (the false-positive leg: ignored key events
// would leave both worlds marching in place identically). Thresholds are
// geometry and commanded values, not code outputs.
bool scenarioSquareCourse(const std::string& modelPath, uint64_t /*seed*/) {
  const std::vector<InputEvent> courseSession{
      {2000, InputEvent::Type::DriveMode, "manual"}, {2100, InputEvent::Type::Key, "w press"},       {3100, InputEvent::Type::Key, "w release"},
      {3200, InputEvent::Type::Key, "q press"},      {3850, InputEvent::Type::Key, "q release"},     {3950, InputEvent::Type::Key, "w press"},
      {4950, InputEvent::Type::Key, "w release"},    {5050, InputEvent::Type::Key, "q press"},       {5700, InputEvent::Type::Key, "q release"},
      {5800, InputEvent::Type::Key, "w press"},      {6800, InputEvent::Type::Key, "w release"},     {6900, InputEvent::Type::Key, "q press"},
      {7550, InputEvent::Type::Key, "q release"},    {7650, InputEvent::Type::Key, "w press"},       {8650, InputEvent::Type::Key, "w release"},
      {8750, InputEvent::Type::Key, "q press"},      {9400, InputEvent::Type::Key, "q release"},     {9500, InputEvent::Type::Key, "a press"},
      {11000, InputEvent::Type::Key, "a release"},   {11100, InputEvent::Type::Key, "d press"},      {12600, InputEvent::Type::Key, "d release"},
      {12700, InputEvent::Type::Key, "s press"},     {13450, InputEvent::Type::Key, "s release"},    {13550, InputEvent::Type::Key, "w press"},
      {14300, InputEvent::Type::Key, "w release"},   {14400, InputEvent::Type::Slider, "speed 2.0"}, {14500, InputEvent::Type::Key, "q press"},
      {15800, InputEvent::Type::Key, "q release"},   {15900, InputEvent::Type::Slider, "speed 1.0"},
  };
  // The baseline lives in manual mode with the same speed changes but no
  // keys: it marches in place. Ignored key events would make the session
  // world identical to it — that is what the hash leg catches.
  const std::vector<InputEvent> baselineSession{
      {2000, InputEvent::Type::DriveMode, "manual"},
      {14400, InputEvent::Type::Slider, "speed 2.0"},
      {15900, InputEvent::Type::Slider, "speed 1.0"},
  };

  World world(modelPath);
  World baselineWorld(modelPath);
  Control control(world);
  Control baselineControl(baselineWorld);
  control.holdStandPose();
  baselineControl.holdStandPose();

  constexpr int standUpSteps = 2000; // 4.0 s stand-up transient, stand-gate precedent
  for (int step = 0; step < standUpSteps; ++step) {
    world.step();
    baselineWorld.step();
  }

  control.startWalking();
  baselineControl.startWalking();

  const int trunkBody = mj_name2id(&world.model(), mjOBJ_BODY, "trunk");
  const auto trunkX = [&]() { return world.data().xpos[kSpatialDimensions * trunkBody]; };
  const auto trunkY = [&]() { return world.data().xpos[kSpatialDimensions * trunkBody + 1]; };
  const auto trunkYaw = [&]() {
    const mjtNum* quaternion = &world.data().xquat[4 * trunkBody];
    const double qw = quaternion[0];
    const double qx = quaternion[1];
    const double qy = quaternion[2];
    const double qz = quaternion[3];
    return std::atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz));
  };

  // Snapshots at the leg boundaries: position and unwrapped yaw, taken before
  // the boundary step's events land (the speed-range snapshot precedent).
  struct CourseSnapshot {
    double x;
    double y;
    double yaw;
  };
  const std::vector<uint64_t> boundarySteps{2100, 3200, 3950, 5050, 5800, 6900, 7650, 8750, 9500, 11000, 12700, 13550, 14500, 15900};
  std::map<uint64_t, CourseSnapshot> snapshots;

  TeleopHeldKeys heldKeys;
  TeleopHeldKeys baselineHeldKeys;
  const auto applySession = [&](Control& sessionControl, TeleopHeldKeys& sessionHeldKeys, const std::vector<InputEvent>& session, uint64_t stepIndex) {
    for (const InputEvent& event : session) {
      if (event.stepIndex != stepIndex)
        continue;
      if (event.type == InputEvent::Type::Key || event.type == InputEvent::Type::DriveMode) {
        applyTeleopEvent(sessionControl, sessionHeldKeys, event);
        continue;
      }
      const auto separator = event.payload.find(' ');
      const double value = std::stod(event.payload.substr(separator + 1));
      sessionControl.gaitParameters().speed = value;
    }
  };

  constexpr int courseSteps = 15000; // steps 2000..16999: the full course
  constexpr double minTrunkHeight = 0.10;
  constexpr double minForwardTotal = 1.5;
  constexpr double minTurnYaw = 60.0 * std::numbers::pi / 180.0;
  constexpr double maxTurnYaw = 120.0 * std::numbers::pi / 180.0;
  constexpr double minFastTurnYaw = 40.0 * std::numbers::pi / 180.0;
  constexpr double maxFastTurnYaw = 130.0 * std::numbers::pi / 180.0;
  constexpr double maxClosureDisplacement = 1.0;
  constexpr double minStrafeDisplacement = 0.10;
  constexpr double minReverseDisplacement = 0.10;

  double lowestTrunkHeight = 2.0;
  double accumulatedYaw = 0.0;
  double previousYaw = trunkYaw();

  for (int step = 0; step < courseSteps; ++step) {
    const uint64_t stepIndex = world.stepIndex();

    const double yaw = trunkYaw();
    double yawDelta = yaw - previousYaw;
    if (yawDelta > std::numbers::pi)
      yawDelta -= 2.0 * std::numbers::pi;
    if (yawDelta < -std::numbers::pi)
      yawDelta += 2.0 * std::numbers::pi;
    accumulatedYaw += yawDelta;
    previousYaw = yaw;

    if (std::find(boundarySteps.begin(), boundarySteps.end(), stepIndex) != boundarySteps.end())
      snapshots[stepIndex] = CourseSnapshot{trunkX(), trunkY(), accumulatedYaw};

    applySession(control, heldKeys, courseSession, stepIndex);
    applySession(baselineControl, baselineHeldKeys, baselineSession, stepIndex);
    control.update();
    baselineControl.update();
    world.step();
    baselineWorld.step();
    lowestTrunkHeight = std::min(lowestTrunkHeight, world.trunkHeight());
  }

  const auto legDistance = [&](uint64_t fromStep, uint64_t toStep) { return std::hypot(snapshots[toStep].x - snapshots[fromStep].x, snapshots[toStep].y - snapshots[fromStep].y); };
  const auto turnYaw = [&](uint64_t fromStep, uint64_t toStep) { return snapshots[toStep].yaw - snapshots[fromStep].yaw; };
  const auto yawInBand = [&](double yaw) { return yaw >= minTurnYaw && yaw <= maxTurnYaw; };
  const auto fastYawInBand = [&](double yaw) { return yaw >= minFastTurnYaw && yaw <= maxFastTurnYaw; };

  const double forwardTotal = legDistance(2100, 3200) + legDistance(3950, 5050) + legDistance(5800, 6900) + legDistance(7650, 8750);
  const double turn1Yaw = turnYaw(3200, 3950);
  const double turn2Yaw = turnYaw(5050, 5800);
  const double turn3Yaw = turnYaw(6900, 7650);
  const double turn4Yaw = turnYaw(8750, 9500);
  const double strafeLeftDisplacement = snapshots[11000].y - snapshots[9500].y;
  const double strafeRightDisplacement = snapshots[12700].y - snapshots[11000].y;
  const double reverseDisplacement = snapshots[12700].x - snapshots[13550].x;
  const double fastTurnYaw = turnYaw(14500, 15900);
  const double closureDisplacement = std::hypot(trunkX() - snapshots[2100].x, trunkY() - snapshots[2100].y);

  const uint64_t sessionHash = verification::hashState(world.model(), world.data());
  const uint64_t baselineHash = verification::hashState(baselineWorld.model(), baselineWorld.data());

  const bool passed = lowestTrunkHeight >= minTrunkHeight && forwardTotal >= minForwardTotal && yawInBand(turn1Yaw) && yawInBand(turn2Yaw) && yawInBand(turn3Yaw) &&
                      yawInBand(turn4Yaw) && closureDisplacement <= maxClosureDisplacement && strafeLeftDisplacement >= minStrafeDisplacement &&
                      strafeRightDisplacement <= -minStrafeDisplacement && reverseDisplacement >= minReverseDisplacement && fastYawInBand(fastTurnYaw) &&
                      sessionHash != baselineHash;
  std::printf("square-course: given a manual-mode square driven by scripted keys, then lowest trunk %.3f m (need >= 0.100), "
              "%.2f m across four forward legs (need >= 1.50), turns %.0f/%.0f/%.0f/%.0f deg (each need 60..120), "
              "closure %.2f m (need <= 1.00), strafe %+.2f/%+.2f m (need >= +0.10 / <= -0.10), "
              "reverse %.2f m (need >= 0.10), speed-2 turn %.0f deg (need 40..130), "
              "state hash differs from key-less manual baseline: %s\n",
              lowestTrunkHeight, forwardTotal, turn1Yaw * 180.0 / std::numbers::pi, turn2Yaw * 180.0 / std::numbers::pi, turn3Yaw * 180.0 / std::numbers::pi,
              turn4Yaw * 180.0 / std::numbers::pi, closureDisplacement, strafeLeftDisplacement, strafeRightDisplacement, reverseDisplacement,
              fastTurnYaw * 180.0 / std::numbers::pi, passed ? "PASS" : "FAIL");
  return passed;
}

// Given two identical walking hexapods commanded to dance through the same
// journaled start event, then their full performances are bit-identical, last
// at least 20 simulated seconds, and differ from a no-dance baseline. The
// choreography produces a measurable bob, turns in both directions, and a
// forward strut without the trunk approaching its 0.055 m resting height.
// Natural completion and an early stop both restore the pre-dance parameter
// surface; invalid starting states and interrupting commands follow the
// command lifecycle rather than leaving a frozen performance active.
bool scenarioDance(const std::string& modelPath, uint64_t /*seed*/) {
  const InputEvent danceStart{2000, InputEvent::Type::Dance, "start"};

  World world(modelPath);
  World replayWorld(modelPath);
  World baselineWorld(modelPath);
  Control control(world);
  Control replayControl(replayWorld);
  Control baselineControl(baselineWorld);
  control.holdStandPose();
  replayControl.holdStandPose();
  baselineControl.holdStandPose();

  constexpr int standUpSteps = 2000;
  for (int step = 0; step < standUpSteps; ++step) {
    world.step();
    replayWorld.step();
    baselineWorld.step();
  }

  const auto setPreDanceParameters = [](Control& sessionControl) {
    GaitParameters& parameters = sessionControl.gaitParameters();
    parameters.frequency = 1.2;
    parameters.stride = 0.08;
    parameters.stanceHeight = 0.15;
    parameters.speed = 1.1;
    parameters.levelingStrength = 0.0;
    DriveCommand& command = sessionControl.driveCommand();
    command.turnRate = 0.0;
    command.gait = DriveCommand::Gait::Tripod;
  };
  setPreDanceParameters(control);
  setPreDanceParameters(replayControl);
  setPreDanceParameters(baselineControl);
  control.startWalking();
  replayControl.startWalking();
  baselineControl.startWalking();

  const int trunkBody = mj_name2id(&world.model(), mjOBJ_BODY, "trunk");
  const auto trunkX = [&]() { return world.data().xpos[kSpatialDimensions * trunkBody]; };
  const auto trunkY = [&]() { return world.data().xpos[kSpatialDimensions * trunkBody + 1]; };
  const auto trunkYaw = [&]() {
    const mjtNum* quaternion = &world.data().xquat[4 * trunkBody];
    const double qw = quaternion[0];
    const double qx = quaternion[1];
    const double qy = quaternion[2];
    const double qz = quaternion[3];
    return std::atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz));
  };

  struct DanceSnapshot {
    double x;
    double y;
    double yaw;
  };
  const std::vector<uint64_t> boundarySteps{4000, 5200, 6000, 7200, 10000, 11000};
  std::map<uint64_t, DanceSnapshot> snapshots;

  constexpr int danceBudgetSteps = 20000;
  constexpr int minimumDanceSteps = 10000;
  constexpr double minTrunkHeight = 0.10;
  constexpr double minBobRange = 0.02;
  constexpr double minTurnYaw = 10.0 * std::numbers::pi / 180.0;
  constexpr double minStrutDistance = 0.10;

  double accumulatedYaw = 0.0;
  double previousYaw = trunkYaw();
  double lowestTrunkHeight = 2.0;
  double lowestBobHeight = 2.0;
  double highestBobHeight = 0.0;
  int danceSteps = 0;
  bool levelingStrengthPreservedDuringDance = true;

  for (int step = 0; step < danceBudgetSteps; ++step) {
    const uint64_t stepIndex = world.stepIndex();
    if (stepIndex == danceStart.stepIndex) {
      applyDanceEvent(control, danceStart);
      applyDanceEvent(replayControl, danceStart);
    }
    if (control.isDancing())
      ++danceSteps;

    const double yaw = trunkYaw();
    double yawDelta = yaw - previousYaw;
    if (yawDelta > std::numbers::pi)
      yawDelta -= 2.0 * std::numbers::pi;
    if (yawDelta < -std::numbers::pi)
      yawDelta += 2.0 * std::numbers::pi;
    accumulatedYaw += yawDelta;
    previousYaw = yaw;

    if (std::find(boundarySteps.begin(), boundarySteps.end(), stepIndex) != boundarySteps.end())
      snapshots[stepIndex] = DanceSnapshot{trunkX(), trunkY(), accumulatedYaw};

    control.update();
    replayControl.update();
    baselineControl.update();
    if (control.isDancing())
      levelingStrengthPreservedDuringDance = levelingStrengthPreservedDuringDance && control.gaitParameters().levelingStrength == 0.0;
    world.step();
    replayWorld.step();
    baselineWorld.step();

    lowestTrunkHeight = std::min(lowestTrunkHeight, world.trunkHeight());
    if (stepIndex >= 2000 && stepIndex < 3400) {
      lowestBobHeight = std::min(lowestBobHeight, world.trunkHeight());
      highestBobHeight = std::max(highestBobHeight, world.trunkHeight());
    }

    if (verification::hashState(world.model(), world.data()) != verification::hashState(replayWorld.model(), replayWorld.data())) {
      std::printf("dance: FAIL - replay state streams diverged at step %llu\n", static_cast<unsigned long long>(stepIndex));
      return false;
    }
  }

  const double bobRange = highestBobHeight - lowestBobHeight;
  const double clockwiseYaw = snapshots[5200].yaw - snapshots[4000].yaw;
  const double counterclockwiseYaw = snapshots[7200].yaw - snapshots[6000].yaw;
  const double strutDistance = std::hypot(snapshots[11000].x - snapshots[10000].x, snapshots[11000].y - snapshots[10000].y);
  const uint64_t danceHash = verification::hashState(world.model(), world.data());
  const uint64_t baselineHash = verification::hashState(baselineWorld.model(), baselineWorld.data());

  const auto hasRestoredPreDanceParameters = [&]() {
    const GaitParameters& parameters = control.gaitParameters();
    const DriveCommand& command = control.driveCommand();
    return parameters.frequency == 1.2 && parameters.stride == 0.08 && parameters.stanceHeight == 0.15 && parameters.speed == 1.1 && command.turnRate == 0.0 &&
           command.gait == DriveCommand::Gait::Tripod && parameters.levelingStrength == 0.0;
  };
  const bool completedNaturally = !control.isDancing() && danceSteps >= minimumDanceSteps && hasRestoredPreDanceParameters();

  control.startDance();
  for (int step = 0; step < 10; ++step) {
    control.update();
    world.step();
  }
  control.stopDance();
  const bool earlyStopRestored = !control.isDancing() && hasRestoredPreDanceParameters();

  control.useManualDriveMode();
  control.startDance();
  const bool manualStartRejected = !control.isDancing();

  control.useAutomaticDriveMode();
  control.startDance();
  control.sit();
  const bool poseInterruptedDance = !control.isDancing();
  control.startDance();
  const bool sitStartRejected = !control.isDancing();
  control.stand();

  control.startDance();
  control.useManualDriveMode();
  const bool driveModeInterruptedDance = !control.isDancing();

  control.useAutomaticDriveMode();
  control.startDance();
  control.resetGaitParameters();
  const bool resetInterruptedDance = !control.isDancing();

  const bool passed = completedNaturally && earlyStopRestored && levelingStrengthPreservedDuringDance && manualStartRejected && sitStartRejected && poseInterruptedDance &&
                      driveModeInterruptedDance && resetInterruptedDance && lowestTrunkHeight >= minTrunkHeight && bobRange >= minBobRange && clockwiseYaw <= -minTurnYaw &&
                      counterclockwiseYaw >= minTurnYaw && strutDistance >= minStrutDistance && danceHash != baselineHash;
  std::printf("dance: given a journaled performance, then %d steps (need >= 10000), lowest trunk %.3f m (need >= 0.100), "
              "bob %.3f m (need >= 0.020), turns %+.0f/%+.0f deg (need <= -10 / >= +10), strut %.2f m (need >= 0.10), "
              "natural/early restore %s/%s, leveling preserved %s, manual/sit rejection %s/%s, pose/drive/reset interruption %s/%s/%s, "
              "bit-exact replay and different baseline hash: %s\n",
              danceSteps, lowestTrunkHeight, bobRange, clockwiseYaw * 180.0 / std::numbers::pi, counterclockwiseYaw * 180.0 / std::numbers::pi, strutDistance,
              completedNaturally ? "yes" : "no", earlyStopRestored ? "yes" : "no", levelingStrengthPreservedDuringDance ? "yes" : "no", manualStartRejected ? "yes" : "no",
              sitStartRejected ? "yes" : "no", poseInterruptedDance ? "yes" : "no", driveModeInterruptedDance ? "yes" : "no", resetInterruptedDance ? "yes" : "no",
              passed ? "PASS" : "FAIL");
  return passed;
}

bool near(double actual, double expected) { return std::abs(actual - expected) <= 1e-6; }

// Given any terrain scene built from the shared robot include, then the
// hexapod keeps its named joints and actuators, fixed timestep, spawn pose,
// and contact masks.
bool scenarioTerrainMorphology(const std::string& modelPath, uint64_t /*seed*/) {
  World world(modelPath);
  const mjModel& model = world.model();
  const mjData& data = world.data();

  const int trunkBody = mj_name2id(&model, mjOBJ_BODY, "trunk");
  const int floorGeometry = mj_name2id(&model, mjOBJ_GEOM, "floor");
  if (trunkBody < 0 || floorGeometry < 0) {
    std::printf("terrain-morphology: FAIL - trunk or floor missing from %s\n", modelPath.c_str());
    return false;
  }

  bool passed = model.nu == 18 && model.njnt == 19 && world.timestep() == 0.002;
  passed = passed && model.geom_contype[floorGeometry] == 1 && model.geom_conaffinity[floorGeometry] == 2;
  passed = passed && near(data.xpos[3 * trunkBody], 0.0) && near(data.xpos[3 * trunkBody + 1], 0.0) && near(data.xpos[3 * trunkBody + 2], 0.30);
  passed = passed && near(data.xquat[4 * trunkBody], 1.0) && near(data.xquat[4 * trunkBody + 1], 0.0) && near(data.xquat[4 * trunkBody + 2], 0.0) &&
           near(data.xquat[4 * trunkBody + 3], 0.0);

  constexpr std::array<const char*, 3> jointNames{"coxa", "femur", "tibia"};
  for (int leg = 0; leg < 6; ++leg) {
    for (const char* jointName : jointNames) {
      const std::string qualifiedName = "leg" + std::to_string(leg) + "_" + jointName;
      passed = passed && mj_name2id(&model, mjOBJ_JOINT, qualifiedName.c_str()) >= 0;
      passed = passed && mj_name2id(&model, mjOBJ_ACTUATOR, qualifiedName.c_str()) >= 0;
    }

    const std::string footName = "leg" + std::to_string(leg) + "_foot";
    const int footGeometry = mj_name2id(&model, mjOBJ_GEOM, footName.c_str());
    passed = passed && footGeometry >= 0;
    if (footGeometry >= 0)
      passed = passed && model.geom_contype[footGeometry] == 2 && model.geom_conaffinity[footGeometry] == 1;
  }

  std::printf("terrain-morphology: given %s, then 18 named actuator/joint chains, timestep %.3f, spawn/contact preservation: %s\n", modelPath.c_str(), world.timestep(),
              passed ? "PASS" : "FAIL");
  return passed;
}

// Given the ramp scene, then its visible amber box starts at x=0.8 m, rises
// at 20 degrees, spans a 2.0 m horizontal run, and uses terrain contact masks.
bool scenarioTerrainRamp(const std::string& modelPath, uint64_t /*seed*/) {
  World world(modelPath);
  const mjModel& model = world.model();
  const int rampBody = mj_name2id(&model, mjOBJ_BODY, "ramp");
  const int rampGeometry = mj_name2id(&model, mjOBJ_GEOM, "ramp_geom");
  const int rampMaterial = mj_name2id(&model, mjOBJ_MATERIAL, "ramp_mat");
  if (rampBody < 0 || rampGeometry < 0 || rampMaterial < 0) {
    std::printf("terrain-ramp: FAIL - ramp body, geometry, or material missing\n");
    return false;
  }

  bool passed = model.geom_type[rampGeometry] == mjGEOM_BOX;
  passed = passed && near(model.body_pos[3 * rampBody], 0.8) && near(model.body_pos[3 * rampBody + 1], 0.0) && near(model.body_pos[3 * rampBody + 2], 0.0);
  passed = passed && near(model.body_quat[4 * rampBody], 0.984807753012208) && near(model.body_quat[4 * rampBody + 1], 0.0) &&
           near(model.body_quat[4 * rampBody + 2], -0.173648177666930) && near(model.body_quat[4 * rampBody + 3], 0.0);
  passed = passed && near(model.geom_pos[3 * rampGeometry], 1.064178) && near(model.geom_pos[3 * rampGeometry + 1], 0.0) && near(model.geom_pos[3 * rampGeometry + 2], -0.025);
  passed = passed && near(model.geom_size[3 * rampGeometry], 1.064178) && near(model.geom_size[3 * rampGeometry + 1], 0.75) && near(model.geom_size[3 * rampGeometry + 2], 0.025);
  passed = passed && model.geom_contype[rampGeometry] == 1 && model.geom_conaffinity[rampGeometry] == 2;
  passed = passed && near(model.mat_rgba[4 * rampMaterial], 0.95) && near(model.mat_rgba[4 * rampMaterial + 1], 0.55) && near(model.mat_rgba[4 * rampMaterial + 2], 0.10) &&
           near(model.mat_rgba[4 * rampMaterial + 3], 1.0);

  std::printf("terrain-ramp: given the ramp scene, then 20-degree amber geometry at x=0.8 m with terrain contacts: %s\n", passed ? "PASS" : "FAIL");
  return passed;
}

// Given the staircase scene, then its visible blue steps have 0.4 m treads,
// 0.10 m rises, and terrain contact masks.
bool scenarioTerrainStaircase(const std::string& modelPath, uint64_t /*seed*/) {
  World world(modelPath);
  const mjModel& model = world.model();
  const int staircaseMaterial = mj_name2id(&model, mjOBJ_MATERIAL, "staircase_mat");
  if (staircaseMaterial < 0) {
    std::printf("terrain-staircase: FAIL - staircase material missing\n");
    return false;
  }

  bool passed = near(model.mat_rgba[4 * staircaseMaterial], 0.20) && near(model.mat_rgba[4 * staircaseMaterial + 1], 0.55) &&
                near(model.mat_rgba[4 * staircaseMaterial + 2], 0.85) && near(model.mat_rgba[4 * staircaseMaterial + 3], 1.0);
  constexpr std::array<double, 2> centerX{1.0, 1.4};
  constexpr std::array<double, 2> halfHeight{0.05, 0.10};
  constexpr std::array<const char*, 2> stepNames{"step1", "step2"};

  for (int step = 0; step < 2; ++step) {
    const int geometry = mj_name2id(&model, mjOBJ_GEOM, stepNames[step]);
    passed = passed && geometry >= 0;
    if (geometry < 0)
      continue;

    passed = passed && model.geom_type[geometry] == mjGEOM_BOX;
    passed = passed && near(model.geom_pos[3 * geometry], centerX[step]) && near(model.geom_pos[3 * geometry + 1], 0.0) && near(model.geom_pos[3 * geometry + 2], halfHeight[step]);
    passed = passed && near(model.geom_size[3 * geometry], 0.2) && near(model.geom_size[3 * geometry + 1], 0.75) && near(model.geom_size[3 * geometry + 2], halfHeight[step]);
    passed = passed && model.geom_contype[geometry] == 1 && model.geom_conaffinity[geometry] == 2;
  }

  std::printf("terrain-staircase: given the staircase scene, then two blue 0.4 m treads with 0.10 m rises and terrain contacts: %s\n", passed ? "PASS" : "FAIL");
  return passed;
}

// Given any terrain scene at its flat spawn, then the hexapod completes a
// short stand-up and holds tight joint tracking for one further second.
bool scenarioTerrainStand(const std::string& modelPath, uint64_t /*seed*/) {
  World world(modelPath);
  Control control(world);
  control.holdStandPose();

  constexpr int standUpSteps = 2000;
  constexpr int holdSteps = 500;
  for (int step = 0; step < standUpSteps; ++step)
    world.step();

  double worstTrackingError = 0.0;
  double lowestTrunkHeight = 2.0;
  for (int step = 0; step < holdSteps; ++step) {
    world.step();
    worstTrackingError = std::max(worstTrackingError, world.maxJointTrackingError());
    lowestTrunkHeight = std::min(lowestTrunkHeight, world.trunkHeight());
  }

  const bool passed = worstTrackingError < 0.05 && lowestTrunkHeight >= 0.10;
  std::printf("terrain-stand: given %s at flat spawn, then 1.0 s settled stand has tracking %.3f rad (need < 0.050), lowest trunk %.3f m (need >= 0.100): %s\n", modelPath.c_str(),
              worstTrackingError, lowestTrunkHeight, passed ? "PASS" : "FAIL");
  return passed;
}

struct LevelRampResult {
  double finalForwardPosition = 0.0;
  double maximumAbsolutePitch = 0.0;
  double lowestTrunkHeight = 2.0;
  bool actuatorTargetsWithinLimits = true;
};

bool commandedTargetsAreWithinModelLimits(const World& world) {
  const mjModel& model = world.model();
  for (int actuator = 0; actuator < model.nu; ++actuator) {
    const double target = world.data().ctrl[actuator];
    if (model.actuator_ctrllimited[actuator]) {
      const double minimum = model.actuator_ctrlrange[2 * actuator];
      const double maximum = model.actuator_ctrlrange[2 * actuator + 1];
      if (target < minimum || target > maximum)
        return false;
    }

    const int joint = model.actuator_trnid[2 * actuator];
    if (model.jnt_limited[joint]) {
      const double minimum = model.jnt_range[2 * joint];
      const double maximum = model.jnt_range[2 * joint + 1];
      if (target < minimum || target > maximum)
        return false;
    }
  }
  return true;
}

LevelRampResult runLevelRampAttempt(const std::string& modelPath, double levelingStrength) {
  World world(modelPath);
  Control control(world);
  applySliderEvent(control, {0, InputEvent::Type::Slider, "levelingStrength " + std::to_string(levelingStrength)});
  control.holdStandPose();

  constexpr int standUpSteps = 2000;
  for (int step = 0; step < standUpSteps; ++step)
    world.step();

  control.startWalking();
  TeleopHeldKeys heldKeys;
  applyTeleopEvent(control, heldKeys, {world.stepIndex(), InputEvent::Type::DriveMode, "manual"});
  applyTeleopEvent(control, heldKeys, {world.stepIndex(), InputEvent::Type::Key, "w press"});

  LevelRampResult result;
  const auto advance = [&](int stepCount, bool measureSettledPitch) {
    for (int step = 0; step < stepCount; ++step) {
      control.update();
      result.actuatorTargetsWithinLimits = result.actuatorTargetsWithinLimits && commandedTargetsAreWithinModelLimits(world);
      world.step();
      result.lowestTrunkHeight = std::min(result.lowestTrunkHeight, world.trunkHeight());
      if (measureSettledPitch)
        result.maximumAbsolutePitch = std::max(result.maximumAbsolutePitch, std::abs(world.trunkPitch()));
    }
  };

  constexpr int approachSteps = 4000;
  advance(approachSteps, false);

  applyTeleopEvent(control, heldKeys, {world.stepIndex(), InputEvent::Type::Key, "w release"});
  control.holdStandPose();

  constexpr int settlingSteps = 2000;
  advance(settlingSteps, false);

  constexpr int measurementSteps = 500;
  advance(measurementSteps, true);
  result.finalForwardPosition = world.traveledDistance();
  return result;
}

// Given the same scripted manual drive partway onto the 20-degree ramp followed
// by a static stand, then leveling keeps the settled trunk within 10 degrees,
// while the disabled baseline demonstrates the uncorrected ramp pitch. The
// 0.8 m lower edge and 1.4 m lower-region boundary come from ramp.xml; the
// 0.10 m fall threshold is the existing stand gate's geometric band.
bool scenarioLevelRamp(const std::string& modelPath, uint64_t /*seed*/) {
  const LevelRampResult leveled = runLevelRampAttempt(modelPath, 1.0);
  const LevelRampResult disabled = runLevelRampAttempt(modelPath, 0.0);

  constexpr double rampLowerEdge = 0.8;
  constexpr double rampLowerRegionEnd = 1.4;
  constexpr double maximumLeveledPitch = 10.0 * std::numbers::pi / 180.0;
  constexpr double minimumTrunkHeight = 0.10;

  const bool leveledReachedRamp = leveled.finalForwardPosition > rampLowerEdge && leveled.finalForwardPosition < rampLowerRegionEnd;
  const bool disabledReachedRamp = disabled.finalForwardPosition > rampLowerEdge && disabled.finalForwardPosition < rampLowerRegionEnd;
  const bool passed = leveledReachedRamp && disabledReachedRamp && leveled.maximumAbsolutePitch < maximumLeveledPitch && disabled.maximumAbsolutePitch >= maximumLeveledPitch &&
                      leveled.lowestTrunkHeight >= minimumTrunkHeight && leveled.actuatorTargetsWithinLimits && disabled.actuatorTargetsWithinLimits;

  std::printf("level-ramp: given identical scripted drives partway onto the 20-degree ramp followed by static stands, then "
              "leveled/disabled x %.3f/%.3f m (need 0.800 < x < 1.400), settled |pitch| %.2f/%.2f deg "
              "(need < 10.00 / >= 10.00), lowest leveled trunk %.3f m (need >= 0.100), targets within limits %s/%s: %s\n",
              leveled.finalForwardPosition, disabled.finalForwardPosition, leveled.maximumAbsolutePitch * 180.0 / std::numbers::pi,
              disabled.maximumAbsolutePitch * 180.0 / std::numbers::pi, leveled.lowestTrunkHeight, leveled.actuatorTargetsWithinLimits ? "yes" : "no",
              disabled.actuatorTargetsWithinLimits ? "yes" : "no", passed ? "PASS" : "FAIL");
  return passed;
}

class FingerprintFixture {
public:
  explicit FingerprintFixture(const std::string& scenarioName) {
    const auto uniqueSuffix = std::chrono::steady_clock::now().time_since_epoch().count();
    directory_ = std::filesystem::temp_directory_path() / ("hexapods-" + scenarioName + "-" + std::to_string(uniqueSuffix));
    std::filesystem::create_directories(directory_ / "models");

    constexpr std::array<const char*, 7> modelFiles{
        "hexapod.xml", "flat_ground.xml", "hexapod_robot.xml", "trunk.obj", "femur.obj", "tibia.obj", "foot.obj",
    };
    for (const char* filename : modelFiles)
      std::filesystem::copy_file(std::filesystem::path("models") / filename, directory_ / "models" / filename);
  }

  ~FingerprintFixture() {
    std::error_code error;
    std::filesystem::remove_all(directory_, error);
  }

  FingerprintFixture(const FingerprintFixture&) = delete;
  FingerprintFixture& operator=(const FingerprintFixture&) = delete;

  std::string modelPath() const { return (directory_ / "models" / "hexapod.xml").string(); }
  std::filesystem::path includedXml() const { return directory_ / "models" / "hexapod_robot.xml"; }
  std::filesystem::path trunkMesh() const { return directory_ / "models" / "trunk.obj"; }
  std::filesystem::path footMesh() const { return directory_ / "models" / "foot.obj"; }
  std::filesystem::path journalPath(const std::string& name) const { return directory_ / (name + ".journal"); }

  void appendText(const std::filesystem::path& path, const std::string& text) const {
    std::ofstream output(path, std::ios::app | std::ios::binary);
    if (!output)
      throw std::runtime_error("test fixture cannot append to '" + path.string() + "'");
    output << text;
  }

private:
  std::filesystem::path directory_;
};

uint64_t readJournalFingerprint(const std::filesystem::path& journalPath) {
  std::ifstream input(journalPath);
  if (!input)
    throw std::runtime_error("test cannot read journal '" + journalPath.string() + "'");

  std::string line;
  std::getline(input, line);
  std::getline(input, line);
  std::istringstream modelLine(line);
  std::string label;
  std::string recordedModelPath;
  std::string hexadecimalFingerprint;
  modelLine >> label >> recordedModelPath >> hexadecimalFingerprint;
  if (label != "model" || hexadecimalFingerprint.empty())
    throw std::runtime_error("test found malformed model line in '" + journalPath.string() + "'");
  return std::stoull(hexadecimalFingerprint, nullptr, 16);
}

uint64_t recordFingerprint(const std::string& modelPath, const std::vector<std::string>& dependencies, const std::filesystem::path& journalPath) {
  Journal journal;
  journal.open(journalPath.string(), modelPath, dependencies, 0.002, 0);
  journal.close();
  return readJournalFingerprint(journalPath);
}

// Given a change inside an included MJCF file while the root XML stays
// unchanged, then the journal's model fingerprint changes.
bool scenarioFingerprintInclude(const std::string& /*modelPath*/, uint64_t /*seed*/) {
  FingerprintFixture fixture("fingerprint-include");
  const std::string modelPath = fixture.modelPath();
  const uint64_t baselineFingerprint = recordFingerprint(modelPath, Terrain(modelPath).dependencies(), fixture.journalPath("baseline"));

  fixture.appendText(fixture.includedXml(), "\n<!-- included XML fingerprint change -->\n");
  const uint64_t changedFingerprint = recordFingerprint(modelPath, Terrain(modelPath).dependencies(), fixture.journalPath("changed"));

  const bool passed = baselineFingerprint != changedFingerprint;
  std::printf("fingerprint-include: given an included XML edit with unchanged root XML, then fingerprint %016llx -> %016llx: %s\n",
              static_cast<unsigned long long>(baselineFingerprint), static_cast<unsigned long long>(changedFingerprint), passed ? "PASS" : "FAIL");
  return passed;
}

// Given a change inside a referenced mesh while every XML file stays
// unchanged, then the journal's model fingerprint changes.
bool scenarioFingerprintAsset(const std::string& /*modelPath*/, uint64_t /*seed*/) {
  FingerprintFixture fixture("fingerprint-asset");
  const std::string modelPath = fixture.modelPath();
  const uint64_t baselineFingerprint = recordFingerprint(modelPath, Terrain(modelPath).dependencies(), fixture.journalPath("baseline"));

  fixture.appendText(fixture.trunkMesh(), "\n# mesh fingerprint change\n");
  const uint64_t changedFingerprint = recordFingerprint(modelPath, Terrain(modelPath).dependencies(), fixture.journalPath("changed"));

  const bool passed = baselineFingerprint != changedFingerprint;
  std::printf("fingerprint-asset: given a referenced mesh edit with unchanged XML, then fingerprint %016llx -> %016llx: %s\n", static_cast<unsigned long long>(baselineFingerprint),
              static_cast<unsigned long long>(changedFingerprint), passed ? "PASS" : "FAIL");
  return passed;
}

// Given MuJoCo's dependencies supplied in a different order, then the journal
// writes the same fingerprint because model identity is order-independent.
bool scenarioFingerprintOrder(const std::string& /*modelPath*/, uint64_t /*seed*/) {
  FingerprintFixture fixture("fingerprint-order");
  const std::string modelPath = fixture.modelPath();
  Terrain terrain(modelPath);
  std::vector<std::string> reversedDependencies = terrain.dependencies();
  std::reverse(reversedDependencies.begin(), reversedDependencies.end());

  const uint64_t orderedFingerprint = recordFingerprint(modelPath, terrain.dependencies(), fixture.journalPath("ordered"));
  const uint64_t reversedFingerprint = recordFingerprint(modelPath, reversedDependencies, fixture.journalPath("reversed"));
  const bool passed = terrain.dependencies().size() == 7 && orderedFingerprint == reversedFingerprint;

  std::printf("fingerprint-order: given seven dependencies reversed, then identical fingerprint %016llx: %s\n", static_cast<unsigned long long>(orderedFingerprint),
              passed ? "PASS" : "FAIL");
  return passed;
}

// Given two identical model trees at different absolute paths, then their
// fingerprints match because checkout location is not model identity.
bool scenarioFingerprintRelocation(const std::string& /*modelPath*/, uint64_t /*seed*/) {
  FingerprintFixture firstFixture("fingerprint-relocation-first");
  FingerprintFixture secondFixture("fingerprint-relocation-second");
  const std::string firstModelPath = firstFixture.modelPath();
  const std::string secondModelPath = secondFixture.modelPath();

  const uint64_t firstFingerprint = recordFingerprint(firstModelPath, Terrain(firstModelPath).dependencies(), firstFixture.journalPath("journal"));
  const uint64_t secondFingerprint = recordFingerprint(secondModelPath, Terrain(secondModelPath).dependencies(), secondFixture.journalPath("journal"));
  const bool passed = firstFingerprint == secondFingerprint;

  std::printf("fingerprint-relocation: given identical model trees at different absolute paths, then identical fingerprint %016llx: %s\n",
              static_cast<unsigned long long>(firstFingerprint), passed ? "PASS" : "FAIL");
  return passed;
}

// Given a referenced asset that disappears after dependency discovery, then
// journal creation reports the unreadable dependency instead of hashing a
// partial model identity.
bool scenarioFingerprintMissingAsset(const std::string& /*modelPath*/, uint64_t /*seed*/) {
  FingerprintFixture fixture("fingerprint-missing-asset");
  const std::string modelPath = fixture.modelPath();
  Terrain terrain(modelPath);
  const std::vector<std::string> dependencies = terrain.dependencies();
  std::filesystem::remove(fixture.footMesh());

  bool rejectedMissingAsset = false;
  try {
    recordFingerprint(modelPath, dependencies, fixture.journalPath("missing"));
  } catch (const std::runtime_error&) {
    rejectedMissingAsset = true;
  }

  std::printf("fingerprint-missing-asset: given a referenced asset removed after discovery, then journal rejects missing dependency: %s\n", rejectedMissingAsset ? "PASS" : "FAIL");
  return rejectedMissingAsset;
}

struct TerrainSwitchFixture {
  World world;
  Control control;
  Clock clock;
  Journal journal;
  TerrainSwitch terrainSwitch;

  explicit TerrainSwitchFixture(const std::string& modelPath) : world(modelPath), control(world), clock(world.timestep()), terrainSwitch(world, control, clock, journal) {
    control.startWalking();
  }
};

void advanceTerrainSession(TerrainSwitchFixture& session, int stepCount) {
  for (int step = 0; step < stepCount; ++step) {
    session.control.update();
    session.world.step();
  }
}

bool appliedForcesAreZero(const World& world) {
  for (int bodyId = 0; bodyId < world.model().nbody; ++bodyId) {
    for (int component = 0; component < kSpatialForceDimensions; ++component) {
      if (world.data().xfrc_applied[kSpatialForceDimensions * bodyId + component] != 0.0)
        return false;
    }
  }
  return true;
}

void applyTrunkPerturbation(World& world) {
  const int trunkBodyId = mj_name2id(&world.model(), mjOBJ_BODY, "trunk");
  if (trunkBodyId < 0)
    throw std::runtime_error("terrain-switch test requires a trunk");

  mjvPerturb perturbation{};
  mjv_defaultPerturb(&perturbation);
  perturbation.select = trunkBodyId;
  perturbation.active = mjPERT_TRANSLATE;
  perturbation.localmass = world.model().body_mass[trunkBodyId];
  for (int axis = 0; axis < kSpatialDimensions; ++axis)
    perturbation.refselpos[axis] = world.data().xpos[kSpatialDimensions * trunkBodyId + axis];
  world.applyPertubationForce(perturbation);
}

// Given a dirty walking epoch followed by repeated terrain selections, then
// every selected scene starts cleanly and behaves exactly like a fresh scene.
bool scenarioTerrainSwitch(const std::string& /*modelPath*/, uint64_t /*seed*/) {
  TerrainSwitchFixture actual("models/hexapod.xml");
  actual.control.gaitParameters().frequency = 2.4;
  actual.control.gaitParameters().stride = 0.14;
  advanceTerrainSession(actual, 200);
  actual.control.useManualDriveMode();

  constexpr std::array<const char*, 4> terrainSequence{
      "models/ramp.xml",
      "models/staircase.xml",
      "models/hexapod.xml",
      "models/ramp.xml",
  };

  for (const char* terrainPath : terrainSequence) {
    applyTrunkPerturbation(actual.world);
    if (appliedForcesAreZero(actual.world)) {
      std::printf("terrain-switch: FAIL - could not create a dirty pre-switch epoch for %s\n", terrainPath);
      return false;
    }

    actual.terrainSwitch.select(terrainPath);
    TerrainSwitchFixture expected(terrainPath);
    expected.control.useManualDriveMode();

    const bool cleanInitialState = actual.world.stepIndex() == 0 && actual.world.terrain().modelPath() == terrainPath && near(actual.world.traveledDistance(), 0.0) &&
                                   appliedForcesAreZero(actual.world) &&
                                   verification::hashState(actual.world.model(), actual.world.data()) == verification::hashState(expected.world.model(), expected.world.data());
    if (!cleanInitialState) {
      std::printf("terrain-switch: FAIL - %s did not start with fresh model, epoch, distance, forces, and dynamics\n", terrainPath);
      return false;
    }

    constexpr int epochSteps = 100;
    for (int step = 0; step < epochSteps; ++step) {
      advanceTerrainSession(actual, 1);
      advanceTerrainSession(expected, 1);
      if (verification::hashState(actual.world.model(), actual.world.data()) != verification::hashState(expected.world.model(), expected.world.data())) {
        std::printf("terrain-switch: FAIL - %s diverged from its fresh-scene trajectory at epoch step %d\n", terrainPath, step + 1);
        return false;
      }
    }

    actual.control.gaitParameters().frequency = 2.7;
    actual.control.gaitParameters().stride = 0.15;
  }

  std::printf(
      "terrain-switch: given dirty epochs and flat -> ramp -> stairs -> flat -> ramp selections, then every 100-step epoch is clean and bit-identical to a fresh scene: PASS\n");
  return true;
}

// Given the already-active terrain selected after physics has advanced, then
// the selection is a no-op and preserves the current epoch exactly.
bool scenarioTerrainSwitchNoOp(const std::string& /*modelPath*/, uint64_t /*seed*/) {
  TerrainSwitchFixture session("models/hexapod.xml");
  advanceTerrainSession(session, 25);

  const uint64_t previousStepIndex = session.world.stepIndex();
  const uint64_t previousStateHash = verification::hashState(session.world.model(), session.world.data());
  session.terrainSwitch.select("models/hexapod.xml");

  const bool passed = session.world.stepIndex() == previousStepIndex && session.world.terrain().modelPath() == "models/hexapod.xml" &&
                      verification::hashState(session.world.model(), session.world.data()) == previousStateHash;
  std::printf("terrain-switch-no-op: given the active terrain selected at step %llu, then model, state, and epoch remain unchanged: %s\n",
              static_cast<unsigned long long>(previousStepIndex), passed ? "PASS" : "FAIL");
  return passed;
}

void renameRootLegInModel(const std::filesystem::path& modelPath) {
  std::ifstream input(modelPath);
  if (!input)
    throw std::runtime_error("terrain-switch rollback fixture cannot read included XML");

  const std::string modelContents((std::istreambuf_iterator<char>(input)), std::istreambuf_iterator<char>());
  input.close();

  const std::string rootLegDeclaration = "<body name=\"leg0\"";
  const size_t rootLegPosition = modelContents.find(rootLegDeclaration);
  if (rootLegPosition == std::string::npos)
    throw std::runtime_error("terrain-switch rollback fixture cannot find root leg");

  std::string invalidModelContents = modelContents;
  invalidModelContents.replace(rootLegPosition, rootLegDeclaration.size(), "<body name=\"missing_leg0\"");
  std::ofstream output(modelPath, std::ios::trunc);
  if (!output)
    throw std::runtime_error("terrain-switch rollback fixture cannot rewrite included XML");
  output << invalidModelContents;
}

void renamePositionActuatorInModel(const std::filesystem::path& modelPath, const std::string& actuatorName) {
  std::ifstream input(modelPath);
  if (!input)
    throw std::runtime_error("terrain-switch rollback fixture cannot read included XML");

  const std::string modelContents((std::istreambuf_iterator<char>(input)), std::istreambuf_iterator<char>());
  input.close();

  const std::string actuatorDeclaration = "<position name=\"" + actuatorName + "\"";
  const size_t actuatorPosition = modelContents.find(actuatorDeclaration);
  if (actuatorPosition == std::string::npos)
    throw std::runtime_error("terrain-switch rollback fixture cannot find actuator '" + actuatorName + "'");

  const std::string replacementDeclaration = "<position name=\"missing_" + actuatorName + "\"";
  std::string invalidModelContents = modelContents;
  invalidModelContents.replace(actuatorPosition, actuatorDeclaration.size(), replacementDeclaration);
  std::ofstream output(modelPath, std::ios::trunc);
  if (!output)
    throw std::runtime_error("terrain-switch rollback fixture cannot rewrite included XML");
  output << invalidModelContents;
}

// Given loadable scenes whose coxa or femur actuator was renamed away from the
// leg%d_<joint> contract, then each selection is rejected before changing the
// active model, dynamics, or epoch.
bool scenarioTerrainSwitchRollbackActuator(const std::string& /*modelPath*/, uint64_t /*seed*/) {
  TerrainSwitchFixture session("models/hexapod.xml");
  advanceTerrainSession(session, 25);
  const uint64_t previousStepIndex = session.world.stepIndex();
  const uint64_t previousStateHash = verification::hashState(session.world.model(), session.world.data());

  constexpr std::array<const char*, 2> renamedActuators{"leg0_coxa", "leg0_femur"};
  for (const char* actuatorName : renamedActuators) {
    FingerprintFixture invalidModel("terrain-switch-rollback-actuator");
    renamePositionActuatorInModel(invalidModel.includedXml(), actuatorName);

    bool rejectedInvalidModel = false;
    try {
      session.terrainSwitch.select(invalidModel.modelPath());
    } catch (const std::runtime_error&) {
      rejectedInvalidModel = true;
    }
    if (!rejectedInvalidModel) {
      std::printf("terrain-switch-rollback-actuator: FAIL - model with renamed actuator '%s' was accepted\n", actuatorName);
      return false;
    }
  }

  const bool activeEpochPreserved = session.world.stepIndex() == previousStepIndex && session.world.terrain().modelPath() == "models/hexapod.xml" &&
                                    verification::hashState(session.world.model(), session.world.data()) == previousStateHash;
  const bool passed = activeEpochPreserved;
  std::printf("terrain-switch-rollback-actuator: given loadable models missing the leg0 coxa or femur actuator, then both selections are rejected and the active "
              "epoch is preserved: %s\n",
              passed ? "PASS" : "FAIL");
  return passed;
}

// Given a loadable scene missing a required leg, then selection is rejected
// before changing the active model, dynamics, or epoch.
bool scenarioTerrainSwitchRollback(const std::string& /*modelPath*/, uint64_t /*seed*/) {
  FingerprintFixture invalidModel("terrain-switch-rollback");
  renameRootLegInModel(invalidModel.includedXml());

  TerrainSwitchFixture session("models/hexapod.xml");
  advanceTerrainSession(session, 25);
  const uint64_t previousStepIndex = session.world.stepIndex();
  const uint64_t previousStateHash = verification::hashState(session.world.model(), session.world.data());

  bool rejectedInvalidModel = false;
  try {
    session.terrainSwitch.select(invalidModel.modelPath());
  } catch (const std::runtime_error&) {
    rejectedInvalidModel = true;
  }

  const bool activeEpochPreserved = session.world.stepIndex() == previousStepIndex && session.world.terrain().modelPath() == "models/hexapod.xml" &&
                                    verification::hashState(session.world.model(), session.world.data()) == previousStateHash;
  const bool passed = rejectedInvalidModel && activeEpochPreserved;
  std::printf("terrain-switch-rollback: given a loadable model missing leg0, then selection is rejected and the active epoch is preserved: %s\n", passed ? "PASS" : "FAIL");
  return passed;
}

// Given a ramp selection with journaling enabled, then the event log contains
// the explicit terrain type, selected model, and independently known identity.
bool scenarioTerrainSwitchJournal(const std::string& /*modelPath*/, uint64_t /*seed*/) {
  FingerprintFixture files("terrain-switch-journal");
  TerrainSwitchFixture session("models/hexapod.xml");
  const std::filesystem::path journalPath = files.journalPath("terrain-events");
  session.journal.open(journalPath.string(), session.world.terrain().modelPath(), session.world.terrain().dependencies(), session.world.timestep(), 0);
  session.terrainSwitch.select("models/ramp.xml");
  session.journal.close();

  // Independently calculated FNV-1a identity of the current ramp scene's
  // sorted MJCF and mesh dependencies.
  const std::string expectedEvent = "0 terrain-selection models/ramp.xml 9896d22f27260ecb";
  std::ifstream input(journalPath);
  bool foundExpectedEvent = false;
  for (std::string line; std::getline(input, line);)
    foundExpectedEvent = foundExpectedEvent || line == expectedEvent;

  std::printf("terrain-switch-journal: given a ramp selection, then the journal contains '%s': %s\n", expectedEvent.c_str(), foundExpectedEvent ? "PASS" : "FAIL");
  return foundExpectedEvent;
}

// Given every event kind appended to a journal, then the event log uses full
// readable type names rather than numeric or single-character encodings.
bool scenarioJournalEventTypes(const std::string& /*modelPath*/, uint64_t /*seed*/) {
  FingerprintFixture files("journal-event-types");
  const std::string modelPath = files.modelPath();
  Terrain terrain(modelPath);
  const std::filesystem::path journalPath = files.journalPath("event-types");

  Journal journal;
  journal.open(journalPath.string(), modelPath, terrain.dependencies(), 0.002, 0);
  const std::array<InputEvent, 10> events{{
      {0, InputEvent::Type::Key, "payload"},
      {1, InputEvent::Type::Reset, "payload"},
      {2, InputEvent::Type::Perturb, "payload"},
      {3, InputEvent::Type::Slider, "payload"},
      {4, InputEvent::Type::Toggle, "payload"},
      {5, InputEvent::Type::Gait, "payload"},
      {6, InputEvent::Type::Pose, "payload"},
      {7, InputEvent::Type::DriveMode, "payload"},
      {8, InputEvent::Type::Dance, "payload"},
      {9, InputEvent::Type::TerrainSelection, "payload"},
  }};
  for (const InputEvent& event : events)
    journal.append(event);
  journal.close();

  constexpr std::array<const char*, 10> expectedLines{
      "0 key payload",  "1 reset payload", "2 perturb payload",    "3 slider payload", "4 toggle payload",
      "5 gait payload", "6 pose payload",  "7 drive-mode payload", "8 dance payload",  "9 terrain-selection payload",
  };

  std::ifstream input(journalPath);
  for (int headerLine = 0; headerLine < 4; ++headerLine) {
    std::string ignoredLine;
    std::getline(input, ignoredLine);
  }

  bool passed = true;
  for (const char* expectedLine : expectedLines) {
    std::string actualLine;
    passed = passed && static_cast<bool>(std::getline(input, actualLine)) && actualLine == expectedLine;
  }

  std::printf("journal-event-types: given all ten event kinds, then every journal entry uses its explicit readable type name: %s\n", passed ? "PASS" : "FAIL");
  return passed;
}

// ---------------------------------------------------------------------------
// Contact measurement semantics (issue #37).
//
// Vocabulary, defined once and shared by the contact gates:
// - Touchdown: first contact step of a debounced episode.
// - Liftoff: first step after the episode's last contact step.
// - Chatter gap: contact dropout no longer than the solver's own relaxation
//   time. MuJoCo's default contact solref time constant is 0.02 s (verified
//   in engine_init.c: mj_defaultSolRefImp), which is 10 steps at dt 0.002.
//   Dropouts within that window are compliance oscillation, not liftoff,
//   and merge into one episode. The window is read from the model's geom
//   solref, not tuned to measurements.
// - Sustained support: a debounced episode with at least one chatter window
//   of actual contact steps — support that outlives the solver transient.
// - Slip speed: tangential foot-tip travel accumulated only between
//   consecutive contact steps, divided by contact time. Airborne motion
//   across merged gaps is never slip. Time-normalized; no fixed displacement
//   budget over arbitrary durations.
// - Penetration: most negative contact.dist in the episode (MuJoCo: dist
//   negative = penetration).
// - Complete tunneling: the tip passes below the terrain surface and stays
//   unsupported for a full chatter window, having had contact or been above
//   the surface shortly before. Mere penetration keeps contact and never
//   flags; a brief unsupported dip shorter than the window never flags.
// ---------------------------------------------------------------------------

struct ContactEpisode {
  int touchdownStep = 0;
  int liftoffStep = 0;
  int contactSteps = 0;
  double tangentialTravel = 0.0;
  double worstPenetration = 0.0;
};

class LegContactTracker {
public:
  void update(int step, const FootObservation& foot, const std::optional<TerrainObservation>& terrain, double timestep, int chatterSteps) {
    const bool contactPresent = !foot.terrainContacts.empty();
    double tipHeight = 1.0; // above surface when no terrain query resolves
    if (terrain) {
      tipHeight = 0.0;
      for (int axis = 0; axis < kSpatialDimensions; ++axis)
        tipHeight += (foot.tipPosition[axis] - terrain->position[axis]) * terrain->normal[axis];
      worstTipBelowTerrain = std::min(worstTipBelowTerrain, tipHeight);
    }

    if (!contactPresent && tipHeight < 0.0) {
      if (unsupportedBelowSteps == 0)
        passageStartStep = step;
      ++unsupportedBelowSteps;
      const bool passageFollowsRecentSupport = passageStartStep - lastContactOrAboveStep <= chatterSteps;
      if (unsupportedBelowSteps >= chatterSteps && passageFollowsRecentSupport && !passageFlagged) {
        ++tunnelingFlags;
        passageFlagged = true;
      }
    } else {
      unsupportedBelowSteps = 0;
      passageFlagged = false;
    }
    if (contactPresent || tipHeight >= 0.0)
      lastContactOrAboveStep = step;

    double worstDist = 0.0;
    for (const TerrainContactObservation& contact : foot.terrainContacts)
      worstDist = std::min(worstDist, contact.signedDistance);

    if (contactPresent) {
      if (!episodeOpen) {
        episodeOpen = true;
        touchdownStep = step;
        episodeContactSteps = 0;
        episodeTangentialTravel = 0.0;
        episodeWorstPenetration = 0.0;
      } else if (previousStepContact && terrain) {
        double normalComponent = 0.0;
        std::array<double, kSpatialDimensions> tipDelta{};
        for (int axis = 0; axis < kSpatialDimensions; ++axis) {
          tipDelta[axis] = foot.tipPosition[axis] - lastContactTip[axis];
          normalComponent += tipDelta[axis] * terrain->normal[axis];
        }
        double tangentialSquared = 0.0;
        for (int axis = 0; axis < kSpatialDimensions; ++axis) {
          const double tangential = tipDelta[axis] - normalComponent * terrain->normal[axis];
          tangentialSquared += tangential * tangential;
        }
        const double tangentialDistance = std::sqrt(tangentialSquared);
        episodeTangentialTravel += tangentialDistance;
        worstInstantSlipSpeed = std::max(worstInstantSlipSpeed, tangentialDistance / timestep);
      }
      lastContactTip = foot.tipPosition;
      lastContactStep = step;
      ++episodeContactSteps;
      episodeWorstPenetration = std::min(episodeWorstPenetration, worstDist);
      gapSteps = 0;
    } else if (episodeOpen) {
      ++gapSteps;
      if (gapSteps > chatterSteps)
        closeEpisode();
    }
    previousStepContact = contactPresent;
  }

  void finish() {
    if (episodeOpen)
      closeEpisode();
  }

  std::vector<ContactEpisode> episodes;
  int tunnelingFlags = 0;
  double worstInstantSlipSpeed = 0.0;
  double worstTipBelowTerrain = 0.0;

private:
  void closeEpisode() {
    episodes.push_back({touchdownStep, lastContactStep + 1, episodeContactSteps, episodeTangentialTravel, episodeWorstPenetration});
    episodeOpen = false;
  }

  bool episodeOpen = false;
  bool previousStepContact = false;
  bool passageFlagged = false;
  int touchdownStep = 0;
  int lastContactStep = -1;
  int episodeContactSteps = 0;
  double episodeTangentialTravel = 0.0;
  double episodeWorstPenetration = 0.0;
  std::array<double, kSpatialDimensions> lastContactTip{};
  int gapSteps = 0;
  int unsupportedBelowSteps = 0;
  int passageStartStep = 0;
  int lastContactOrAboveStep = -1000000;
};

// The chatter window comes from the model's contact solver reference time
// constant, not from a tuned number: dropouts shorter than the solver's own
// relaxation time are compliance oscillation.
int contactChatterSteps(const mjModel& model, double timestep) {
  const int floorGeometry = mj_name2id(&model, mjOBJ_GEOM, "floor");
  const double relaxationSeconds = model.geom_solref[2 * floorGeometry];
  return static_cast<int>(std::ceil(relaxationSeconds / timestep));
}

// Ground truth for the observation contract: scan mjData's contacts directly.
// observeFoot must report exactly the solver-included contacts between the
// foot geom and group-0 terrain geoms, with MuJoCo's own dist/pos and the
// frame normal oriented from terrain toward the foot. Sabotage of any of
// those fields breaks the match.
bool footObservationMatchesRawContacts(const World& world, int legId, const FootObservation& observation) {
  const mjModel& model = world.model();
  const mjData& data = world.data();
  char footName[32];
  std::snprintf(footName, sizeof(footName), "leg%d_foot", legId);
  const int footGeometry = mj_name2id(&model, mjOBJ_GEOM, footName);
  char siteName[32];
  std::snprintf(siteName, sizeof(siteName), "leg%d_foot_tip", legId);
  const int footSite = mj_name2id(&model, mjOBJ_SITE, siteName);
  if (footGeometry < 0 || footSite < 0)
    return false;

  for (int axis = 0; axis < kSpatialDimensions; ++axis)
    if (observation.tipPosition[axis] != data.site_xpos[kSpatialDimensions * footSite + axis])
      return false;

  std::vector<const mjContact*> expectedContacts;
  for (int contactIndex = 0; contactIndex < data.ncon; ++contactIndex) {
    const mjContact& contact = data.contact[contactIndex];
    if (contact.exclude != 0)
      continue;
    if (contact.geom[0] != footGeometry && contact.geom[1] != footGeometry)
      continue;
    const int otherGeometry = contact.geom[0] == footGeometry ? contact.geom[1] : contact.geom[0];
    if (otherGeometry < 0 || model.geom_group[otherGeometry] != 0)
      continue;
    expectedContacts.push_back(&contact);
  }
  if (observation.terrainContacts.size() != expectedContacts.size())
    return false;

  for (const mjContact* contact : expectedContacts) {
    const int otherGeometry = contact->geom[0] == footGeometry ? contact->geom[1] : contact->geom[0];
    const double normalSign = contact->geom[0] == footGeometry ? -1.0 : 1.0;
    bool matched = false;
    for (const TerrainContactObservation& reported : observation.terrainContacts) {
      if (reported.geometryId != otherGeometry || reported.signedDistance != contact->dist)
        continue;
      bool positionMatches = true;
      bool normalMatches = true;
      for (int axis = 0; axis < kSpatialDimensions; ++axis) {
        positionMatches = positionMatches && reported.position[axis] == contact->pos[axis];
        normalMatches = normalMatches && reported.normal[axis] == normalSign * contact->frame[axis];
      }
      if (positionMatches && normalMatches) {
        matched = true;
        break;
      }
    }
    if (!matched)
      return false;
  }
  return true;
}

// Every corruption of a live observation must be rejected by the contract
// check — the gate's internal sabotage leg.
bool allObservationCorruptionsRejected(const World& world, const FootObservation& live) {
  const auto rejects = [&](const FootObservation& corrupted) { return !footObservationMatchesRawContacts(world, 0, corrupted); };

  FootObservation flippedNormal = live;
  for (int axis = 0; axis < kSpatialDimensions; ++axis)
    flippedNormal.terrainContacts[0].normal[axis] = -flippedNormal.terrainContacts[0].normal[axis];
  FootObservation zeroedDistance = live;
  zeroedDistance.terrainContacts[0].signedDistance = 0.0;
  FootObservation droppedContact = live;
  droppedContact.terrainContacts.pop_back();
  FootObservation shiftedTip = live;
  shiftedTip.tipPosition[2] += 0.01;
  FootObservation extraContact = live;
  extraContact.terrainContacts.push_back({0, {}, {}, -0.001});

  return rejects(flippedNormal) && rejects(zeroedDistance) && rejects(droppedContact) && rejects(shiftedTip) && rejects(extraContact);
}

// At spawn every joint is zero, so the tip in mount frame is the sum of the
// MJCF chain offsets: femur body pos + tibia body pos + tip site pos. This
// expectation comes from model geometry only — no controller constants.
bool spawnTipsMatchMjcfGeometry(const World& world) {
  const mjModel& model = world.model();
  const mjData& data = world.data();
  const int trunkBody = mj_name2id(&model, mjOBJ_BODY, "trunk");
  if (trunkBody < 0)
    return false;

  for (int leg = 0; leg < kLegCount; ++leg) {
    char name[32];
    std::snprintf(name, sizeof(name), "leg%d", leg);
    const int mountBody = mj_name2id(&model, mjOBJ_BODY, name);
    std::snprintf(name, sizeof(name), "leg%d_coxa", leg);
    const int coxaBody = mj_name2id(&model, mjOBJ_BODY, name);
    std::snprintf(name, sizeof(name), "leg%d_femur", leg);
    const int femurBody = mj_name2id(&model, mjOBJ_BODY, name);
    std::snprintf(name, sizeof(name), "leg%d_tibia", leg);
    const int tibiaBody = mj_name2id(&model, mjOBJ_BODY, name);
    std::snprintf(name, sizeof(name), "leg%d_foot_tip", leg);
    const int footSite = mj_name2id(&model, mjOBJ_SITE, name);
    if (mountBody < 0 || coxaBody < 0 || femurBody < 0 || tibiaBody < 0 || footSite < 0)
      return false;

    for (int axis = 0; axis < kSpatialDimensions; ++axis)
      if (!near(model.body_pos[kSpatialDimensions * coxaBody + axis], 0.0))
        return false;

    mjtNum localTip[kSpatialDimensions];
    for (int axis = 0; axis < kSpatialDimensions; ++axis)
      localTip[axis] =
          model.body_pos[kSpatialDimensions * femurBody + axis] + model.body_pos[kSpatialDimensions * tibiaBody + axis] + model.site_pos[kSpatialDimensions * footSite + axis];

    mjtNum mountRotatedTip[kSpatialDimensions];
    mju_rotVecQuat(mountRotatedTip, localTip, &model.body_quat[4 * mountBody]);
    mjtNum inTrunk[kSpatialDimensions];
    for (int axis = 0; axis < kSpatialDimensions; ++axis)
      inTrunk[axis] = model.body_pos[kSpatialDimensions * mountBody + axis] + mountRotatedTip[axis];
    mjtNum expectedTip[kSpatialDimensions];
    mju_rotVecQuat(expectedTip, inTrunk, &data.xquat[4 * trunkBody]);
    for (int axis = 0; axis < kSpatialDimensions; ++axis)
      expectedTip[axis] += data.xpos[kSpatialDimensions * trunkBody + axis];

    const FootObservation foot = world.observeFoot(leg);
    for (int axis = 0; axis < kSpatialDimensions; ++axis)
      if (!near(foot.tipPosition[axis], expectedTip[axis]))
        return false;
  }
  return true;
}

bool flatTerrainObservationsMatchMjcf(const World& world) {
  const int floorGeometry = mj_name2id(&world.model(), mjOBJ_GEOM, "floor");
  if (floorGeometry < 0)
    return false;
  constexpr std::array<std::array<double, 2>, 4> probePoints{{{0.0, 0.0}, {0.5, 0.5}, {2.0, -1.0}, {-2.0, 2.0}}};
  for (const auto& point : probePoints) {
    const std::optional<TerrainObservation> terrain = world.observeTerrain(point[0], point[1]);
    if (!terrain || terrain->geometryId != floorGeometry)
      return false;
    if (!near(terrain->position[0], point[0]) || !near(terrain->position[1], point[1]) || !near(terrain->position[2], 0.0))
      return false;
    if (!near(terrain->normal[0], 0.0) || !near(terrain->normal[1], 0.0) || !near(terrain->normal[2], 1.0))
      return false;
  }
  return true;
}

// The ramp top face is the plane through the ramp body origin with the body's
// rotated +z as normal (geom top lies at local z=0). Expectations come from
// the compiled MJCF transform, and the 20-degree fact is checked literally.
bool rampTerrainObservationsMatchMjcf(const World& world) {
  const mjModel& model = world.model();
  const mjData& data = world.data();
  const int rampBody = mj_name2id(&model, mjOBJ_BODY, "ramp");
  const int rampGeometry = mj_name2id(&model, mjOBJ_GEOM, "ramp_geom");
  const int floorGeometry = mj_name2id(&model, mjOBJ_GEOM, "floor");
  if (rampBody < 0 || rampGeometry < 0 || floorGeometry < 0)
    return false;

  const mjtNum localUp[kSpatialDimensions] = {0.0, 0.0, 1.0};
  mjtNum normal[kSpatialDimensions];
  mju_rotVecQuat(normal, localUp, &model.body_quat[4 * rampBody]);
  if (!near(normal[0], -std::sin(0.349066)) || !near(normal[1], 0.0) || !near(normal[2], std::cos(0.349066)))
    return false;

  for (double x : {1.0, 1.8, 2.6}) {
    const std::optional<TerrainObservation> terrain = world.observeTerrain(x, 0.0);
    if (!terrain || terrain->geometryId != rampGeometry)
      return false;
    const double expectedZ = data.xpos[kSpatialDimensions * rampBody + 2] - (normal[0] * (x - data.xpos[kSpatialDimensions * rampBody]) + normal[1] * 0.0) / normal[2];
    if (!near(terrain->position[0], x) || !near(terrain->position[1], 0.0) || !near(terrain->position[2], expectedZ))
      return false;
    for (int axis = 0; axis < kSpatialDimensions; ++axis)
      if (!near(terrain->normal[axis], normal[axis]))
        return false;
  }

  const std::optional<TerrainObservation> offRamp = world.observeTerrain(0.4, 0.0);
  return offRamp && offRamp->geometryId == floorGeometry && near(offRamp->position[2], 0.0) && near(offRamp->normal[2], 1.0);
}

bool observationThrowsOnInvalidLeg(const World& world, int legId) {
  try {
    world.observeFoot(legId);
  } catch (const std::runtime_error&) {
    return true;
  }
  return false;
}

// A model whose leg0 tip site is renamed must make observeFoot(0) throw while
// the other legs stay observable.
bool missingFootDefinitionRejected() {
  FingerprintFixture files("contact-observations-missing-site");
  const std::filesystem::path includedXml = files.includedXml();
  std::ifstream input(includedXml);
  if (!input)
    return false;
  const std::string contents((std::istreambuf_iterator<char>(input)), std::istreambuf_iterator<char>());
  input.close();
  const std::string original = "name=\"leg0_foot_tip\"";
  const size_t position = contents.find(original);
  if (position == std::string::npos)
    return false;
  std::string modified = contents;
  modified.replace(position, original.size(), "name=\"leg0_foot_tip_renamed\"");
  std::ofstream output(includedXml, std::ios::trunc);
  output << modified;
  output.close();

  World world(files.modelPath());
  return observationThrowsOnInvalidLeg(world, 0) && !observationThrowsOnInvalidLeg(world, 1);
}

// Synthetic positive control: the tunneling detector must flag a real
// unsupported passage through the surface, exactly once.
bool tunnelingDetectorFlagsSyntheticPassage() {
  LegContactTracker tracker;
  TerrainObservation floor;
  floor.position = {0.0, 0.0, 0.0};
  floor.normal = {0.0, 0.0, 1.0};
  TerrainContactObservation contact;
  contact.signedDistance = -0.001;
  FootObservation supported;
  supported.tipPosition = {0.0, 0.0, 0.001};
  supported.terrainContacts = {contact};
  FootObservation falling;
  falling.tipPosition = {0.0, 0.0, -0.001};

  for (int step = 0; step < 20; ++step)
    tracker.update(step, supported, floor, 0.002, 10);
  for (int step = 20; step < 50; ++step) {
    falling.tipPosition[2] = -0.001 * (step - 19);
    tracker.update(step, falling, floor, 0.002, 10);
  }
  tracker.finish();
  return tracker.tunnelingFlags == 1;
}

// Synthetic negative controls: sustained penetration with contact never
// flags, and a brief unsupported dip shorter than the chatter window never
// flags.
bool tunnelingDetectorIgnoresHealthyContact() {
  TerrainObservation floor;
  floor.position = {0.0, 0.0, 0.0};
  floor.normal = {0.0, 0.0, 1.0};
  TerrainContactObservation contact;
  contact.signedDistance = -0.004;
  FootObservation penetrating;
  penetrating.tipPosition = {0.0, 0.0, -0.004};
  penetrating.terrainContacts = {contact};

  LegContactTracker sustainedPenetration;
  for (int step = 0; step < 200; ++step)
    sustainedPenetration.update(step, penetrating, floor, 0.002, 10);
  sustainedPenetration.finish();

  FootObservation dipping;
  dipping.tipPosition = {0.0, 0.0, -0.002};
  FootObservation recovered;
  recovered.tipPosition = {0.0, 0.0, 0.002};
  LegContactTracker briefDip;
  for (int step = 0; step < 20; ++step)
    briefDip.update(step, penetrating, floor, 0.002, 10);
  for (int step = 20; step < 25; ++step)
    briefDip.update(step, dipping, floor, 0.002, 10);
  for (int step = 25; step < 40; ++step)
    briefDip.update(step, recovered, floor, 0.002, 10);
  briefDip.finish();

  return sustainedPenetration.tunnelingFlags == 0 && briefDip.tunnelingFlags == 0;
}

// Synthetic debounce control: a 5-step chatter gap merges into one episode;
// a 20-step gap is a real liftoff and splits.
bool debounceMergesChatterAndSplitsLiftoffs() {
  TerrainObservation floor;
  floor.position = {0.0, 0.0, 0.0};
  floor.normal = {0.0, 0.0, 1.0};
  TerrainContactObservation contact;
  contact.signedDistance = -0.001;
  FootObservation supported;
  supported.tipPosition = {0.0, 0.0, 0.001};
  supported.terrainContacts = {contact};
  FootObservation airborne;
  airborne.tipPosition = {0.0, 0.0, 0.02};

  const auto runPattern = [&](int gapLength) {
    LegContactTracker tracker;
    int step = 0;
    for (int count = 0; count < 50; ++count)
      tracker.update(step++, supported, floor, 0.002, 10);
    for (int count = 0; count < gapLength; ++count)
      tracker.update(step++, airborne, floor, 0.002, 10);
    for (int count = 0; count < 50; ++count)
      tracker.update(step++, supported, floor, 0.002, 10);
    tracker.finish();
    return tracker.episodes.size();
  };
  return runPattern(5) == 1 && runPattern(20) == 2;
}

struct WalkBaseline {
  std::array<LegContactTracker, kLegCount> trackers;
  std::array<int, kLegCount> sustainedEpisodes{};
  std::array<int, kLegCount> contactInStance{};
  std::array<int, kLegCount> contactOutOfStance{};
  std::array<int, kLegCount> stanceWithoutContact{};
  double worstPenetration = 0.0;
  double worstSingleContactMismatch = 0.0;
  double worstEpisodeSlipSpeed = 0.0;
  double maxNormalForce = 0.0;
  double maxTangentialForce = 0.0;
  double finalLateralDrift = 0.0;
  int femurSaturationSteps = 0;
  int rawComparisonFailures = 0;
  int tunnelingFlags = 0;
  bool sabotageExercised = false;
  bool sabotageRejected = false;
};

// Drives a 12 s manual forward walk after stand-up and collects the contact
// baselines through the real simulation loop. Scheduled stance mirrors the
// tripod gait definition (offsets {0,.5,0,.5,0,.5}, duty 0.5 — story #13);
// the gate commands default tripod parameters and no gait events, so the
// mirror is exact.
WalkBaseline collectWalkBaseline(World& world, Control& control, int chatterSteps, bool exerciseSabotage) {
  WalkBaseline baseline;
  control.startWalking();
  TeleopHeldKeys heldKeys;
  applyTeleopEvent(control, heldKeys, {world.stepIndex(), InputEvent::Type::DriveMode, "manual"});
  applyTeleopEvent(control, heldKeys, {world.stepIndex(), InputEvent::Type::Key, "w press"});

  const mjModel& model = world.model();
  const double timestep = world.timestep();
  const double phasePerStep = timestep * control.gaitParameters().frequency * control.gaitParameters().speed;
  constexpr std::array<double, kLegCount> tripodOffsets{0.0, 0.5, 0.0, 0.5, 0.0, 0.5};
  constexpr double tripodDuty = 0.5;

  std::array<int, kLegCount> footGeometryIds{};
  std::array<int, kLegCount> femurActuatorIds{};
  for (int leg = 0; leg < kLegCount; ++leg) {
    char name[32];
    std::snprintf(name, sizeof(name), "leg%d_foot", leg);
    footGeometryIds[leg] = mj_name2id(&model, mjOBJ_GEOM, name);
    std::snprintf(name, sizeof(name), "leg%d_femur", leg);
    femurActuatorIds[leg] = mj_name2id(&model, mjOBJ_ACTUATOR, name);
  }
  const int trunkBody = mj_name2id(&model, mjOBJ_BODY, "trunk");
  const double startLateral = world.data().xpos[kSpatialDimensions * trunkBody + 1];

  constexpr int walkSteps = 6000; // 12 s at dt 0.002
  for (int step = 0; step < walkSteps; ++step) {
    control.update();
    world.step();
    const int stepStamp = static_cast<int>(world.stepIndex());

    bool anyFemurSaturated = false;
    for (int leg = 0; leg < kLegCount; ++leg) {
      const FootObservation foot = world.observeFoot(leg);
      if (!footObservationMatchesRawContacts(world, leg, foot))
        ++baseline.rawComparisonFailures;

      const std::optional<TerrainObservation> terrain = world.observeTerrain(foot.tipPosition[0], foot.tipPosition[1]);
      baseline.trackers[leg].update(stepStamp, foot, terrain, timestep, chatterSteps);

      if (foot.terrainContacts.size() == 1 && terrain) {
        double tipHeight = 0.0;
        for (int axis = 0; axis < kSpatialDimensions; ++axis)
          tipHeight += (foot.tipPosition[axis] - terrain->position[axis]) * terrain->normal[axis];
        const double signedDistance = foot.terrainContacts[0].signedDistance;
        baseline.worstSingleContactMismatch = std::max(baseline.worstSingleContactMismatch, std::abs(tipHeight - signedDistance));
      }
      for (const TerrainContactObservation& contact : foot.terrainContacts)
        baseline.worstPenetration = std::min(baseline.worstPenetration, contact.signedDistance);

      const double legPhase = std::fmod(step * phasePerStep + tripodOffsets[leg], 1.0);
      const bool scheduledStance = legPhase < tripodDuty;
      const bool contactPresent = !foot.terrainContacts.empty();
      if (contactPresent && scheduledStance)
        ++baseline.contactInStance[leg];
      if (contactPresent && !scheduledStance)
        ++baseline.contactOutOfStance[leg];
      if (!contactPresent && scheduledStance)
        ++baseline.stanceWithoutContact[leg];

      if (exerciseSabotage && !baseline.sabotageExercised && leg == 0 && contactPresent) {
        baseline.sabotageExercised = true;
        baseline.sabotageRejected = allObservationCorruptionsRejected(world, foot);
      }

      const int femurActuator = femurActuatorIds[leg];
      if (model.actuator_ctrllimited[femurActuator]) {
        const double target = world.data().ctrl[femurActuator];
        const double minimum = model.actuator_ctrlrange[2 * femurActuator];
        const double maximum = model.actuator_ctrlrange[2 * femurActuator + 1];
        anyFemurSaturated = anyFemurSaturated || target <= minimum + 1e-9 || target >= maximum - 1e-9;
      }
    }
    if (anyFemurSaturated)
      ++baseline.femurSaturationSteps;

    for (int contactIndex = 0; contactIndex < world.data().ncon; ++contactIndex) {
      const mjContact& contact = world.data().contact[contactIndex];
      if (contact.exclude != 0)
        continue;
      bool footInvolved = false;
      for (int leg = 0; leg < kLegCount; ++leg)
        footInvolved = footInvolved || contact.geom[0] == footGeometryIds[leg] || contact.geom[1] == footGeometryIds[leg];
      if (!footInvolved)
        continue;
      mjtNum force[6] = {};
      mj_contactForce(&model, &world.data(), contactIndex, force);
      baseline.maxNormalForce = std::max(baseline.maxNormalForce, static_cast<double>(force[0]));
      baseline.maxTangentialForce = std::max(baseline.maxTangentialForce, std::hypot(force[1], force[2]));
    }
  }

  for (int leg = 0; leg < kLegCount; ++leg) {
    LegContactTracker& tracker = baseline.trackers[leg];
    tracker.finish();
    baseline.tunnelingFlags += tracker.tunnelingFlags;
    for (const ContactEpisode& episode : tracker.episodes) {
      if (episode.contactSteps >= chatterSteps)
        ++baseline.sustainedEpisodes[leg];
      if (episode.contactSteps > 0)
        baseline.worstEpisodeSlipSpeed = std::max(baseline.worstEpisodeSlipSpeed, episode.tangentialTravel / (episode.contactSteps * timestep));
    }
  }
  baseline.finalLateralDrift = std::abs(world.data().xpos[kSpatialDimensions * trunkBody + 1] - startLateral);
  return baseline;
}

bool walkBaselineIsSane(const WalkBaseline& baseline, int chatterSteps) {
  if (baseline.rawComparisonFailures != 0 || baseline.tunnelingFlags != 0)
    return false;
  if (baseline.worstPenetration <= -0.05 || baseline.maxNormalForce <= 0.0)
    return false;
  // The apex-height vs contact-distance cross-check is diagnostic only (printed
  // below): the two agree only when the cone apex is the deepest hull point
  // AND the terrain ray hits the contact geom, neither of which holds for a
  // tilted foot near a terrain edge. The exact raw-contact contract above is
  // the correctness claim and catches any signed-distance corruption precisely.
  for (int leg = 0; leg < kLegCount; ++leg) {
    if (baseline.sustainedEpisodes[leg] < 10)
      return false;
    if (baseline.contactInStance[leg] <= 0)
      return false;
  }
  return true;
}

void printWalkBaseline(const char* label, const WalkBaseline& baseline, double timestep) {
  std::printf("  %s: worst penetration %.4f m, worst episode slip %.4f m/s, max normal %.2f N, max tangential %.2f N, "
              "femur saturated %d/6000 steps, lateral drift %.3f m, raw mismatches %d, tunneling flags %d, apex-vs-dist gap %.4f m (diagnostic)\n",
              label, baseline.worstPenetration, baseline.worstEpisodeSlipSpeed, baseline.maxNormalForce, baseline.maxTangentialForce, baseline.femurSaturationSteps,
              baseline.finalLateralDrift, baseline.rawComparisonFailures, baseline.tunnelingFlags, baseline.worstSingleContactMismatch);
  for (int leg = 0; leg < kLegCount; ++leg) {
    const LegContactTracker& tracker = baseline.trackers[leg];
    std::printf("    leg%d: episodes %zu (sustained %d), worst instant slip %.4f m/s, worst tip-below %.4f m, "
                "contact in/out of stance %d/%d, stance without contact %d\n",
                leg, tracker.episodes.size(), baseline.sustainedEpisodes[leg], tracker.worstInstantSlipSpeed, tracker.worstTipBelowTerrain, baseline.contactInStance[leg],
                baseline.contactOutOfStance[leg], baseline.stanceWithoutContact[leg]);
  }
}

// Given the flat and ramp scenes, then foot-tip and terrain observations
// match independent MJCF geometry, contact reports match mjData's raw
// solver-included contacts exactly (filtering, signed distance, normals),
// invalid legs and missing foot definitions throw, terrain switches rebind
// the observations, the measurement semantics (debounced touchdown/liftoff,
// sustained support, time-normalized slip, tunneling) behave on synthetic
// positive and negative controls, every observation corruption is rejected,
// and the 12 s walk baselines stay inside loose physical sanity bounds.
//
// Physical baselines measured 2026-12-11 (the gate prints them live):
//   flat: penetration <= 4.8 mm, sustained-episode slip <= 0.54 m/s,
//         instant slip <= 1.39 m/s, normal force <= 31 N, tangential <= 46 N
//         (friction ceiling mu 1.5), femur saturation 0, lateral drift 24 mm,
//         18-19 sustained episodes per leg per 12 s (18 scheduled stances).
//   ramp: penetration <= 12.2 mm, episode slip <= 1.14 m/s, instant slip
//         <= 1.98 m/s, normal force <= 75 N, femur saturated 21% of steps,
//         lateral drift 1.75 m (the robot veers off the 1.5 m-wide ramp).
//   compliance: default solref (0.02, 1), solimp (0.9, 0.95, 0.001, 0.5, 2);
//         penetration grows with load (31 N -> 4.8 mm, 75 N -> 12.2 mm),
//         so a fixed 2 mm budget is physically impossible without stiffer
//         solver settings.
//
// Proposed acceptance budgets for #39 to ratify (NOT asserted here — this
// gate claims observation correctness, stance quality is #39's claim):
//   penetration: flat <= 15 mm, ramp <= 25 mm (~2x measured worst).
//   sustained-episode slip: flat <= 0.05 m/s, ramp <= 0.15 m/s (a planted
//         foot is near-still; the body walks at ~0.27 m/s, current scuffing
//         is 0.54 / 1.14 m/s).
//   complete tunneling: zero tolerance.
bool scenarioContactObservations(const std::string& /*modelPath*/, uint64_t /*seed*/) {
  World world("models/hexapod.xml");
  const int chatterSteps = contactChatterSteps(world.model(), world.timestep());

  bool passed = spawnTipsMatchMjcfGeometry(world) && flatTerrainObservationsMatchMjcf(world);
  passed = passed && observationThrowsOnInvalidLeg(world, -1) && observationThrowsOnInvalidLeg(world, kLegCount);
  passed = passed && missingFootDefinitionRejected();

  Control control(world);
  control.holdStandPose();
  constexpr int standUpSteps = 2000;
  for (int step = 0; step < standUpSteps; ++step)
    world.step();
  const WalkBaseline flat = collectWalkBaseline(world, control, chatterSteps, true);

  world.loadTerrain("models/ramp.xml");
  control.resetForNewModel();
  control.holdStandPose();
  const bool rampRebound = world.stepIndex() == 0 && spawnTipsMatchMjcfGeometry(world) && rampTerrainObservationsMatchMjcf(world);
  for (int step = 0; step < standUpSteps; ++step)
    world.step();
  const WalkBaseline ramp = collectWalkBaseline(world, control, chatterSteps, false);

  world.loadTerrain("models/hexapod.xml");
  control.resetForNewModel();
  const bool flatRebound = world.stepIndex() == 0 && spawnTipsMatchMjcfGeometry(world) && flatTerrainObservationsMatchMjcf(world);

  const bool controlsPass = tunnelingDetectorFlagsSyntheticPassage() && tunnelingDetectorIgnoresHealthyContact() && debounceMergesChatterAndSplitsLiftoffs();

  passed = passed && rampRebound && flatRebound && controlsPass;
  passed = passed && flat.sabotageExercised && flat.sabotageRejected;
  passed = passed && walkBaselineIsSane(flat, chatterSteps) && walkBaselineIsSane(ramp, chatterSteps);

  const mjModel& model = world.model();
  const int floorGeometry = mj_name2id(&model, mjOBJ_GEOM, "floor");
  std::printf("contact-observations: given flat and ramp scenes, then MJCF geometry/filtering/rebinding checks %s, "
              "synthetic controls %s, sabotage rejected %s, chatter window %d steps (solref %.3f s, solimp %.2f/%.2f/%.4f):\n",
              passed ? "ok" : "BROKEN", controlsPass ? "ok" : "BROKEN", flat.sabotageRejected ? "yes" : "no", chatterSteps, model.geom_solref[2 * floorGeometry],
              model.geom_solimp[5 * floorGeometry], model.geom_solimp[5 * floorGeometry + 1], model.geom_solimp[5 * floorGeometry + 2]);
  printWalkBaseline("flat", flat, world.timestep());
  printWalkBaseline("ramp", ramp, world.timestep());
  std::printf("contact-observations: observations trustworthy and baselines recorded: %s\n", passed ? "PASS" : "FAIL");
  return passed;
}

// ---------------------------------------------------------------------------
// ik-workspace (issue #38): independent forward kinematics and workspace
// geometry, derived from MJCF only — no controller internals. The leg plane
// uses (radial, downward) measured from the femur origin (the coxa offset
// point); radial = hypot(localX, localY) - coxaOffset, downward = -localZ.
// ---------------------------------------------------------------------------

struct GateLegGeometry {
  double coxaOffset = 0.0;
  double femurLength = 0.0;
  double tibiaLength = 0.0;
  double coxaMinimum = 0.0;
  double coxaMaximum = 0.0;
  double femurMinimum = 0.0;
  double femurMaximum = 0.0;
  double tibiaMinimum = 0.0;
  double tibiaMaximum = 0.0;
  double minimumReach = 0.0;
  double maximumReach = 0.0;
};

double gateReachAtTibia(const GateLegGeometry& geometry, double tibia) {
  return std::sqrt(geometry.femurLength * geometry.femurLength + geometry.tibiaLength * geometry.tibiaLength + 2.0 * geometry.femurLength * geometry.tibiaLength * std::cos(tibia));
}

double gateOffsetAtTibia(const GateLegGeometry& geometry, double tibia) {
  return std::atan2(geometry.tibiaLength * std::sin(tibia), geometry.femurLength + geometry.tibiaLength * std::cos(tibia));
}

GateLegGeometry deriveGateLegGeometry(const World& world, int leg) {
  const mjModel& model = world.model();
  GateLegGeometry geometry;
  char name[32];
  std::snprintf(name, sizeof(name), "leg%d_femur", leg);
  const int femurBody = mj_name2id(&model, mjOBJ_BODY, name);
  std::snprintf(name, sizeof(name), "leg%d_tibia", leg);
  const int tibiaBody = mj_name2id(&model, mjOBJ_BODY, name);
  std::snprintf(name, sizeof(name), "leg%d_foot_tip", leg);
  const int footSite = mj_name2id(&model, mjOBJ_SITE, name);
  geometry.coxaOffset = model.body_pos[kSpatialDimensions * femurBody];
  geometry.femurLength = model.body_pos[kSpatialDimensions * tibiaBody];
  geometry.tibiaLength = model.site_pos[kSpatialDimensions * footSite];

  const std::array<const char*, 3> jointSuffix{"coxa", "femur", "tibia"};
  std::array<double, 3> minimum{};
  std::array<double, 3> maximum{};
  for (int jointIndex = 0; jointIndex < kLegJointCount; ++jointIndex) {
    std::snprintf(name, sizeof(name), "leg%d_%s", leg, jointSuffix[jointIndex]);
    const int actuator = mj_name2id(&model, mjOBJ_ACTUATOR, name);
    const int joint = model.actuator_trnid[2 * actuator];
    double lower = -std::numeric_limits<double>::infinity();
    double upper = std::numeric_limits<double>::infinity();
    if (model.actuator_ctrllimited[actuator]) {
      lower = model.actuator_ctrlrange[2 * actuator];
      upper = model.actuator_ctrlrange[2 * actuator + 1];
    }
    if (model.jnt_limited[joint]) {
      lower = std::max(lower, static_cast<double>(model.jnt_range[2 * joint]));
      upper = std::min(upper, static_cast<double>(model.jnt_range[2 * joint + 1]));
    }
    minimum[jointIndex] = lower;
    maximum[jointIndex] = upper;
  }
  geometry.coxaMinimum = minimum[0];
  geometry.coxaMaximum = maximum[0];
  geometry.femurMinimum = minimum[1];
  geometry.femurMaximum = maximum[1];
  geometry.tibiaMinimum = minimum[2];
  geometry.tibiaMaximum = maximum[2];
  geometry.minimumReach = gateReachAtTibia(geometry, geometry.tibiaMaximum);
  geometry.maximumReach = gateReachAtTibia(geometry, geometry.tibiaMinimum);
  return geometry;
}

// Independent planar forward kinematics: tip relative to the femur origin.
std::array<double, 2> gateForwardKinematicsPlane(const GateLegGeometry& geometry, double femur, double tibia) {
  return {geometry.femurLength * std::cos(femur) + geometry.tibiaLength * std::cos(femur + tibia),
          geometry.femurLength * std::sin(femur) + geometry.tibiaLength * std::sin(femur + tibia)};
}

bool gatePointIsFeasible(const GateLegGeometry& geometry, double radial, double downward) {
  const double distance = std::hypot(radial, downward);
  if (distance < geometry.minimumReach - 1e-9 || distance > geometry.maximumReach + 1e-9)
    return false;
  const double tibiaCosine =
      (distance * distance - geometry.femurLength * geometry.femurLength - geometry.tibiaLength * geometry.tibiaLength) / (2.0 * geometry.femurLength * geometry.tibiaLength);
  const double tibia = std::acos(std::clamp(tibiaCosine, -1.0, 1.0));
  const double femur = std::atan2(downward, radial) - gateOffsetAtTibia(geometry, tibia);
  return femur >= geometry.femurMinimum - 1e-9 && femur <= geometry.femurMaximum + 1e-9;
}

// Nearest feasible point sampled by an independent forward-kinematics grid —
// the ground truth for the projection's nearest-point claim, computed without
// the controller's projection code.
double gateCloudMinimumDistance(const GateLegGeometry& geometry, double radialTarget, double downwardTarget) {
  constexpr int gridSize = 80;
  double best = std::numeric_limits<double>::infinity();
  for (int femurIndex = 0; femurIndex <= gridSize; ++femurIndex) {
    const double femur = geometry.femurMinimum + (geometry.femurMaximum - geometry.femurMinimum) * femurIndex / gridSize;
    for (int tibiaIndex = 0; tibiaIndex <= gridSize; ++tibiaIndex) {
      const double tibia = geometry.tibiaMinimum + (geometry.tibiaMaximum - geometry.tibiaMinimum) * tibiaIndex / gridSize;
      const std::array<double, 2> point = gateForwardKinematicsPlane(geometry, femur, tibia);
      const double distance = std::hypot(point[0] - radialTarget, point[1] - downwardTarget);
      best = std::min(best, distance);
    }
  }
  return best;
}

// The old output-clamping behavior, reproduced independently: clamp reach,
// then clamp the direction into the feasible sector at that reach. Used as
// the sabotage baseline the projection must beat on angular violations.
std::array<double, 3> gateRawOutputClamp(const GateLegGeometry& geometry, double azimuth, double radial, double downward) {
  const double coxa = std::clamp(azimuth, geometry.coxaMinimum, geometry.coxaMaximum);
  const double distance = std::clamp(std::hypot(radial, downward), geometry.minimumReach, geometry.maximumReach);
  const double tibiaCosine =
      (distance * distance - geometry.femurLength * geometry.femurLength - geometry.tibiaLength * geometry.tibiaLength) / (2.0 * geometry.femurLength * geometry.tibiaLength);
  const double tibia = std::acos(std::clamp(tibiaCosine, -1.0, 1.0));
  const double sectorStart = gateOffsetAtTibia(geometry, tibia) + geometry.femurMinimum;
  const double sectorSweep = geometry.femurMaximum - geometry.femurMinimum;
  double relative = std::fmod(std::atan2(downward, radial) - sectorStart, 2.0 * std::numbers::pi);
  if (relative < 0.0)
    relative += 2.0 * std::numbers::pi;
  const double direction = sectorStart + std::min(relative, sectorSweep);
  const double femur = direction - gateOffsetAtTibia(geometry, tibia);
  return {coxa, femur, tibia};
}

// Given the hexapod standing, then for every leg the public foot-target
// command solves reachable targets exactly, projects unreachable targets into
// the feasible workspace before solving (never merely clamping output angles),
// keeps commanded and achieved joints inside model limits, survives zero
// distance / full extension / joint boundaries without NaNs, and beats raw
// output clamping on angular violations. Independent MJCF forward kinematics
// is the ground truth; a sampled feasible point cloud verifies nearest-point
// projection; the raw-clamp baseline is the internal sabotage control.
bool scenarioIkWorkspace(const std::string& /*modelPath*/, uint64_t /*seed*/) {
  World world("models/hexapod.xml");
  Control control(world);
  control.holdStandPose();
  constexpr int standUpSteps = 2000;
  for (int step = 0; step < standUpSteps; ++step)
    world.step();

  const mjModel& model = world.model();
  const mjData& data = world.data();
  bool passed = true;
  int casesChecked = 0;
  int angularImprovements = 0;
  double worstReachableError = 0.0;
  bool rawClampWouldFailNearest = false;

  // Cross-check the gate's forward kinematics against World's observation at
  // the settled pose: FK(qpos) must equal the observed foot tip.
  for (int leg = 0; leg < kLegCount; ++leg) {
    const GateLegGeometry geometry = deriveGateLegGeometry(world, leg);
    char name[32];
    std::snprintf(name, sizeof(name), "leg%d", leg);
    const int mountBody = mj_name2id(&model, mjOBJ_BODY, name);
    std::array<double, 3> qpos{};
    const std::array<const char*, 3> jointSuffix{"coxa", "femur", "tibia"};
    for (int jointIndex = 0; jointIndex < kLegJointCount; ++jointIndex) {
      std::snprintf(name, sizeof(name), "leg%d_%s", leg, jointSuffix[jointIndex]);
      const int joint = mj_name2id(&model, mjOBJ_JOINT, name);
      qpos[jointIndex] = data.qpos[model.jnt_qposadr[joint]];
    }
    const std::array<double, 2> plane = gateForwardKinematicsPlane(geometry, qpos[1], qpos[2]);
    const double localRadial = geometry.coxaOffset + plane[0];
    const mjtNum localTip[kSpatialDimensions] = {localRadial * std::cos(qpos[0]), localRadial * std::sin(qpos[0]), -plane[1]};
    mjtNum worldTip[kSpatialDimensions];
    mju_rotVecQuat(worldTip, localTip, &data.xquat[4 * mountBody]);
    for (int axis = 0; axis < kSpatialDimensions; ++axis)
      worldTip[axis] += data.xpos[kSpatialDimensions * mountBody + axis];
    const FootObservation foot = world.observeFoot(leg);
    for (int axis = 0; axis < kSpatialDimensions; ++axis)
      passed = passed && near(foot.tipPosition[axis], worldTip[axis]);
  }

  constexpr double cloudTolerance = 0.02;
  for (int leg = 0; leg < kLegCount; ++leg) {
    const GateLegGeometry geometry = deriveGateLegGeometry(world, leg);
    char name[32];
    std::snprintf(name, sizeof(name), "leg%d", leg);
    const int mountBody = mj_name2id(&model, mjOBJ_BODY, name);
    std::array<int, kLegJointCount> actuatorIds{};
    std::array<int, kLegJointCount> jointIds{};
    std::array<int, kLegJointCount> jointQposAddresses{};
    const std::array<const char*, 3> jointSuffix{"coxa", "femur", "tibia"};
    for (int jointIndex = 0; jointIndex < kLegJointCount; ++jointIndex) {
      std::snprintf(name, sizeof(name), "leg%d_%s", leg, jointSuffix[jointIndex]);
      actuatorIds[jointIndex] = mj_name2id(&model, mjOBJ_ACTUATOR, name);
      jointIds[jointIndex] = mj_name2id(&model, mjOBJ_JOINT, name);
      jointQposAddresses[jointIndex] = model.jnt_qposadr[jointIds[jointIndex]];
    }

    const auto worldFromLocal = [&](double azimuth, double radial, double downward) {
      const double planarRadius = radial + geometry.coxaOffset;
      const mjtNum local[kSpatialDimensions] = {planarRadius * std::cos(azimuth), planarRadius * std::sin(azimuth), -downward};
      mjtNum rotated[kSpatialDimensions];
      mju_rotVecQuat(rotated, local, &data.xquat[4 * mountBody]);
      return WorldPosition{data.xpos[kSpatialDimensions * mountBody] + rotated[0], data.xpos[kSpatialDimensions * mountBody + 1] + rotated[1],
                           data.xpos[kSpatialDimensions * mountBody + 2] + rotated[2]};
    };
    const auto readCommand = [&]() { return std::array<double, 3>{data.ctrl[actuatorIds[0]], data.ctrl[actuatorIds[1]], data.ctrl[actuatorIds[2]]}; };
    const auto commandAndCheck = [&](double azimuth, double radial, double downward, bool expectReachable, bool expectAngular) {
      const WorldPosition target = worldFromLocal(azimuth, radial, downward);
      control.commandFootTarget(leg, target);
      const std::array<double, 3> command = readCommand();
      ++casesChecked;

      bool finiteAndLimited = true;
      for (int jointIndex = 0; jointIndex < kLegJointCount; ++jointIndex) {
        const double value = command[jointIndex];
        finiteAndLimited = finiteAndLimited && std::isfinite(value);
        finiteAndLimited =
            finiteAndLimited && value >= model.actuator_ctrlrange[2 * actuatorIds[jointIndex]] - 1e-9 && value <= model.actuator_ctrlrange[2 * actuatorIds[jointIndex] + 1] + 1e-9;
      }

      const std::array<double, 2> tip = gateForwardKinematicsPlane(geometry, command[1], command[2]);
      // The solver's radial chart is hypot(localX, localY) - coxaOffset, which
      // cannot represent a tip behind the coxa axis (planar radius <= 0). Targets
      // and projections that cross that circle are singular: require finite,
      // limited, boundary joints there, but not chart-dependent feasibility or
      // idempotence. Non-singular cases carry the full claims.
      const bool singular = (radial + geometry.coxaOffset) <= 1e-9 || (geometry.coxaOffset + tip[0]) <= 1e-9;
      const bool feasible = singular || gatePointIsFeasible(geometry, tip[0], tip[1]);

      bool reachableOrBoundary = true;
      if (expectReachable) {
        const double error = std::hypot(tip[0] - radial, tip[1] - downward);
        worstReachableError = std::max(worstReachableError, error);
        reachableOrBoundary = error < 1e-6;
      } else {
        reachableOrBoundary = std::abs(command[1] - geometry.femurMinimum) < 1e-6 || std::abs(command[1] - geometry.femurMaximum) < 1e-6 ||
                              std::abs(command[2] - geometry.tibiaMinimum) < 1e-6 || std::abs(command[2] - geometry.tibiaMaximum) < 1e-6;
      }

      const double achievedAzimuth = command[0];
      const WorldPosition achievedTarget = worldFromLocal(achievedAzimuth, tip[0], tip[1]);
      control.commandFootTarget(leg, achievedTarget);
      const std::array<double, 3> recomputed = readCommand();
      const std::array<double, 2> recomputedTip = gateForwardKinematicsPlane(geometry, recomputed[1], recomputed[2]);
      const bool idempotent = singular || std::hypot(recomputedTip[0] - tip[0], recomputedTip[1] - tip[1]) < 1e-4;
      control.commandFootTarget(leg, target);

      bool nearestOk = true;
      if (expectAngular && !singular) {
        const double projectedDistance = std::hypot(tip[0] - radial, tip[1] - downward);
        const double cloudMinimum = gateCloudMinimumDistance(geometry, radial, downward);
        nearestOk = projectedDistance <= cloudMinimum + cloudTolerance;
        const std::array<double, 3> rawClamp = gateRawOutputClamp(geometry, azimuth, radial, downward);
        const std::array<double, 2> rawTip = gateForwardKinematicsPlane(geometry, rawClamp[1], rawClamp[2]);
        const double rawDistance = std::hypot(rawTip[0] - radial, rawTip[1] - downward);
        if (rawDistance > cloudMinimum + cloudTolerance)
          rawClampWouldFailNearest = true;
        if (projectedDistance + 1e-6 < rawDistance)
          ++angularImprovements;
      }

      passed = passed && finiteAndLimited && feasible && reachableOrBoundary && idempotent && nearestOk;
    };

    // Reachable interior target from mid-range angles.
    const std::array<double, 2> reachablePlane = gateForwardKinematicsPlane(geometry, -0.8, 1.8);
    commandAndCheck(0.2, reachablePlane[0], reachablePlane[1], true, false);
    // Beyond maximum reach along a feasible direction.
    commandAndCheck(0.0, geometry.maximumReach + 0.2, 0.1, false, false);
    // Inside minimum reach.
    commandAndCheck(0.0, 0.02, 0.02, false, false);
    // Reachable distance, unfeasible direction (angular violation).
    commandAndCheck(0.0, 0.2, -0.2, false, true);
    // Azimuth beyond the coxa sector.
    commandAndCheck(1.2, 0.1, 0.15, false, false);
    // Zero distance (mount origin).
    commandAndCheck(0.0, -geometry.coxaOffset, 0.0, false, false);
    // Full extension beyond the outer arc.
    commandAndCheck(0.0, 1.3 * geometry.maximumReach * std::cos(0.3), 1.3 * geometry.maximumReach * std::sin(0.3), false, false);

    // Achieved joints through the real loop: a reachable target tracks, and
    // an unreachable command still leaves achieved joints inside limits.
    const WorldPosition reachableTarget = worldFromLocal(0.2, reachablePlane[0], reachablePlane[1]);
    control.commandFootTarget(leg, reachableTarget);
    for (int step = 0; step < 500; ++step)
      world.step();
    for (int jointIndex = 0; jointIndex < kLegJointCount; ++jointIndex) {
      const double achieved = data.qpos[jointQposAddresses[jointIndex]];
      passed = passed && std::isfinite(achieved);
      passed = passed && achieved >= model.jnt_range[2 * jointIds[jointIndex]] - 1e-6 && achieved <= model.jnt_range[2 * jointIds[jointIndex] + 1] + 1e-6;
    }
    const std::array<double, 3> command = readCommand();
    const std::array<double, 2> commandedTip = gateForwardKinematicsPlane(geometry, command[1], command[2]);
    const std::array<double, 2> achievedTip = gateForwardKinematicsPlane(geometry, data.qpos[jointQposAddresses[1]], data.qpos[jointQposAddresses[2]]);
    const double trackingError = std::hypot(commandedTip[0] - achievedTip[0], commandedTip[1] - achievedTip[1]);
    passed = passed && trackingError < 0.02;

    control.holdStandPose();
    for (int step = 0; step < 1000; ++step)
      world.step();
  }

  passed = passed && angularImprovements > 0 && rawClampWouldFailNearest;
  std::printf("ik-workspace: given reachable and unreachable foot targets for all six legs, then %d cases checked, worst reachable error %.2e m, "
              "angular improvements over raw clamping %d, raw-clamp sabotage would fail nearest %s: %s\n",
              casesChecked, worstReachableError, angularImprovements, rawClampWouldFailNearest ? "yes" : "no", passed ? "PASS" : "FAIL");
  return passed;
}

// ---------------------------------------------------------------------------
// stance-contact (issue #39): terrain-aware supported-foot control. Supported
// feet acquire, hold, and release world-fixed targets through bounded IK; the
// claim is that planted feet grip the terrain without tunneling or excessive
// penetration, and that disabling the support genuinely breaks the claim.
//
// Measurement semantics are #37's (LegContactTracker, solref-derived chatter
// window, time-normalized tangential slip, complete-tunneling detection). The
// scheduled-stance mirror is the tripod definition (offsets {0,.5,0,.5,0,.5},
// duty 0.5) — the gate commands default tripod parameters and no gait events.
//
// Budgets ratified in #39 against the measured supported-vs-disabled gap:
//   penetration: flat <= 15 mm, ramp <= 25 mm (~2x the contact-compliance worst).
//   complete tunneling: zero tolerance.
//   mid-stance slip (legPhase 0.15-0.35, the planted grip): <= 0.15 m/s.
//   worst sustained-episode slip: flat <= 0.30 m/s, ramp <= 1.05 m/s. The flat
//     budget sits between supported (0.167) and disabled (0.542). The ramp
//     budget sits between anchoring-on (0.934) and anchoring-off-with-leveling
//     (1.191), so the gate is sensitive to the supported-foot mechanism itself,
//     not just to leveling. Ramp tunneling (supported 0, disabled 3) is the
//     second ramp discriminator: it catches leveling being disabled.
// ---------------------------------------------------------------------------

struct StanceContactMetrics {
  double worstPenetration = 0.0;
  int tunnelingFlags = 0;
  double worstSustainedSlip = 0.0;
  double midStanceSlip = 0.0;
};

// Drives a 12 s manual forward walk after stand-up and collects the stance
// quality metrics through the real simulation loop.
StanceContactMetrics collectStanceContactMetrics(const std::string& modelPath, double levelingStrength) {
  World world(modelPath);
  Control control(world);
  applySliderEvent(control, {0, InputEvent::Type::Slider, "levelingStrength " + std::to_string(levelingStrength)});
  control.holdStandPose();
  constexpr int standUpSteps = 2000;
  for (int step = 0; step < standUpSteps; ++step)
    world.step();
  control.startWalking();
  TeleopHeldKeys heldKeys;
  applyTeleopEvent(control, heldKeys, {world.stepIndex(), InputEvent::Type::DriveMode, "manual"});
  applyTeleopEvent(control, heldKeys, {world.stepIndex(), InputEvent::Type::Key, "w press"});

  const double timestep = world.timestep();
  const int chatterSteps = contactChatterSteps(world.model(), timestep);
  const double phasePerStep = timestep * control.gaitParameters().frequency * control.gaitParameters().speed;
  constexpr std::array<double, kLegCount> tripodOffsets{0.0, 0.5, 0.0, 0.5, 0.0, 0.5};

  StanceContactMetrics metrics;
  std::array<LegContactTracker, kLegCount> trackers;
  std::array<std::array<double, kSpatialDimensions>, kLegCount> lastContactTip{};
  std::array<bool, kLegCount> previousContact{};
  double midStanceTravel = 0.0;
  double midStanceTime = 0.0;

  constexpr int walkSteps = 6000; // 12 s at dt 0.002
  for (int step = 0; step < walkSteps; ++step) {
    control.update();
    world.step();
    const int stepStamp = static_cast<int>(world.stepIndex());

    for (int leg = 0; leg < kLegCount; ++leg) {
      const FootObservation foot = world.observeFoot(leg);
      const std::optional<TerrainObservation> terrain = world.observeTerrain(foot.tipPosition[0], foot.tipPosition[1]);
      trackers[leg].update(stepStamp, foot, terrain, timestep, chatterSteps);
      for (const TerrainContactObservation& contact : foot.terrainContacts)
        metrics.worstPenetration = std::min(metrics.worstPenetration, contact.signedDistance);

      const bool contactPresent = !foot.terrainContacts.empty();
      const double legPhase = std::fmod(step * phasePerStep + tripodOffsets[leg], 1.0);
      if (contactPresent && previousContact[leg] && terrain) {
        double normalComponent = 0.0;
        std::array<double, kSpatialDimensions> tipDelta{};
        for (int axis = 0; axis < kSpatialDimensions; ++axis) {
          tipDelta[axis] = foot.tipPosition[axis] - lastContactTip[leg][axis];
          normalComponent += tipDelta[axis] * terrain->normal[axis];
        }
        double tangentialSquared = 0.0;
        for (int axis = 0; axis < kSpatialDimensions; ++axis) {
          const double tangential = tipDelta[axis] - normalComponent * terrain->normal[axis];
          tangentialSquared += tangential * tangential;
        }
        if (legPhase >= 0.15 && legPhase <= 0.35) {
          midStanceTravel += std::sqrt(tangentialSquared);
          midStanceTime += timestep;
        }
      }
      lastContactTip[leg] = foot.tipPosition;
      previousContact[leg] = contactPresent;
    }
  }

  for (int leg = 0; leg < kLegCount; ++leg) {
    trackers[leg].finish();
    metrics.tunnelingFlags += trackers[leg].tunnelingFlags;
    for (const ContactEpisode& episode : trackers[leg].episodes) {
      if (episode.contactSteps < chatterSteps)
        continue;
      metrics.worstSustainedSlip = std::max(metrics.worstSustainedSlip, episode.tangentialTravel / (episode.contactSteps * timestep));
    }
  }
  metrics.midStanceSlip = midStanceTime > 0.0 ? midStanceTravel / midStanceTime : 0.0;
  return metrics;
}

// Given the flat and ramp scenes driven with terrain-aware support enabled,
// then planted feet stay inside the ratified penetration, tunneling, and slip
// budgets; and given the identical drives with support disabled, then the same
// claim-checker REJECTS them (the ramp feet tunnel, the flat feet scuff past the
// slip budget). That disabled-rejection leg is the false-positive killer: a
// gate that passed with support off would not be proving support does anything.
bool scenarioStanceContact(const std::string& /*modelPath*/, uint64_t /*seed*/) {
  const StanceContactMetrics flatSupported = collectStanceContactMetrics("models/hexapod.xml", 1.0);
  const StanceContactMetrics rampSupported = collectStanceContactMetrics("models/ramp.xml", 1.0);
  const StanceContactMetrics flatDisabled = collectStanceContactMetrics("models/hexapod.xml", 0.0);
  const StanceContactMetrics rampDisabled = collectStanceContactMetrics("models/ramp.xml", 0.0);

  constexpr double flatPenetrationBudget = 0.015;
  constexpr double rampPenetrationBudget = 0.025;
  constexpr double flatSustainedSlipBudget = 0.30;
  constexpr double rampSustainedSlipBudget = 1.05;
  constexpr double midStanceSlipBudget = 0.15;

  const auto flatClaimsHold = [&](const StanceContactMetrics& metrics) {
    return metrics.tunnelingFlags == 0 && metrics.worstPenetration >= -flatPenetrationBudget && metrics.worstSustainedSlip <= flatSustainedSlipBudget &&
           metrics.midStanceSlip <= midStanceSlipBudget;
  };
  const auto rampClaimsHold = [&](const StanceContactMetrics& metrics) {
    return metrics.tunnelingFlags == 0 && metrics.worstPenetration >= -rampPenetrationBudget && metrics.worstSustainedSlip <= rampSustainedSlipBudget &&
           metrics.midStanceSlip <= midStanceSlipBudget;
  };

  const bool supportedPasses = flatClaimsHold(flatSupported) && rampClaimsHold(rampSupported);
  const bool disabledRejected = !flatClaimsHold(flatDisabled) && !rampClaimsHold(rampDisabled);
  const bool passed = supportedPasses && disabledRejected;

  const auto report = [&](const char* label, const StanceContactMetrics& metrics) {
    std::printf("  %s: penetration %.4f m, tunneling %d, worst sustained slip %.3f m/s, mid-stance slip %.3f m/s\n", label, metrics.worstPenetration, metrics.tunnelingFlags,
                metrics.worstSustainedSlip, metrics.midStanceSlip);
  };
  std::printf("stance-contact: budgets penetration <= %.3f/%.3f m (flat/ramp), tunneling 0, mid-stance slip <= %.2f m/s, sustained slip <= %.2f/%.2f m/s:\n", flatPenetrationBudget,
              rampPenetrationBudget, midStanceSlipBudget, flatSustainedSlipBudget, rampSustainedSlipBudget);
  report("flat supported", flatSupported);
  report("ramp supported", rampSupported);
  report("flat disabled ", flatDisabled);
  report("ramp disabled ", rampDisabled);
  std::printf("stance-contact: supported feet grip within budgets on flat and ramp, and disabling support is rejected (flat slip / ramp tunneling): %s\n",
              passed ? "PASS" : "FAIL");
  return passed;
}

// Self-registration: the gates exist in the suite because this initializer
// runs at startup, before main.
const bool registered = [] {
  verification::registerScenario("smoke", &scenarioSmoke);
  verification::registerScenario("perturb", &scenarioPerturb);
  verification::registerScenario("determinism", &scenarioDeterminism);
  verification::registerScenario("stand", &scenarioStand);
  verification::registerScenario("sanity", &scenarioSanity);
  verification::registerScenario("walk-5m", &scenarioWalk5m);
  verification::registerScenario("throughput", &scenarioThroughput);
  verification::registerScenario("slider-determinism", &scenarioSliderDeterminism);
  verification::registerScenario("gait-switch", &scenarioGaitSwitch);
  verification::registerScenario("turn-360", &scenarioTurn360);
  verification::registerScenario("speed-range", &scenarioSpeedRange);
  verification::registerScenario("sit-stand", &scenarioSitStand);
  verification::registerScenario("square-course", &scenarioSquareCourse);
  verification::registerScenario("dance", &scenarioDance);
  verification::registerScenario("terrain-morphology", &scenarioTerrainMorphology);
  verification::registerScenario("terrain-ramp", &scenarioTerrainRamp);
  verification::registerScenario("terrain-staircase", &scenarioTerrainStaircase);
  verification::registerScenario("terrain-stand", &scenarioTerrainStand);
  verification::registerScenario("level-ramp", &scenarioLevelRamp);
  verification::registerScenario("fingerprint-include", &scenarioFingerprintInclude);
  verification::registerScenario("fingerprint-asset", &scenarioFingerprintAsset);
  verification::registerScenario("fingerprint-order", &scenarioFingerprintOrder);
  verification::registerScenario("fingerprint-relocation", &scenarioFingerprintRelocation);
  verification::registerScenario("fingerprint-missing-asset", &scenarioFingerprintMissingAsset);
  verification::registerScenario("terrain-switch", &scenarioTerrainSwitch);
  verification::registerScenario("terrain-switch-no-op", &scenarioTerrainSwitchNoOp);
  verification::registerScenario("terrain-switch-rollback", &scenarioTerrainSwitchRollback);
  verification::registerScenario("terrain-switch-rollback-actuator", &scenarioTerrainSwitchRollbackActuator);
  verification::registerScenario("terrain-switch-journal", &scenarioTerrainSwitchJournal);
  verification::registerScenario("journal-event-types", &scenarioJournalEventTypes);
  verification::registerScenario("contact-observations", &scenarioContactObservations);
  verification::registerScenario("ik-workspace", &scenarioIkWorkspace);
  verification::registerScenario("stance-contact", &scenarioStanceContact);
  return true;
}();

} // namespace
