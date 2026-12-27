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
#include "events/command_interpreter.hpp"
#include "events/input_event.hpp"
#include "events/journal.hpp"
#include "scenario_helpers.hpp"
#include "session/terrain_switch.hpp"
#include "verification/scenario.hpp"
#include "world/terrain.hpp"
#include "world/world.hpp"

namespace {

using scenario_helpers::FingerprintFixture;
using scenario_helpers::near;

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
      {0, InputEvent::Type::Perturb, CommandInterpreter::perturbationPayload("start", dropBoxBody, localPosition, localMass, initialReferencePosition)},
      {100, InputEvent::Type::Perturb, CommandInterpreter::perturbationPayload("move", dropBoxBody, localPosition, localMass, raisedReferencePosition)},
      {400, InputEvent::Type::Perturb, CommandInterpreter::perturbationPayload("stop", dropBoxBody, localPosition, localMass, raisedReferencePosition)},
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
      CommandInterpreter::applyPerturbation(firstPerturbation, event);
      CommandInterpreter::applyPerturbation(secondPerturbation, event);
    }

    firstWorld.applyPerturbationForce(firstPerturbation);
    secondWorld.applyPerturbationForce(secondPerturbation);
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
  CommandInterpreter interpreter(control);
  interpreter.apply({0, InputEvent::Type::Slider, "levelingStrength " + std::to_string(levelingStrength)});
  control.holdStandPose();

  constexpr int standUpSteps = 2000;
  for (int step = 0; step < standUpSteps; ++step)
    world.step();

  control.startWalking();
  interpreter.apply({world.stepIndex(), InputEvent::Type::DriveMode, "manual"});
  interpreter.apply({world.stepIndex(), InputEvent::Type::Key, "w press"});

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

  interpreter.apply({world.stepIndex(), InputEvent::Type::Key, "w release"});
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
  world.applyPerturbationForce(perturbation);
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

// Self-registration: this initializer runs at startup, before main.
const bool registered = [] {
  verification::registerScenario("smoke", &scenarioSmoke);
  verification::registerScenario("perturb", &scenarioPerturb);
  verification::registerScenario("terrain-morphology", &scenarioTerrainMorphology);
  verification::registerScenario("terrain-ramp", &scenarioTerrainRamp);
  verification::registerScenario("terrain-staircase", &scenarioTerrainStaircase);
  verification::registerScenario("terrain-stand", &scenarioTerrainStand);
  verification::registerScenario("level-ramp", &scenarioLevelRamp);
  verification::registerScenario("terrain-switch", &scenarioTerrainSwitch);
  verification::registerScenario("terrain-switch-no-op", &scenarioTerrainSwitchNoOp);
  verification::registerScenario("terrain-switch-rollback", &scenarioTerrainSwitchRollback);
  verification::registerScenario("terrain-switch-rollback-actuator", &scenarioTerrainSwitchRollbackActuator);
  verification::registerScenario("terrain-switch-journal", &scenarioTerrainSwitchJournal);
  return true;
}();

} // namespace
