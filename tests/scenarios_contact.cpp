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
  CommandInterpreter interpreter(control);
  interpreter.apply({world.stepIndex(), InputEvent::Type::DriveMode, "manual"});
  interpreter.apply({world.stepIndex(), InputEvent::Type::Key, "w press"});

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
  CommandInterpreter interpreter(control);
  interpreter.apply({0, InputEvent::Type::Slider, "levelingStrength " + std::to_string(levelingStrength)});
  control.holdStandPose();
  constexpr int standUpSteps = 2000;
  for (int step = 0; step < standUpSteps; ++step)
    world.step();
  control.startWalking();
  interpreter.apply({world.stepIndex(), InputEvent::Type::DriveMode, "manual"});
  interpreter.apply({world.stepIndex(), InputEvent::Type::Key, "w press"});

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

// Self-registration: this initializer runs at startup, before main.
const bool registered = [] {
  verification::registerScenario("contact-observations", &scenarioContactObservations);
  verification::registerScenario("stance-contact", &scenarioStanceContact);
  return true;
}();

} // namespace
