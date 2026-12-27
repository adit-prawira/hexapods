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

// Self-registration: this initializer runs at startup, before main.
const bool registered = [] {
  verification::registerScenario("fingerprint-include", &scenarioFingerprintInclude);
  verification::registerScenario("fingerprint-asset", &scenarioFingerprintAsset);
  verification::registerScenario("fingerprint-order", &scenarioFingerprintOrder);
  verification::registerScenario("fingerprint-relocation", &scenarioFingerprintRelocation);
  verification::registerScenario("fingerprint-missing-asset", &scenarioFingerprintMissingAsset);
  verification::registerScenario("journal-event-types", &scenarioJournalEventTypes);
  return true;
}();

} // namespace
