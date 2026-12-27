#pragma once
// Helpers shared by more than one scenario domain file. Domain-local helpers
// live in their own translation unit; only cross-domain helpers live here.
#include <array>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>
#include <system_error>
#include <vector>

namespace scenario_helpers {

inline bool near(double actual, double expected) { return std::abs(actual - expected) <= 1e-6; }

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

} // namespace scenario_helpers
