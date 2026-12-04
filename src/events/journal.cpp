#include "events/journal.hpp"
#include "events/input_event.hpp"
#include <cstdint>
#include <filesystem>
#include <ios>
#include <mujoco/mjspec.h>
#include <mujoco/mujoco.h>

namespace {
constexpr uint64_t kInitialHash = 1469598103934665603ull;
constexpr uint64_t kFnv1a64Prime = 1099511628211ull;

void mixByte(uint64_t& hash, unsigned char byte) {
  hash ^= byte;
  hash *= kFnv1a64Prime;
}

uint64_t hashFile(const std::filesystem::path& path, uint64_t hash) {
  std::ifstream input(path, std::ios::binary);
  if (!input)
    throw std::runtime_error("model fingerprint cannot read '" + path.string() + "'");

  for (int byte = input.get(); byte != EOF; byte = input.get())
    mixByte(hash, static_cast<unsigned char>(byte));

  if (!input.eof())
    throw std::runtime_error("model fingerprint failed while reading '" + path.string() + "'");

  return hash;
}

struct ModelFile {
  std::string relativePath;
  std::filesystem::path sourcePath;
};

uint64_t hasModel(const std::string& modelPath, const std::vector<std::string>& dependencies) {
  const std::filesystem::path modelDirectory = std::filesystem::absolute(modelPath).lexically_normal().parent_path();
  std::vector<ModelFile> files;

  for (const std::string& dependency : dependencies) {
    const std::filesystem::path sourcePath = std::filesystem::absolute(dependency).lexically_normal();
    const std::string relativePath = sourcePath.lexically_relative(modelDirectory).generic_string();
    files.push_back({relativePath, sourcePath});
  }

  const auto onSort = [&](const ModelFile& first, const ModelFile& second) { return first.relativePath < second.relativePath; };

  std::sort(files.begin(), files.end(), onSort);
  uint64_t hash = kInitialHash;
  for (const ModelFile& file : files) {
    for (unsigned char byte : file.relativePath)
      mixByte(hash, byte);

    mixByte(hash, 0);
    hash = hashFile(file.sourcePath, hash);
    mixByte(hash, 0);
  }

  return hash;
}
} // namespace

uint64_t Journal::modelFingerprint(const std::string& modelPath) {
  mjStringVec dependencies;
  mju_getXMLDependencies(modelPath.c_str(), &dependencies);
  return hasModel(modelPath, dependencies);
}

uint64_t Journal::modelFingerprint(const std::string& modelPath, const std::vector<std::string>& dependencies) { return hasModel(modelPath, dependencies); }

void Journal::open(const std::string& path, const std::string& modelPath, const std::vector<std::string>& dependencies, double timestep, uint64_t seed) {
  const uint64_t modelFingerprint = hasModel(modelPath, dependencies);
  output_.open(path, std::ios::out | std::ios::trunc);
  output_ << "hexapods-journal v1\n";
  output_ << "model " << modelPath << " " << std::hex << modelFingerprint << std::dec << "\n";
  output_ << "timestep " << timestep << "\n";
  output_ << "seed " << seed << "\n";
}

void Journal::append(const InputEvent& event) {
  if (!output_.is_open())
    return;

  output_ << event.stepIndex << " " << event.type.toString() << " " << event.payload << "\n";
}

void Journal::close() {
  if (!output_.is_open())
    return;
  output_.close();
}
