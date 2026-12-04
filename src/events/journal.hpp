#pragma once
#include <fstream>
#include <string>

#include "events/input_event.hpp"
class Journal {
public:
  static uint64_t modelFingerprint(const std::string& modelPath);
  static uint64_t modelFingerprint(const std::string& modelPath, const std::vector<std::string>& dependencies);

  void open(const std::string& path, const std::string& modelPath, const std::vector<std::string>& dependencies, double timestep, uint64_t seed);
  void append(const InputEvent& event);
  void close();

private:
  std::fstream output_;
};
