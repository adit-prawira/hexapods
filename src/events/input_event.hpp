#pragma once
#include <cstdint>
#include <string>

struct InputEvent {
  struct Type {
    enum Enum {
      Key,              // teleop/keyboard commands
      Reset,            // world reinitialized; starts new epoch
      Perturb,          // mouse-grab forces
      Slider,           // live parameter changes,
      Toggle,           // toggle to enable/disable physics
      Gait,             // commanded gait to switch gait type at the next cycle
      Pose,             // toggle pose to sit or stand
      DriveMode,        // toggle movement drive mode manual/automatic
      Dance,            // dance input event
      TerrainSelection, // terrain selection input type
    };

    Enum value = Key;

    constexpr Type() = default;
    constexpr Type(Enum v) noexcept : value(v) {}
    constexpr operator Enum() const noexcept { return value; }

    const char* toString() const noexcept {
      switch (value) {
      case Key:
        return "key";
      case Reset:
        return "reset";
      case Perturb:
        return "perturb";
      case Slider:
        return "slider";
      case Toggle:
        return "toggle";
      case Gait:
        return "gait";
      case Pose:
        return "pose";
      case DriveMode:
        return "drive-mode";
      case Dance:
        return "dance";
      case TerrainSelection:
        return "terrain-selection";
      }
      return "unknown";
    }
  };

  // the step at which an event took effect
  uint64_t stepIndex;

  Type type;
  std::string payload;
};
