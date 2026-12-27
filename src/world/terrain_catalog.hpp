#pragma once
#include <array>
#include <string>

// The selectable terrain scenes: display name -> MJCF scene path. One catalog
// shared by the HUD picker and headless terrain selection, so adding a scene
// is a data edit here, not a change scattered through the front-end.
namespace terrain_catalog {

struct Scene {
  const char* name;
  const char* path;
};

inline constexpr std::array<Scene, 3> kScenes{{
    {"Flat Ground", "models/hexapod.xml"},
    {"Ramp", "models/ramp.xml"},
    {"Stairs", "models/staircase.xml"},
}};

// Display name for a scene path, or "Custom" when the path is not catalogued.
inline const char* nameForPath(const std::string& path) {
  for (const Scene& scene : kScenes)
    if (path == scene.path)
      return scene.name;
  return "Custom";
}

} // namespace terrain_catalog