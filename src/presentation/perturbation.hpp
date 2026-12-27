#pragma once
#include "events/journal.hpp"
#include "presentation/mouse.hpp"
#include "world/world.hpp"
#include <GLFW/glfw3.h>
#include <mujoco/mujoco.h>

// Mouse-grab perturbation: select a body, drag it, release — journaling each
// phase so replays reproduce the grab. Owns the mjvPerturb state; the viewer
// reads state() for rendering and stepping, and resets it after a terrain
// switch.
class Perturbation {
public:
  Perturbation(World& world, Mouse& mouse, Journal& journal, GLFWwindow* window, mjvOption& option, mjvScene& scene);

  // Per-frame: start/move/stop the grab from the mouse, unless ImGui owns the
  // cursor.
  void update();

  // Release the grab, journaling the stop.
  void stop();

  // Return the perturb state to its defaults (after a terrain switch).
  void reset();

  mjvPerturb& state() { return perturb_; }
  const mjvPerturb& state() const { return perturb_; }

private:
  void start();
  void move();
  void journal(const char* action);

  World& world_;
  Mouse& mouse_;
  Journal& journal_;
  GLFWwindow* window_;
  mjvOption& option_;
  mjvScene& scene_;
  mjvPerturb perturb_{};
};