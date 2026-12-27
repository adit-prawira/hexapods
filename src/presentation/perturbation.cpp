#include "presentation/perturbation.hpp"
#include "events/command_interpreter.hpp"
#include "events/input_event.hpp"
#include "imgui.h"
#include "world/morphology.hpp"

Perturbation::Perturbation(World& world, Mouse& mouse, Journal& journal, GLFWwindow* window, mjvOption& option, mjvScene& scene)
    : world_(world), mouse_(mouse), journal_(journal), window_(window), option_(option), scene_(scene) {
  mjv_defaultPerturb(&perturb_);
}

void Perturbation::update() {
  if (ImGui::GetIO().WantCaptureMouse) {
    stop();
    return;
  }

  const bool isLeftClickDown = mouse_.isDown(GLFW_MOUSE_BUTTON_LEFT);
  const bool grabButtonDown = mouse_.isControlDown() && isLeftClickDown;

  const bool wasLeftClickDown = mouse_.wasDown(GLFW_MOUSE_BUTTON_LEFT);
  const bool wasGrabButtonDown = mouse_.wasControlDown() && wasLeftClickDown;

  if (grabButtonDown && !wasGrabButtonDown)
    start();

  if (!perturb_.active)
    return;

  if (!grabButtonDown)
    stop();
  else
    move();
}

void Perturbation::start() {
  int windowWidth = 0;
  int windowHeight = 0;

  glfwGetWindowSize(window_, &windowWidth, &windowHeight);

  const bool isWindowSizeBelowMinimum = windowWidth <= 0 || windowHeight <= 0;
  if (isWindowSizeBelowMinimum)
    return;

  mjtNum selectedPoint[kSpatialDimensions] = {};
  int geometryId = -1;
  int flexId = -1;
  int skinId = -1;
  const int bodyId = mjv_select(&world_.model(), &world_.data(), &option_, static_cast<mjtNum>(windowWidth) / windowHeight, mouse_.x() / windowWidth, 1 - mouse_.y() / windowHeight,
                                &scene_, selectedPoint, &geometryId, &flexId, &skinId);

  perturb_.select = bodyId > 0 ? bodyId : 0;
  perturb_.flexselect = bodyId > 0 ? flexId : -1;
  perturb_.skinselect = bodyId > 0 ? skinId : -1;

  if (bodyId <= 0)
    return;
  mjtNum selectionOffset[kSpatialDimensions] = {};
  mju_sub3(selectionOffset, selectedPoint, world_.data().xpos + kSpatialDimensions * bodyId);
  mju_mulMatTVec(perturb_.localpos, world_.data().xmat + kSpatialDimensions * kSpatialDimensions * bodyId, selectionOffset, kSpatialDimensions, kSpatialDimensions);
  mjv_initPerturb(&world_.model(), &world_.renderData(), &scene_, &perturb_);
  perturb_.active = mjPERT_TRANSLATE;
  journal("start");
}

void Perturbation::move() {
  if (mouse_.dragX() == 0.0 && mouse_.dragY() == 0.0)
    return;
  int windowWidth = 0;
  int windowHeight = 0;

  glfwGetWindowSize(window_, &windowWidth, &windowHeight);

  if (windowHeight <= 0)
    return;

  mjv_movePerturb(&world_.model(), &world_.data(), mjMOUSE_MOVE_V, mouse_.dragX() / windowHeight, mouse_.dragY() / windowHeight, &scene_, &perturb_);

  journal("move");
}

void Perturbation::stop() {
  if (!perturb_.active || perturb_.active2)
    return;

  journal("stop");
  perturb_.active = 0;
  perturb_.active2 = 0;
}

void Perturbation::reset() { mjv_defaultPerturb(&perturb_); }

void Perturbation::journal(const char* action) {
  journal_.append(
      {world_.stepIndex(), InputEvent::Type::Perturb, CommandInterpreter::perturbationPayload(action, perturb_.select, perturb_.localpos, perturb_.localmass, perturb_.refselpos)});
}