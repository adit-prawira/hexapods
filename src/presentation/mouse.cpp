#include "presentation/mouse.hpp"
#include <initializer_list>

namespace {
constexpr std::initializer_list<int> kRegisteredMouseButtons = {GLFW_MOUSE_BUTTON_LEFT, GLFW_MOUSE_BUTTON_RIGHT, GLFW_MOUSE_BUTTON_MIDDLE};
}

Mouse::Mouse(GLFWwindow* window) : window_(window) {
  for (int buttonId : kRegisteredMouseButtons)
    buttons_[buttonId] = ButtonState{};

  glfwGetCursorPos(window_, &cursorX_, &cursorY_);
  previousCursorX_ = cursorX_;
  previousCursorY_ = cursorY_;

  glfwSetWindowUserPointer(window_, this);
  glfwSetScrollCallback(window_, &Mouse::onScroll);
}

bool Mouse::isDown(int buttonId) const { return buttons_.at(buttonId).isDown; }

bool Mouse::wasDown(int buttonId) const { return buttons_.at(buttonId).wasDown; }

void Mouse::onScroll(GLFWwindow* window, double _deltaX, double deltaY) {
  auto& mouse = *static_cast<Mouse*>(glfwGetWindowUserPointer(window));
  mouse.scrollDelta_ += deltaY;
}

void Mouse::poll() {
  previousCursorX_ = cursorX_;
  previousCursorY_ = cursorY_;

  glfwGetCursorPos(window_, &cursorX_, &cursorY_);

  for (auto& [buttonId, state] : buttons_) {
    state.wasDown = state.isDown;
    state.isDown = glfwGetMouseButton(window_, buttonId) == GLFW_PRESS;
  }

  wasControlDown_ = controlDown_;
  controlDown_ = glfwGetKey(window_, GLFW_KEY_LEFT_CONTROL) == GLFW_PRESS || glfwGetKey(window_, GLFW_KEY_RIGHT_CONTROL) == GLFW_PRESS;
}
