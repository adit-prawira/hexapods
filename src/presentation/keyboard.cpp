#include "presentation/keyboard.hpp"
#include <initializer_list>

Keyboard::Keyboard(GLFWwindow* window, std::initializer_list<int> trackedKeys) : window_(window) {
  for (auto key : trackedKeys)
    keys_[key] = KeyState{};
}

void Keyboard::poll() {
  for (auto& [key, state] : keys_) {
    state.wasDown = state.isDown;
    state.isDown = glfwGetKey(window_, key) == GLFW_PRESS;
  }
}

bool Keyboard::justPressed(int key) const {
  const KeyState& state = keys_.at(key);
  return state.isDown && !state.wasDown;
}

bool Keyboard::justReleased(int key) const {
  const KeyState& state = keys_.at(key);
  return !state.isDown && state.wasDown;
}

bool Keyboard::isDown(int key) const {
  const KeyState& state = keys_.at(key);
  return state.isDown;
}

void Keyboard::reset(std::initializer_list<int> keys) {
  for (auto key : keys)
    keys_[key] = KeyState{};
}
