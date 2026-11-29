#pragma once
#include <GLFW/glfw3.h>
#include <initializer_list>
#include <unordered_map>

class Keyboard {
public:
  Keyboard() = default;
  Keyboard(GLFWwindow* window, std::initializer_list<int> trackedKeys);

  void poll();
  bool justPressed(int key) const;
  bool justReleased(int key) const;
  bool isDown(int key) const;

  void reset(std::initializer_list<int> keys);

private:
  struct KeyState {
    bool isDown = false;
    bool wasDown = false;
  };

  GLFWwindow* window_ = nullptr;
  std::unordered_map<int, KeyState> keys_;
};
