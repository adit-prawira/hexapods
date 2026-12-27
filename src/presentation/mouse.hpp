#pragma once
#include <GLFW/glfw3.h>
#include <unordered_map>

class Mouse {
public:
  explicit Mouse(GLFWwindow* window);

  double x() const { return cursorX_; }
  double y() const { return cursorY_; }
  double dragX() const { return cursorX_ - previousCursorX_; }
  double dragY() const { return cursorY_ - previousCursorY_; }

  bool isControlDown() const { return controlDown_; }
  bool wasControlDown() const { return wasControlDown_; }

  double scrollDelta() const { return scrollDelta_; }
  void clearScrollDelta() { scrollDelta_ = 0.0; }

  bool isDown(int buttonId) const;
  bool wasDown(int buttonId) const;
  void poll();

private:
  struct ButtonState {
    bool isDown = false;
    bool wasDown = false;
  };

  static void onScroll(GLFWwindow* window, double deltaX, double deltaY);

  GLFWwindow* window_ = nullptr;
  std::unordered_map<int, ButtonState> buttons_;

  double cursorX_ = 0.0;
  double cursorY_ = 0.0;
  double previousCursorX_ = 0.0;
  double previousCursorY_ = 0.0;

  bool controlDown_ = false;
  bool wasControlDown_ = false;
  double scrollDelta_ = 0.0;
};
