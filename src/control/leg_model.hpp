#pragma once
#include "world/morphology.hpp"
#include "world/world.hpp"
#include <array>

struct LegKinematics {
  double coxaOffset = 0.0;
  double femurLength = 0.0;
  double tibiaLength = 0.0;
};

struct LegBinding {
  int mountBodyId = -1;
  std::array<int, kLegJointCount> actuatorIds{};
  std::array<double, kLegJointCount> minimumTargetAngles{};
  std::array<double, kLegJointCount> maximumTargetAngles{};
  LegKinematics kinematics;
  double coxaLimit = 0.0;
  double footReach = 0.0;
  double sweepSign = 0.0;
  double sideSign = 0.0;
  double lateralPush = 0.0;
  double foreAftPosition = 0.0;
};

class LegModel {
public:
  LegModel(World& world, double standFemur, double standTibia);
  void rebind(World& world);
  const LegBinding& leg(int legId) const { return legs_[legId]; }

private:
  void bind(World& world);

  double standFemur_;
  double standTibia_;
  std::array<LegBinding, kLegCount> legs_{};
};
