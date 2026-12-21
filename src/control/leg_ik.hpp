#pragma once
#include "control/leg_model.hpp"

// Leg-plane coordinates: radial = horizontal distance from the coxa axis,
// downward = drop below the femur axis. The plane the femur/tibia pair moves in.
struct LegPlanePoint {
  double radial = 0.0;
  double downward = 0.0;
};

struct LegJointTargets {
  double coxa = 0.0;
  double femur = 0.0;
  double tibia = 0.0;
};

// Pure leg geometry: workspace projection and inverse kinematics over the
// bound leg facts. No world state, no MuJoCo — mount-local coordinates in,
// joint targets out.
namespace leg_ik {

// Project a leg-plane target into the feasible workspace spanned by the joint
// limits. Reach violations keep the foot's bearing toward the target.
LegPlanePoint projectIntoLegWorkspace(const LegBinding& binding, LegPlanePoint target);

// Solve a mount-local foot target to joint targets: coxa yaw clamped to its
// limits, femur/tibia from the projected leg-plane point.
LegJointTargets solveInverseKinematics(const LegBinding& binding, double localX, double localY, double localZ);

} // namespace leg_ik