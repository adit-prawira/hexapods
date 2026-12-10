#pragma once
inline constexpr int kLegCount = 6;
inline constexpr int kLegJointCount = 3;

// MuJoCo position arrays store x, y, z per body or geom — one stride of 3.
inline constexpr int kSpatialDimensions = 3;

// Spacial force dimension [force-x, force-y, force-z, torque-x, torque-y, torque-z]
inline constexpr int kSpatialForceDimensions = 2 * kSpatialDimensions;
