#pragma once

// Smoothstep easing: 3t² − 2t³ = t²(3 − 2t). Zero slope at both ends, so
// blends start and stop gently. Shared by pose transitions and dance keyframes.
inline double smoothstepBlendFraction(double timeFraction) { return timeFraction * timeFraction * (3.0 - 2.0 * timeFraction); }