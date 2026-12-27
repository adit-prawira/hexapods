#pragma once
#include <cstdint>

// FNV-1a 64-bit hash primitive, shared by the model fingerprint (Events) and
// the dynamic-state hash (Verification) so the algorithm lives in one place.
namespace fnv1a64 {

inline constexpr uint64_t kInitialHash = 1469598103934665603ull;
inline constexpr uint64_t kPrime = 1099511628211ull;

inline void mixByte(uint64_t& hash, unsigned char byte) {
  hash ^= byte;
  hash *= kPrime;
}

} // namespace fnv1a64