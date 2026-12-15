#pragma once

#include <limits.h>

namespace xrp {

// Reverse the left encoder while preserving counter wrap and the no-period value.
inline void reverseEncoderDirection(int& count, unsigned& period) {
  // The most negative count maps to itself modulo the counter width.
  if (count != INT_MIN) {
    count = -count;
  }
  if (period != UINT_MAX) {
    period ^= 1u;  // The low bit encodes direction.
  }
}

}  // namespace xrp
