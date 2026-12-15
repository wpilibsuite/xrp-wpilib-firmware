#include "encoder_direction.h"

#include <cassert>
#include <cstdio>

static void check(int count, unsigned period, int expectedCount,
                  unsigned expectedPeriod) {
  xrp::reverseEncoderDirection(count, period);
  assert(count == expectedCount);
  assert(period == expectedPeriod);
}

int main() {
  check(12, 21, -12, 20);
  check(-12, 20, 12, 21);
  check(0, UINT_MAX, 0, UINT_MAX);
  check(INT_MIN, UINT_MAX, INT_MIN, UINT_MAX);
  check(INT_MIN, 21, INT_MIN, 20);
  check(INT_MAX, UINT_MAX, -INT_MAX, UINT_MAX);
  check(INT_MIN + 1, 0, INT_MAX, 1);
  std::puts("encoder direction tests passed");
}
