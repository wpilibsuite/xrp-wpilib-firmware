#include "robot.h"

#include <cassert>
#include <cmath>
#include <cstdio>

int main() {
  assert(!xrp::inputVoltageMeasureInitialized());
  assert(xrp::getInputVoltageMeasure() == -1.0f);
  assert(testAnalogPin == -1);

  // No other sensors need to be initialized to read the board voltage.
  xrp::inputVoltageMeasureInit();
  assert(xrp::inputVoltageMeasureInitialized());
  assert(testAnalogResolution == 12);
  testAnalogValue = 0;
  assert(xrp::getInputVoltageMeasure() == 0.0f);
  assert(testAnalogPin == BOARD_VIN_MEASURE);
  testAnalogValue = 2048;
  assert(std::abs(xrp::getInputVoltageMeasure() - 6.651624f) < 0.00001f);
  testAnalogValue = 4095;
  assert(std::abs(xrp::getInputVoltageMeasure() - 13.3f) < 0.00001f);
  std::puts("input voltage tests passed");
}
