#include "robot.h"

namespace xrp {
namespace {
bool initialized = false;
}  // namespace

void inputVoltageMeasureInit() {
  analogReadResolution(12);
  initialized = true;
}

bool inputVoltageMeasureInitialized() {
  return initialized;
}

float getInputVoltageMeasure() {
  if (!initialized) {
    return -1.0f;
  }

  // Both boards divide VIN through 100 kOhm and 33 kOhm resistors.
  constexpr float ADC_REFERENCE_VOLTAGE = 3.3f;
  constexpr float VIN_DIVIDER_RATIO = (100.0f + 33.0f) / 33.0f;
  constexpr float ADC_MAX_VALUE = 4095.0f;
  return analogRead(BOARD_VIN_MEASURE) *
         (ADC_REFERENCE_VOLTAGE * VIN_DIVIDER_RATIO / ADC_MAX_VALUE);
}

}  // namespace xrp
