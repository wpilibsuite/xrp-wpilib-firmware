#include "debug_log.h"

#include "watchdog.h"

#include <Arduino.h>

namespace xrp {

bool Watchdog::isFresh(uint64_t receivedAtUs) const {
  return _wdTimeout == 0 || time_us_64() - receivedAtUs < 1000ULL * _wdTimeout;
}

void Watchdog::feed(uint64_t receivedAtUs) {
  bool wasSatisfied = _lastSatisfiedState;
  _lastSatisfiedState = true;
  _lastFeedUs = receivedAtUs;
  if (!wasSatisfied) {
    debug_log::log("[WD:%s] F -> T\n", _name.c_str());
  }
}

bool Watchdog::satisfied() {
  bool wasSatisfied = _lastSatisfiedState;
  _lastSatisfiedState = isFresh(_lastFeedUs);
  if (wasSatisfied != _lastSatisfiedState) {
    debug_log::log("[WD:%s] %s\n", _name.c_str(),
                   _lastSatisfiedState ? "F -> T" : "T -> F");
  }
  return _lastSatisfiedState;
}

void Watchdog::setTimeout(unsigned long timeout) {
  _wdTimeout = timeout;
}

} // namespace xrp
