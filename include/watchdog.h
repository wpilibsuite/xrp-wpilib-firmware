#pragma once

#include <stdint.h>
#include <string>

#define DEFAULT_WATCHDOG_TIMEOUT 500

namespace xrp {

class Watchdog {
  public:
    Watchdog(std::string name) :
        _wdTimeout(DEFAULT_WATCHDOG_TIMEOUT),
        _name(name) {}

    Watchdog(std::string name, unsigned long timeout) :
        _wdTimeout(timeout),
        _name(name) {}

    bool isFresh(uint64_t receivedAtUs) const;
    void feed(uint64_t receivedAtUs);
    bool satisfied();
    void setTimeout(unsigned long timeout);


  private:
    uint64_t _lastFeedUs = 0;
    unsigned long _wdTimeout;

    bool _lastSatisfiedState = false;

    std::string _name;
};

} // namespace xrp
