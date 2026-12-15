#pragma once

#include <stdint.h>

namespace xrp {

// Track 16-bit packet sequence numbers across rollover and reconnects.
class PacketSequence {
 public:
  bool accept(uint16_t sequence) {
    // Only the forward half of the sequence space is unambiguously newer.
    uint16_t distance = sequence - m_last;
    if (m_haveLast && (distance == 0 || distance >= 0x8000)) {
      return false;
    }
    m_last = sequence;
    m_haveLast = true;
    return true;
  }

  void reset() { m_haveLast = false; }

 private:
  uint16_t m_last = 0;
  bool m_haveLast = false;
};

}  // namespace xrp
