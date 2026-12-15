#include "packet_sequence.h"

#include <cassert>
#include <cstdio>

int main() {
  xrp::PacketSequence sequence;
  assert(sequence.accept(0));
  assert(!sequence.accept(0));
  assert(sequence.accept(1));
  assert(!sequence.accept(0));
  assert(!sequence.accept(0x8001));  // Exactly half a cycle is ambiguous.
  assert(sequence.accept(0x8000));

  sequence.reset();
  assert(sequence.accept(65534));
  assert(sequence.accept(65535));
  assert(!sequence.accept(65535));
  assert(sequence.accept(0));
  assert(!sequence.accept(65534));
  assert(!sequence.accept(65535));
  assert(sequence.accept(1));

  sequence.reset();
  assert(sequence.accept(65533));
  assert(sequence.accept(2));  // Lost packets spanning rollover.
  sequence.reset();
  assert(sequence.accept(0));
  std::puts("packet sequence tests passed");
}
